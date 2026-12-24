"""探索目標代理：站在 explore_lite 與 Nav2 之間（負責：B；對應 class_explore.puml 的 GoalSnapper）。

explore_lite 的目標是邊界未知格的平均位置，常落在未知或障礙旁，Nav2 規劃不出路；它結束時又連續
送「取消全部」與「回起點」兩個請求，走不同服務、先後不保證，回起點可能被一起取消（實車建圖
2026-12-15 run 3）。這個節點：
- 收 explore_navigate_to_pose 的目標，用全域 costmap 把目標挪到最近的可停靠格（GoalSnapper），再轉發給 navigate_to_pose；
- 一次只轉發一個目標；進行中的目標還沒結束（成功、失敗或被取消）時，不管 explore_lite 新選了哪個目標，
  都接手同一個 Nav2 目標、不取消也不重送（D32）；進行中的目標結束後，下一個目標才送；
- 新目標啟動後 cancel_grace_s 內收到的取消，視為給前一個目標的（取消全部可能晚於新目標到達），不取消新目標；
- 沿用期間新請求的結果跟著進行中的目標：成功就回成功；失敗而兩個目標相距 ≥ same_goal_m 時以 error_code 0
  結束，explore_lite 不會把沒去過的新目標列入黑名單；Nav2 真正失敗的結果（目標相同時）原樣回傳；
- 失敗記憶：進行中的目標以非 0 的 error_code 失敗時，記下它最初的探索目標位置；explore_lite 之後又送出
  failed_radius_m 內的目標，就立刻以同一個 error_code 結束，讓它把這個目標列入黑名單（沿用期間舊目標的
  失敗只會回給最新的請求，explore_lite 只會把最新請求的位置拉黑，舊目標不補這一步會一再重試）；
- 預檢（D33）：送出新目標前先向 planner_server 要一條路徑（先 GridBased、再 NavFn，與行為樹的備援順序相同）；
  兩個都明確回「目標不可達」就不送 Nav2，直接以該 error_code 結束（探索立刻換下一個，不必等 Nav2 重試約 35 s）；
  規劃器沒回應、逾時或回與目標無關的錯誤（起點被佔、TF 等）時不擋，照常送出。
- 只看位置到達、朝向放寬（D34）：探索目標的朝向是 explore_lite 寫死的 yaw 0°，與車能不能轉、邊界在哪都無關；
  這裡把朝向改成「從車目前位置朝向目標」（規劃器用得到可行的朝向），並指定 explore_bt（navigate_real_explore.xml，
  FollowPath 用 yaw 容差放寬的 explore_goal_checker），到了位置就算到。回起點的目標不動朝向，也用預設行為樹；
- 失敗後脫困（D34）：目標失敗（error_code ≠ 0）而車轉不開時，用 TurnEscape 一段一段離開。障礙＝雷射點＋局部 costmap
  致命格（深度看到的矮障礙雷射看不到）；沒有直接的出路就沿開進來的里程軌跡往回走。車本來就轉得開、資料不足、
  或沒有出路才改用備案：等 fallback_wait_s、用 Nav2 的 backup 倒退 fallback_backup_m。之後才把失敗回給 explore_lite。
  回起點的目標也會脫困，但不做備案（它的行為樹已經試過等待與倒退）。脫困期間不送新目標。
- /team/estop：取消進行中的 Nav2 目標、送零速；解除前收到的目標先等著，不送 Nav2。Ctrl+C／SIGTERM 時也送零速（D14）。
- 巡邏目標比照探索目標（D36）：coverage_patrol_node 改把目標送到 patrol_navigate_to_pose（同一套處理：挪到可停靠格、
  預檢、朝向改成朝向目標、探索行為樹、位置到達、失敗後脫困）。差別只有一個：不記失敗目標、也不拿失敗記憶拒絕。
  巡邏自己會在車沒動時清 costmap 後重試同一目標，失敗記憶會讓重試一開始就被拒絕。
只讀 /global_costmap/costmap、/local_costmap/costmap、/scan 與 TF，不讀任何 Unity 真值。
"""
from __future__ import annotations

import copy
import functools
import math
import os
import signal
import threading
import time
from dataclasses import dataclass, field

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, TwistStamped
from nav2_msgs.action import BackUp, ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener

from common.coverage import Grid
from common.escape import TrailRetreat, TurnEscape
from common.obstacles import GoalSnapper
from common.types import Command
from wildbot_team_ros._nav2_setup import load_geometry
from wildbot_team_ros._sense import lethal_points, pose_in, scan_points

_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)

_SENSE_WAIT_S = 1.0          # 等可用的雷射與 costmap 最多這麼久
_MAX_SEGMENTS = 6            # 一次脫困最多走幾段
_SETTLE_S = 0.6              # 段與段之間停多久（局部 costmap 每 0.5 s 發一次）


@dataclass
class _Active:
    target: tuple[float, float]
    handle: object
    started_s: float = 0.0
    origin: tuple[float, float] = (0.0, 0.0)     # 建立它的探索請求的原始位置（explore_lite 的質心，挪動前）
    finished: threading.Event = field(default_factory=threading.Event)
    result: object = None
    explore: bool = False          # 用探索行為樹送出的（回起點的不是）：失敗後由本節點倒退
    remember: bool = True          # 失敗時記進失敗記憶（探索請求才記；巡邏請求自己會重試，不記）
    recovered: bool = False


class ExploreGoalProxyNode(Node):
    def __init__(self) -> None:
        super().__init__("explore_goal_proxy_node")
        self._snapper = GoalSnapper(self.declare_parameter("min_clearance_m", 0.15).value,
                                    self.declare_parameter("max_radius_m", 1.0).value)
        self._same_goal_m = self.declare_parameter("same_goal_m", 0.3).value
        self._timeout_s = self.declare_parameter("timeout_s", 5.0).value
        self._cancel_grace_s = self.declare_parameter("cancel_grace_s", 0.5).value
        # 預檢（D33）：送 Nav2 前先問規劃器有沒有路；planners 順序與 navigate_real_recovery.xml 的備援一致
        self._precheck = self.declare_parameter("precheck_enabled", True).value
        self._precheck_planners = list(self.declare_parameter("precheck_planners", ["GridBased", "NavFn"]).value)
        self._precheck_timeout_s = self.declare_parameter("precheck_timeout_s", 7.0).value
        # 失敗記憶：與 explore_lite 黑名單的容許範圍相同（5 格 × 0.05 m）
        self._failed_radius_m = self.declare_parameter("failed_radius_m", 0.25).value
        self._failed: list[tuple[float, float, int, str]] = []
        # 朝向與行為樹（D34）
        self._explore_bt = self.declare_parameter("explore_bt", "").value
        self._home_radius_m = self.declare_parameter("home_radius_m", 0.3).value
        self._map_frame = self.declare_parameter("map_frame", "map").value
        self._odom_frame = self.declare_parameter("odom_frame", "odom").value
        self._base_frame = self.declare_parameter("base_frame", "base_rotation_center").value
        # 失敗後倒退（D34）
        self._retreat_enabled = self.declare_parameter("retreat_enabled", True).value
        self._fallback_wait_s = self.declare_parameter("fallback_wait_s", 5.0).value
        self._fallback_backup_m = self.declare_parameter("fallback_backup_m", 0.30).value
        self._fallback_speed = self.declare_parameter("fallback_backup_speed", 0.15).value
        robot = self.declare_parameter("robot", "real").value
        geometry_file = self.declare_parameter("geometry_file", "").value
        self._home: tuple[float, float] | None = None
        self._costmap: Grid | None = None
        self._scan: LaserScan | None = None
        self._scan_at = 0.0
        self._local: OccupancyGrid | None = None
        self._local_at = 0.0
        self._estop = False
        self._stopping = False               # 節點正在結束：只准送零速
        self._cmd_lock = threading.Lock()
        self._retreating = False
        self._idle = threading.Event()       # 沒有在倒退才會 set；倒退中不送新目標
        self._idle.set()
        self._lock = threading.Lock()
        self._serial = threading.Lock()      # 一次只有一個執行緒在取消舊目標、送新目標
        self._latest = 0
        self._active: _Active | None = None
        self._cancel_seen_s = 0.0            # 最近一次收到取消請求的時間（取消全部也算）
        group = ReentrantCallbackGroup()
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, _LATCHED,
                                 callback_group=group)
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._cmd_pub = self.create_publisher(TwistStamped, "/base_controller/cmd_vel", 10)
        self.create_subscription(Bool, "/team/estop", self._on_estop, 10, callback_group=group)
        self.create_timer(0.1, self._estop_tick, callback_group=group)
        self._trail: TrailRetreat | None = None
        if self._retreat_enabled:
            path = geometry_file or os.path.join(get_package_share_directory("wildbot_team_ros"),
                                                 "config", "robot_geometry.yaml")
            g = load_geometry(path, robot)
            cx, cy = g["rotation_center_x_m"], g["rotation_center_y_m"]
            self._trail = TrailRetreat(g["body_front_m"] - cx, g["body_rear_m"] + cx,
                                       max(g["body_left_m"] - cy, g["body_right_m"] + cy))
            self._escape = TurnEscape(self._trail.front_m, self._trail.rear_m, self._trail.half_width_m)
            self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self._on_local, _LATCHED,
                                     callback_group=group)
            self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data,
                                     callback_group=group)
            self.create_timer(0.1, self._record_tick, callback_group=group)
        self._backup_client = ActionClient(self, BackUp, "backup", callback_group=group)
        self._client = ActionClient(self, NavigateToPose, "navigate_to_pose", callback_group=group)
        self._plan_client = ActionClient(self, ComputePathToPose, "compute_path_to_pose", callback_group=group)
        self._server = ActionServer(self, NavigateToPose, "explore_navigate_to_pose",
                                    functools.partial(self._execute, remember=True),
                                    goal_callback=lambda _: GoalResponse.ACCEPT,
                                    cancel_callback=self._on_cancel, callback_group=group)
        self._patrol_server = ActionServer(self, NavigateToPose, "patrol_navigate_to_pose",
                                           functools.partial(self._execute, remember=False),
                                           goal_callback=lambda _: GoalResponse.ACCEPT,
                                           cancel_callback=self._on_cancel, callback_group=group)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan, self._scan_at = msg, self._now()

    def _on_estop(self, msg: Bool) -> None:
        self._estop = bool(msg.data)
        if self._estop:
            self._publish(Command())
            active = self._active
            if active is not None and not active.finished.is_set():
                active.handle.cancel_goal_async()

    def _estop_tick(self) -> None:
        """急停後 Nav2 要一點時間才真的停：目標結束前持續送零速。"""
        active = self._active
        if self._estop and active is not None and not active.finished.is_set():
            self._publish(Command())

    def _on_local(self, msg: OccupancyGrid) -> None:
        self._local, self._local_at = msg, self._now()

    def _record_tick(self) -> None:
        """記下里程軌跡（沿軌跡倒退用）；順便記下第一次看到的起點位置（回起點的目標不動朝向與行為樹）。"""
        now = self._now()
        if self._home is None:
            at = pose_in(self._buffer, self._map_frame, self._base_frame, now)
            if at is not None:
                self._home = (at[0], at[1])
        odom = pose_in(self._buffer, self._odom_frame, self._base_frame, now)
        if odom is not None and not self._retreating:
            self._trail.record(*odom)

    def _is_home(self, target: tuple[float, float]) -> bool:
        return self._home is not None and math.hypot(target[0] - self._home[0], target[1] - self._home[1]) <= self._home_radius_m

    def _approach_yaw(self, target: tuple[float, float]) -> float | None:
        """從車目前位置朝向目標的方向；查不到位置或車已在目標上就不改（D34）。"""
        at = pose_in(self._buffer, self._map_frame, self._base_frame, self._now())
        if at is None or math.hypot(target[0] - at[0], target[1] - at[1]) < 0.05:
            return None
        return math.atan2(target[1] - at[1], target[0] - at[0])

    def _publish(self, command: Command) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._base_frame
        msg.twist.linear.x = float(command.v_mps)
        msg.twist.angular.z = float(command.w_radps)
        with self._cmd_lock:         # 結束時其他執行緒可能還在脫困：零速之後不能再有速度指令
            if not self._stopping or (command.v_mps == 0.0 and command.w_radps == 0.0):
                self._cmd_pub.publish(msg)

    def _stop_motion(self) -> None:
        """節點結束時呼叫（D14）：取消 Nav2 目標、送零速，之後不再送任何速度。"""
        with self._cmd_lock:
            self._stopping = True
        active = self._active
        if active is not None and not active.finished.is_set():
            active.handle.cancel_goal_async()
        for _ in range(5):
            self._publish(Command())
            time.sleep(0.05)

    def _obstacles(self) -> tuple[np.ndarray, tuple[float, float, float]] | None:
        """(雷射點＋局部 costmap 致命格, 里程姿態)；任何一項不夠新、或看不清車尾就回 None。"""
        now = self._now()
        laser = scan_points(self._scan, self._scan_at, now, self._buffer, self._base_frame)
        cells = lethal_points(self._local, self._local_at, now, self._buffer, self._base_frame)
        odom = pose_in(self._buffer, self._odom_frame, self._base_frame, now)
        if laser is None or cells is None or odom is None:
            return None
        return np.vstack([laser, cells]), odom

    def _wait_obstacles(self, goal_handle):
        """單張雷射看不清車尾是常態（NaN 掉點）：原地等到有可用的資料，最多 _SENSE_WAIT_S。"""
        deadline = time.time() + _SENSE_WAIT_S
        while not self._interrupted(goal_handle):
            sensed = self._obstacles()
            if sensed is not None or time.time() >= deadline:
                return sensed
            self._publish(Command())
            time.sleep(0.05)
        return None

    def _interrupted(self, goal_handle) -> bool:
        return self._stopping or self._estop or goal_handle.is_cancel_requested or not rclpy.ok()

    def _escape_out(self, goal_handle) -> bool:
        """轉不開時一段一段離開；True＝已處理（轉得開了，或被取消、急停、結束中止）。False＝要改用備案。"""
        for segment in range(1, _MAX_SEGMENTS + 1):
            sensed = self._wait_obstacles(goal_handle)
            if self._interrupted(goal_handle):
                return True
            if sensed is None:
                self.get_logger().warn("脫困：雷射、局部 costmap 或里程 TF 不夠新、或看不清車尾，改用備案")
                return False
            points, odom = sensed
            if self._escape.can_rotate(points):
                if segment == 1:
                    self.get_logger().info("車轉得開，不需要脫困，改用備案")
                    return False
                self.get_logger().info(f"脫困完成：走了 {segment - 1} 段，轉得開了")
                return True
            plan = self._escape.plan(points, self._trail.path(*odom))
            if plan is None:
                self.get_logger().warn("脫困：轉不開，也找不到走得出去的方向，改用備案")
                return False
            self.get_logger().warn(f"脫困第 {segment} 段：轉 {math.degrees(plan[0]):.0f}°，"
                                   f"{'前進' if plan[1] > 0 else '後退'} {abs(plan[1]):.2f} m")
            self._escape.start(*plan, *odom, self._now())
            while True:
                sensed = self._wait_obstacles(goal_handle)
                if self._interrupted(goal_handle):
                    return True
                command = None if sensed is None else self._escape.step(sensed[0], *sensed[1], self._now())
                if command is None:
                    break
                self._publish(command)
                time.sleep(0.1)
            self._publish(Command())
            self.get_logger().info(f"脫困第 {segment} 段結束：{self._escape.end_reason if sensed else 'no_data'}")
            time.sleep(_SETTLE_S)                 # 停穩、等下一張 costmap 再重新規劃
        sensed = self._wait_obstacles(goal_handle)
        return sensed is not None and self._escape.can_rotate(sensed[0])

    def _fallback_backup(self, goal_handle) -> None:
        """備案（與舊行為樹的恢復相同）：等 fallback_wait_s，再用 Nav2 的 backup 倒退 fallback_backup_m。"""
        deadline = time.time() + self._fallback_wait_s
        while time.time() < deadline:
            if self._interrupted(goal_handle):
                return
            time.sleep(0.1)
        if not self._backup_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn("backup 沒有回應，略過備案")
            return
        goal = BackUp.Goal()
        goal.target = Point(x=-float(self._fallback_backup_m))
        goal.speed = float(self._fallback_speed)
        allowance = self._fallback_backup_m / self._fallback_speed * 2.0 + 5.0
        goal.time_allowance = Duration(sec=int(allowance), nanosec=0)
        send = self._backup_client.send_goal_async(goal)
        if not self._wait(send) or not send.result().accepted:
            self.get_logger().warn("backup 沒有接受，略過備案")
            return
        result = send.result().get_result_async()
        done = threading.Event()
        result.add_done_callback(lambda _: done.set())
        end = time.time() + allowance + 2.0
        while not done.wait(0.1) and time.time() < end:
            if self._interrupted(goal_handle):
                send.result().cancel_goal_async()
                break

    def _recover(self, active: _Active, goal_handle) -> None:
        """目標失敗後的恢復（D34）：先脫困，不需要或走不出去才用備案（回起點的目標不做備案）。每個目標只做一次。"""
        wrapped = active.result
        with self._lock:
            if (self._trail is None or active.recovered or wrapped is None
                    or wrapped.status != GoalStatus.STATUS_ABORTED or wrapped.result.error_code == 0):
                return
            active.recovered = True
            self._retreating = True
            self._idle.clear()
        try:
            if not self._escape_out(goal_handle) and active.explore:
                self._fallback_backup(goal_handle)
        finally:
            self._publish(Command())
            self._retreating = False
            self._idle.set()

    def _on_costmap(self, msg: OccupancyGrid) -> None:
        info = msg.info
        data = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        self._costmap = Grid(data, info.resolution, info.origin.position.x, info.origin.position.y)

    def _snap(self, x: float, y: float) -> tuple[float, float]:
        if self._costmap is None:
            return x, y
        snapped = self._snapper.snap(self._costmap, x, y)
        if snapped is None:
            self.get_logger().warn(f"目標 ({x:.2f}, {y:.2f}) 附近 {self._snapper.max_radius_m} m 內沒有可停靠格，原樣轉發")
            return x, y
        if snapped != (x, y):
            self.get_logger().info(f"目標 ({x:.2f}, {y:.2f}) 不可停靠，改到 ({snapped[0]:.2f}, {snapped[1]:.2f})")
        return snapped

    def _wait(self, future) -> bool:
        return self._wait_for(future, self._timeout_s)

    # 規劃器回這些碼才算「目標本身到不了」；起點被佔、TF、規劃器名稱錯等與目標無關，不能拿來拉黑目標
    _GOAL_UNREACHABLE = frozenset({
        ComputePathToPose.Result.GOAL_OUTSIDE_MAP, ComputePathToPose.Result.GOAL_OCCUPIED,
        ComputePathToPose.Result.TIMEOUT, ComputePathToPose.Result.NO_VALID_PATH})

    def _wait_for(self, future, timeout_s: float) -> bool:
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        deadline = time.time() + timeout_s
        while not done.wait(0.1):
            if self._stopping or time.time() >= deadline:
                return False
        return True

    def _plan_precheck(self, request, target: tuple[float, float]) -> tuple[bool, int, str]:
        """送 Nav2 前問規劃器有沒有路：回 (要不要送, error_code, 說明)。只有所有規劃器都明確回「目標到不了」才擋。"""
        if not self._precheck or not self._precheck_planners:
            return True, 0, ""
        if not self._plan_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn("compute_path_to_pose 沒有回應，略過預檢")
            return True, 0, ""
        code, msg = 0, ""
        for planner_id in self._precheck_planners:
            goal = ComputePathToPose.Goal()
            goal.goal = copy.deepcopy(request.pose)
            goal.goal.pose.position.x, goal.goal.pose.position.y = target
            goal.planner_id = planner_id
            goal.use_start = False
            send = self._plan_client.send_goal_async(goal)
            if not self._wait_for(send, self._timeout_s) or not send.result().accepted:
                self.get_logger().warn(f"規劃器 {planner_id} 沒有接受預檢，略過")
                return True, 0, ""
            result = send.result().get_result_async()
            if not self._wait_for(result, self._precheck_timeout_s):
                self.get_logger().warn(f"規劃器 {planner_id} 預檢逾時，略過")
                return True, 0, ""
            wrapped = result.result()
            if (wrapped.status == GoalStatus.STATUS_SUCCEEDED and wrapped.result.error_code == 0
                    and len(wrapped.result.path.poses) > 0):
                return True, 0, ""
            if wrapped.result.error_code not in self._GOAL_UNREACHABLE:
                self.get_logger().warn(
                    f"規劃器 {planner_id} 回 {wrapped.result.error_code}（{wrapped.result.error_msg}），與目標無關，略過預檢")
                return True, 0, ""
            code, msg = wrapped.result.error_code, wrapped.result.error_msg
        return False, int(code), msg

    def _failed_near(self, x: float, y: float) -> tuple[int, str] | None:
        for fx, fy, code, msg in self._failed:
            if math.hypot(x - fx, y - fy) <= self._failed_radius_m:
                return code, msg
        return None

    def _send(self, request, target: tuple[float, float], remember: bool = True) -> _Active | None:
        if not self._client.wait_for_server(timeout_sec=self._timeout_s):
            self.get_logger().error("navigate_to_pose 沒有回應")
            return None
        goal = NavigateToPose.Goal()
        goal.pose = copy.deepcopy(request.pose)
        goal.pose.pose.position.x, goal.pose.pose.position.y = target
        goal.behavior_tree = request.behavior_tree
        explore = not self._is_home(target)        # 回起點的目標不動朝向與行為樹
        if explore:
            if self._explore_bt:
                goal.behavior_tree = self._explore_bt
            yaw = self._approach_yaw(target)
            if yaw is not None:
                goal.pose.pose.orientation.x = goal.pose.pose.orientation.y = 0.0
                goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        send = self._client.send_goal_async(goal)
        if not self._wait(send) or not send.result().accepted:
            self.get_logger().error("Nav2 沒有接受目標")
            return None
        raw = request.pose.pose.position
        active = _Active(target, send.result(), started_s=time.time(), origin=(raw.x, raw.y), explore=explore,
                         remember=remember)
        result = active.handle.get_result_async()

        def finished(future) -> None:
            active.result = future.result()
            wrapped = active.result
            if (active.remember and wrapped is not None and wrapped.status == GoalStatus.STATUS_ABORTED
                    and wrapped.result.error_code != 0):      # 真的失敗（不是被取代或取消）：記住，之後同一處的目標直接拒絕
                self._failed.append((active.origin[0], active.origin[1], int(wrapped.result.error_code),
                                     str(wrapped.result.error_msg)))
            active.finished.set()
        result.add_done_callback(finished)
        return active

    def _on_cancel(self, _goal_handle) -> CancelResponse:
        self._cancel_seen_s = time.time()
        return CancelResponse.ACCEPT

    def _cancel_pending(self, started_s: float) -> bool:
        """新請求到達前後 cancel_grace_s 內有收到取消請求：explore_lite 結束時先送「取消全部」再送「回起點」，
        兩者先後不保證，所以新目標到達後要多等一下才能確定它是不是回起點。
        記錄收到的時間而不讀 goal handle 的狀態：舊請求被取代時會立刻 abort，handle 的取消中狀態會被蓋掉。"""
        deadline = started_s + self._cancel_grace_s
        while True:
            if self._cancel_seen_s >= started_s - self._cancel_grace_s:
                return True
            if time.time() >= deadline:
                return False
            time.sleep(0.02)

    def _keep_current(self, active: _Active | None, new_target: tuple[float, float], started_s: float) -> bool:
        """進行中的目標還沒結束就不換（D32）：新目標只是接手同一個 Nav2 目標。"""
        if active is None or active.finished.is_set():
            return False
        if math.hypot(active.target[0] - new_target[0], active.target[1] - new_target[1]) < self._same_goal_m:
            return True
        if self._cancel_pending(started_s):
            return False
        self.get_logger().info(
            f"新目標 ({new_target[0]:.2f}, {new_target[1]:.2f}) 先不換：進行中的 ({active.target[0]:.2f}, "
            f"{active.target[1]:.2f}) 還沒結束（已 {time.time() - active.started_s:.0f} s）")
        return True

    def _cancel(self, active: _Active) -> None:
        if not active.finished.is_set():
            active.handle.cancel_goal_async()
            active.finished.wait(self._timeout_s)

    def _hold_for_estop(self, goal_handle, mine: int) -> bool:
        """急停中先不送目標；True＝可以送，False＝等的時候被取代、取消或節點要結束了。"""
        while self._estop and self._latest == mine and not goal_handle.is_cancel_requested and not self._stopping:
            time.sleep(0.05)
        return not self._estop and not self._stopping

    def _execute(self, goal_handle, remember: bool = True):
        with self._lock:
            self._latest += 1
            mine = self._latest
        started = time.time()
        request = goal_handle.request
        raw = request.pose.pose.position
        known = self._failed_near(raw.x, raw.y) if remember else None
        if known is not None:
            self.get_logger().info(f"目標 ({raw.x:.2f}, {raw.y:.2f}) 在先前失敗過的目標旁，直接回失敗碼 {known[0]}")
            goal_handle.abort()
            return NavigateToPose.Result(error_code=known[0], error_msg=known[1])
        target = self._snap(raw.x, raw.y)
        with self._serial:
            with self._lock:
                if self._latest != mine:                  # 排隊時又來了更新的目標
                    goal_handle.abort()
                    return NavigateToPose.Result()
                active = self._active
            if not self._keep_current(active, target, started):
                if active is not None:
                    self._cancel(active)
                ok, code, msg = self._plan_precheck(request, target)
                if not ok:
                    self.get_logger().info(f"目標 ({target[0]:.2f}, {target[1]:.2f}) 預檢不可達（{code} {msg}），不送 Nav2")
                    goal_handle.abort()
                    return NavigateToPose.Result(error_code=code, error_msg=f"預檢：{msg}")
                self._idle.wait(60.0)                     # 倒退中不送新目標
                if not self._hold_for_estop(goal_handle, mine):
                    goal_handle.canceled() if goal_handle.is_cancel_requested else goal_handle.abort()
                    return NavigateToPose.Result()
                active = self._send(request, target, remember)
                if active is None:
                    goal_handle.abort()
                    return NavigateToPose.Result()
            with self._lock:
                self._active = active
            if self._estop:                               # 急停剛好在送出途中到達
                active.handle.cancel_goal_async()
        return self._follow(goal_handle, mine, active, started, target)

    def _follow(self, goal_handle, mine: int, active: _Active, started: float, target: tuple[float, float]):
        stale_cancel = None        # 第一次看到取消請求時決定：太靠近目標啟動時間就是給前一個目標的
        while rclpy.ok() and not active.finished.wait(0.05):
            if self._stopping:
                goal_handle.abort()
                return NavigateToPose.Result()
            if self._latest != mine:                      # 被新請求取代：舊請求不算失敗（error_code 0）；
                goal_handle.abort()                       # 先判斷這個，才不會讓給舊請求的取消取消掉新請求接手的 Nav2 目標
                return NavigateToPose.Result()
            if goal_handle.is_cancel_requested:
                if stale_cancel is None:
                    stale_cancel = time.time() - started < self._cancel_grace_s
                if not stale_cancel:
                    self._cancel(active)
                    goal_handle.canceled()
                    return NavigateToPose.Result()
        wrapped = active.result
        if wrapped is not None and wrapped.status == GoalStatus.STATUS_SUCCEEDED:
            goal_handle.succeed()
            return wrapped.result
        if self._latest == mine:
            self._recover(active, goal_handle)        # 失敗的探索目標：先倒退再回報（D34）
        goal_handle.abort()
        if math.hypot(active.target[0] - target[0], active.target[1] - target[1]) >= self._same_goal_m:
            return NavigateToPose.Result()        # 沿用的是舊目標、它失敗了：不能怪在新目標上（error_code 0，不列黑名單）
        return wrapped.result if wrapped is not None else NavigateToPose.Result()


def _raise_keyboard_interrupt(*_) -> None:
    raise KeyboardInterrupt


def main() -> None:
    # 不讓 rclpy 先關掉 context，Ctrl+C／SIGTERM 時才送得出零速（D14）
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    node = ExploreGoalProxyNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._stop_motion()
        executor.shutdown(timeout_sec=2.0)      # 等進行中的目標執行緒看到 _stopping 後收尾
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
