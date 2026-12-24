"""探索後巡邏沒近距離看過的空地，再開回起點（S02；負責：B）。

等 explore_lite 在 explore/status 回報完成，依 common.coverage.CoveragePlanner 逐一送
NavigateToPose 目標。挑目標時依序問規劃器（ComputePathToPose）各候選的實際路徑長度，用 PathRanking
挑「收穫÷(1＋路徑長)」最高者；沒有路、或路徑終點到不了 arrive_radius_m 內的剔除。沒有值得去的地方後沿四面牆繞一圈（近距離重掃牆面），再回到啟動時的位置。
車進到目標 arrive_radius_m 內就算到達並取消導航（回起點用 home_arrive_radius_m）。巡邏目標到達後原地轉向
收穫最多的方向（Nav2 Spin），停 dwell_s 讓深度記憶看到足夠多次。「看過」依相機的 TF 與 camera_info 視角判斷（D23）。
巡邏途中看 /plan：連續 plan_miss_limit 條路徑的終點都到不了目標（例如靠近後深度層才標出橋端），就放棄換下一個。
到點轉向前用局部 costmap 查外框，掃得到東西就繞另一側，兩側都不行就不轉（N01）。/team/estop 時取消導航與轉向。
車沒動就失敗代表車自己卡住：清掉 costmap 後重試同一個目標，不把目標丟掉。地圖用 /map，能不能開用全域 costmap
（含深度障礙層）。不讀任何 Unity 真值。
脫困倒車（S22，escape_enabled 預設 false）：巡邏或回起點的目標失敗、車又沒移動時，用雷射判斷能否直線倒退
（common.escape）；這段時間沒有 Nav2 目標，本節點直接送 /base_controller/cmd_vel（不經 collision_monitor）。
"""
from __future__ import annotations

import math
import os
import signal
from pathlib import Path as FilePath

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from explore_lite_msgs.msg import ExploreStatus
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

import common
from common.coverage import CoveragePlanner, Grid, PathRanking
from common.escape import ReverseEscape, TrailRetreat, TurnEscape
from common.safety import SafetyGate
from common.types import Command, Observation, Pose2D
from wildbot_team_ros._nav2_setup import load_geometry
from wildbot_team_ros._sense import lethal_points, rear_blind

_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
_RETURN_RETRIES = 5
_STUCK_MOVE_M = 0.05    # 目標失敗時移動不到這麼遠、而且很快就失敗，算車自己卡住
_STUCK_TIME_S = 5.0
_PATH_TIMEOUT_S = 5.0   # 規劃器這麼久沒回就當這個候選沒有路
_TURN_MIN_RAD = math.radians(20)   # 朝向差小於這個值就不轉
_SPIN_ALLOWANCE_S = 15
_DATA_MAX_AGE_S = 0.5    # 脫困只用這麼新的雷射與里程 TF


def _grid(msg: OccupancyGrid) -> Grid:
    info = msg.info
    data = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
    return Grid(data, info.resolution, info.origin.position.x, info.origin.position.y)


class CoveragePatrolNode(Node):
    def __init__(self) -> None:
        super().__init__("coverage_patrol_node")
        defaults = {"view_radius_m": 1.0, "min_gain_m2": 0.2, "candidate_spacing_m": 0.2, "max_cost": 40,
                    "min_face_cells": 4,
                    "map_frame": "map", "base_frame": "base_rotation_center",
                    "start_delay_s": 3.0, "goal_timeout_s": 60.0, "max_goals": 30,
                    "perimeter": True, "wall_offset_m": 0.38, "perimeter_spacing_m": 0.7, "max_stuck_retries": 5,
                    "arrive_radius_m": 0.2, "path_planner_id": "NavFn", "plan_miss_limit": 3,
                    "view_min_m": 0.3, "driven_radius_m": 0.15, "visited_radius_m": 0.3, "visited_weight": 0.5,
                    "dwell_s": 2.0, "home_arrive_radius_m": 0.175, "avoid_radius_m": 0.5,
                    "camera_info_topic": "/camera/depth/camera_info",
                    "escape_enabled": False, "escape_max_count": 5, "odom_frame": "odom",
                    "goal_action": "navigate_to_pose",
                    "robot": "sim", "geometry_file": "", "safety_path": "configs/safety.yaml"}
        self._p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self._planner = CoveragePlanner(self._p["view_radius_m"], self._p["min_gain_m2"],
                                        self._p["candidate_spacing_m"], self._p["max_cost"],
                                        self._p["min_face_cells"], view_min_m=self._p["view_min_m"],
                                        driven_radius_m=self._p["driven_radius_m"],
                                        visited_radius_m=self._p["visited_radius_m"],
                                        visited_weight=self._p["visited_weight"],
                                        avoid_radius_m=self._p["avoid_radius_m"])
        self._camera_frame: str | None = None
        self._looking = False        # 到點後正在轉向看
        self._map: Grid | None = None
        self._cost: Grid | None = None
        self._pose: Pose2D | None = None
        self._home: Pose2D | None = None
        self._state = "waiting"      # waiting → patrol → perimeter → returning → done
        self._ready_at = None
        self._goal: Pose2D | None = None
        self._handle = None
        self._arrived = False        # 車已進到目標半徑內，正在取消導航
        self._unreachable = False    # 路徑一直到不了目標，正在取消導航
        self._plan_misses = 0
        self._sent_at = None
        self._goal_count = 0
        self._return_failures = 0
        self._sent_pose: Pose2D | None = None
        self._loop: list[Pose2D] | None = None
        self._ranking: PathRanking | None = None
        self._query = None           # 正在問路徑長度的 (候選, 送出時間)
        self._clearers = [self.create_client(ClearEntireCostmap, f"/{name}_costmap/clear_entirely_{name}_costmap")
                          for name in ("global", "local")]

        self.create_subscription(OccupancyGrid, "/map", lambda m: setattr(self, "_map", _grid(m)), _LATCHED)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap",
                                 lambda m: setattr(self, "_cost", _grid(m)), _LATCHED)
        self.create_subscription(ExploreStatus, "explore/status", self._on_status, 10)
        self.create_subscription(Path, "/plan", self._on_plan, 10)
        self.create_subscription(CameraInfo, self._p["camera_info_topic"], self._on_camera_info,
                                 qos_profile_sensor_data)
        self._spin = ActionClient(self, Spin, "spin")
        self._spin_handle = None
        self._local: OccupancyGrid | None = None
        self._local_at = 0.0
        self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self._on_local, _LATCHED)
        self.create_subscription(Bool, "/team/estop", self._on_estop, 10)
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._nav = ActionClient(self, NavigateToPose, self._p["goal_action"])
        self._paths = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.create_timer(0.5, self._tick)
        path = self._p["geometry_file"] or os.path.join(
            get_package_share_directory("wildbot_team_ros"), "config", "robot_geometry.yaml")
        g = load_geometry(path, self._p["robot"])
        cx, cy = g["rotation_center_x_m"], g["rotation_center_y_m"]
        self._turning = TurnEscape(g["body_front_m"] - cx, g["body_rear_m"] + cx,
                                   max(g["body_left_m"] - cy, g["body_right_m"] + cy))
        self._escape: ReverseEscape | None = None
        self._retreat: TrailRetreat | None = None
        self._escaping = False
        self._retreating = False
        self._escape_count = 0
        self._estop = False
        # 目標改送 patrol_navigate_to_pose（explore_goal_proxy_node，D36）時，失敗後的倒退由代理負責；
        # 這裡再倒一次會重複，所以不啟用自己的脫困。
        if self._p["escape_enabled"] and self._p["goal_action"] == "navigate_to_pose":
            self._setup_escape()

    def _setup_escape(self) -> None:
        self._escape = ReverseEscape(self._turning.front_m, self._turning.rear_m, self._turning.half_width_m)
        self._retreat = TrailRetreat(self._escape.front_m, self._escape.rear_m, self._escape.half_width_m)
        safety_path = FilePath(self._p["safety_path"])
        if not safety_path.is_absolute():
            safety_path = FilePath(common.__file__).resolve().parents[1] / safety_path
        safety = yaml.safe_load(safety_path.read_text(encoding="utf-8"))
        self._gate = SafetyGate(safety["max_v_mps"], safety["max_w_radps"], safety["stop_distance_m"])
        self._scan: LaserScan | None = None
        self._scan_at = 0.0
        self._cmd_pub = self.create_publisher(TwistStamped, "/base_controller/cmd_vel", 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_timer(0.1, self._escape_tick)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan, self._scan_at = msg, self._now()

    def _on_estop(self, msg: Bool) -> None:
        self._estop = bool(msg.data)
        if not self._estop:
            return
        if self._escaping:
            self._end_escape()
        if self._handle is not None:      # 急停時不讓 Nav2 繼續開
            self._handle.cancel_goal_async()
        if self._spin_handle is not None:
            self._spin_handle.cancel_goal_async()

    def _on_local(self, msg: OccupancyGrid) -> None:
        self._local, self._local_at = msg, self._now()

    def _age(self, stamp) -> float:
        return self._now() - (stamp.sec + stamp.nanosec * 1e-9)

    def _scan_points(self) -> np.ndarray | None:
        """最新雷射點（base 座標）；沒有夠新的掃描、查不到 TF 或看不清車尾時回傳 None。"""
        scan = self._scan
        if (scan is None or self._now() - self._scan_at > _DATA_MAX_AGE_S
                or self._age(scan.header.stamp) > _DATA_MAX_AGE_S):
            return None
        try:
            t = self._buffer.lookup_transform(self._p["base_frame"], scan.header.frame_id, Time()).transform
        except TransformException:
            return None
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        ranges = np.asarray(scan.ranges, dtype=float)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment + yaw
        if rear_blind(ranges, angles, scan.range_min, scan.angle_increment):
            return None
        ok = np.isfinite(ranges) & (ranges > scan.range_min)
        return np.c_[t.translation.x + ranges[ok] * np.cos(angles[ok]),
                     t.translation.y + ranges[ok] * np.sin(angles[ok])]

    def _odom_pose(self) -> tuple[float, float, float] | None:
        try:
            found = self._buffer.lookup_transform(self._p["odom_frame"], self._p["base_frame"], Time())
        except TransformException:
            return None
        if self._age(found.header.stamp) > _DATA_MAX_AGE_S:
            return None
        t, q = found.transform.translation, found.transform.rotation
        return t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def _try_escape(self) -> bool:
        """目標失敗而車沒移動時嘗試開始倒車；True 代表已開始（這次失敗不計入）。"""
        if (self._escape is None or self._estop or self._state not in ("patrol", "returning")
                or self._escape_count >= self._p["escape_max_count"]):
            return False
        self._update_pose()
        if math.hypot(self._pose.x - self._sent_pose.x, self._pose.y - self._sent_pose.y) >= _STUCK_MOVE_M:
            return False
        points, odom = self._scan_points(), self._odom_pose()
        if points is None or odom is None:
            self.get_logger().warning("車沒動，但雷射或里程 TF 不夠新、或看不清車尾，不倒車")
            return False
        distance = self._escape.plan(points)
        if distance <= 0.0:
            return False
        self._escape.start(distance, odom[0], odom[1], self._now(), odom[2], points)
        self._escaping = True
        self._escape_count += 1
        self.get_logger().warning(f"車沒動：直線倒退 {distance:.2f} m 脫困（第 {self._escape_count} 次）")
        return True

    def _try_retreat(self) -> bool:
        """停在轉不開的地方而目標失敗時，沿開進來的軌跡倒出去；True 代表已開始。"""
        if (self._retreat is None or self._estop or self._state not in ("patrol", "returning")
                or self._escape_count >= self._p["escape_max_count"]):
            return False
        points, odom = self._scan_points(), self._odom_pose()
        if points is None or odom is None:
            return False
        distance = self._retreat.plan(points, *odom)
        if distance <= 0.0:
            return False
        self._retreat.start(*odom, self._now())
        self._escaping = self._retreating = True
        self._escape_count += 1
        self.get_logger().warning(
            f"停在轉不開的地方：沿開進來的軌跡倒退 {distance:.2f} m（第 {self._escape_count} 次）")
        return True

    def _escape_tick(self) -> None:
        odom = self._odom_pose()
        if not self._escaping:
            if odom is not None:
                self._retreat.record(*odom)
            return
        points = self._scan_points()
        command = None
        if points is not None and odom is not None:
            command = (self._retreat.step(points, *odom, self._now()) if self._retreating
                       else self._escape.step(points, odom[0], odom[1], self._now(), odom[2]))
        if command is None:
            self._end_escape()
            return
        behind = points[(points[:, 0] < -self._escape.rear_m)
                        & (np.abs(points[:, 1]) <= self._escape.half_width_m), 0]
        rear_min = float(-behind.max()) if len(behind) else math.inf
        observation = Observation(self._now(), self._pose, math.inf, rear_min)
        self._send_velocity(self._gate.filter(command, observation))

    def _send_velocity(self, command: Command) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._p["base_frame"]
        msg.twist.linear.x = float(command.v_mps)
        msg.twist.angular.z = float(command.w_radps)
        self._cmd_pub.publish(msg)

    def _end_escape(self) -> None:
        self._stop_escape()
        self.get_logger().info("脫困倒車結束")
        for client in self._clearers:
            if client.service_is_ready():
                client.call_async(ClearEntireCostmap.Request())
        self._ready_at = self._now() + self._p["start_delay_s"]

    def _stop_escape(self) -> None:
        """倒車中就送零速；節點結束時也要呼叫（D14）。"""
        if self._escaping:
            self._escaping = self._retreating = False
            self._send_velocity(Command())

    def _on_status(self, msg: ExploreStatus) -> None:
        if msg.status != ExploreStatus.EXPLORATION_COMPLETE or self._state != "waiting":
            return
        self._state = "patrol"
        self._update_pose()
        if self._pose is not None:     # 探索結束時車停的位置（常是最後一個沒到的探索目標）：附近不選，免得又擠進同一處（D38）
            self._planner.avoid(self._pose.x, self._pose.y)
        # explore_lite 回報完成後會取消所有導航目標，等它取消完再送
        self._ready_at = self.get_clock().now().nanoseconds * 1e-9 + self._p["start_delay_s"]
        self.get_logger().info("探索完成，開始巡邏沒近距離看過的空地")

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if msg.k[0] > 0.0:
            self._planner.fov_rad = 2.0 * math.atan(msg.width / (2.0 * msg.k[0]))
            self._camera_frame = msg.header.frame_id

    def _update_pose(self) -> None:
        try:
            t = self._buffer.lookup_transform(self._p["map_frame"], self._p["base_frame"], Time()).transform
        except TransformException:
            return
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self._pose = Pose2D(t.translation.x, t.translation.y, yaw)
        self._home = self._home or self._pose
        self._planner.add_visit(self._pose.x, self._pose.y)
        if self._camera_frame is None:
            return
        try:
            c = self._buffer.lookup_transform(self._p["map_frame"], self._camera_frame, Time()).transform
        except TransformException:
            return
        q = c.rotation      # 光學座標的 z 軸朝鏡頭前方
        heading = math.atan2(2 * (q.y * q.z - q.w * q.x), 2 * (q.x * q.z + q.w * q.y))
        self._planner.add_view(c.translation.x, c.translation.y, heading)

    def _tick(self) -> None:
        self._update_pose()
        now = self.get_clock().now().nanoseconds * 1e-9
        if (self._state in ("waiting", "done") or self._looking or self._escaping or self._estop
                or now < self._ready_at):
            return
        if self._goal is not None:
            if (self._handle is not None and not self._arrived and not self._unreachable and self._pose is not None
                    and math.hypot(self._pose.x - self._goal.x, self._pose.y - self._goal.y)
                    <= self._arrive_radius()):
                # 只看位置：不等 Nav2 把朝向調到目標值。等取消的結果回來才送下一個目標
                self._arrived = True
                self._handle.cancel_goal_async()
                return
            if (self._handle is not None and not self._arrived and not self._unreachable
                    and now - self._sent_at > self._p["goal_timeout_s"]):
                self.get_logger().warning("目標逾時，取消")
                self._handle.cancel_goal_async()
                self._sent_at = now
            return
        if self._query is not None:
            if now - self._query[1] > _PATH_TIMEOUT_S:
                self.get_logger().warning("問路徑長度逾時，這個候選當作沒有路")
                self._on_length(self._query, None)
            return
        if (self._pose is None or self._map is None or self._cost is None or self._camera_frame is None
                or not self._nav.server_is_ready() or not self._paths.server_is_ready()):
            self.get_logger().warning("等 TF、/map、全域 costmap、camera_info 與 Nav2", throttle_duration_sec=5.0)
            return
        goal = None
        if self._state == "patrol":
            if self._ranking is None:
                found = (self._planner.candidates(self._map, self._cost, self._pose.x, self._pose.y)
                         if self._goal_count < self._p["max_goals"] else [])
                self._ranking = PathRanking(found, self._pose.x, self._pose.y)
            if self._ranking.goal is not None:
                self._ask_length(self._ranking.goal)
                return
            goal, no_path, self._ranking = self._ranking.best, self._ranking.no_path, None
            uncovered = self._planner.uncovered_m2(self._map)
            if no_path:
                self.get_logger().info(f"{no_path} 個候選目標沒有路，剔除")
            if goal is None:
                self._state = "perimeter" if self._p["perimeter"] else "returning"
                self.get_logger().info(
                    f"巡邏結束：送出 {self._goal_count} 個目標，還有 {uncovered:.2f} m² 沒近距離看過")
            else:
                self._goal_count += 1
                self.get_logger().info(
                    f"巡邏目標 {self._goal_count}：({goal.x:.2f}, {goal.y:.2f})，未看過 {uncovered:.2f} m²")
        if self._state == "perimeter":
            if self._loop is None:
                self._loop = self._planner.perimeter_goals(
                    self._map, self._cost, self._p["wall_offset_m"], self._p["perimeter_spacing_m"],
                    self._pose.x, self._pose.y)
                self.get_logger().info(f"沿牆繞一圈：{len(self._loop)} 個航點")
            if self._loop:
                goal = self._loop[0]
            else:
                self._state = "returning"
                self.get_logger().info("沿牆結束，回起點")
        if self._state == "returning":
            goal = self._home
        self._send(goal, now)

    def _arrive_radius(self) -> float:
        return self._p["home_arrive_radius_m" if self._state == "returning" else "arrive_radius_m"]

    def _look(self, yaw: float) -> None:
        """原地轉向 yaw（Nav2 Spin 用相對角度），轉完或不用轉都停 dwell_s。"""
        turn = math.remainder(yaw - self._pose.yaw, math.tau)
        if abs(turn) < _TURN_MIN_RAD or not self._spin.server_is_ready():
            self._dwell()
            return
        cells = lethal_points(self._local, self._local_at, self._now(), self._buffer, self._p["base_frame"])
        if cells is None:
            self.get_logger().warning("局部 costmap 不夠新，不轉向看")
            self._dwell()
            return
        if len(cells):
            free = self._turning.free_turn(cells, turn)
            if free is None:
                self.get_logger().warning("兩側都轉不過去，不轉向看")
                self._dwell()
                return
            turn = free
        self._looking = True
        request = Spin.Goal()
        request.target_yaw = turn
        request.time_allowance.sec = _SPIN_ALLOWANCE_S

        def accepted(future) -> None:
            handle = future.result()
            if not handle.accepted:
                self._dwell()
                return
            self._spin_handle = handle
            if self._estop:              # 急停剛好在送出途中到達
                handle.cancel_goal_async()
            handle.get_result_async().add_done_callback(lambda f: self._dwell())

        self._spin.send_goal_async(request).add_done_callback(accepted)

    def _dwell(self) -> None:
        self._looking, self._spin_handle = False, None
        self._ready_at = self.get_clock().now().nanoseconds * 1e-9 + self._p["dwell_s"]

    def _ask_length(self, goal: Pose2D) -> None:
        request = ComputePathToPose.Goal()
        request.goal.header.frame_id = self._p["map_frame"]
        request.goal.pose.position.x = goal.x
        request.goal.pose.position.y = goal.y
        request.goal.pose.orientation.w = 1.0
        request.planner_id = self._p["path_planner_id"]
        request.use_start = False       # 從車現在的位置起算
        query = self._query = (goal, self.get_clock().now().nanoseconds * 1e-9)

        def accepted(future) -> None:
            handle = future.result()
            if not handle.accepted:
                self._on_length(query, None)
                return
            handle.get_result_async().add_done_callback(
                lambda f: self._on_length(query, self._path_length(goal, f.result().result.path.poses)))

        self._paths.send_goal_async(request).add_done_callback(accepted)

    def _path_length(self, goal: Pose2D, poses) -> float | None:
        """路徑長度；沒有路、或終點到不了目標的到達半徑內（NavFn 容許只到附近）回傳 None。"""
        points = [(p.pose.position.x, p.pose.position.y) for p in poses]
        if not points or math.dist(points[-1], (goal.x, goal.y)) > self._p["arrive_radius_m"]:
            return None
        return sum(math.dist(a, b) for a, b in zip(points, points[1:]))

    def _on_length(self, query, length_m: float | None) -> None:
        if query is not self._query:    # 已逾時放棄的舊回覆
            return
        self._query = None
        self._ranking.report(length_m)
        if self._ranking.goal is not None:      # 不等下一次 tick，接著問
            self._ask_length(self._ranking.goal)

    def _car_stuck(self) -> bool:
        elapsed = self.get_clock().now().nanoseconds * 1e-9 - self._sent_at
        moved = math.hypot(self._pose.x - self._sent_pose.x, self._pose.y - self._sent_pose.y)
        # 經代理（D36）時，失敗要等代理恢復完才回報，經過的時間不能拿來判斷
        quick = elapsed < _STUCK_TIME_S or self._p["goal_action"] != "navigate_to_pose"
        return quick and moved < _STUCK_MOVE_M

    def _send(self, goal: Pose2D, now: float) -> None:
        request = NavigateToPose.Goal()
        request.pose.header.frame_id = self._p["map_frame"]
        request.pose.header.stamp = self.get_clock().now().to_msg()
        request.pose.pose.position.x = goal.x
        request.pose.pose.position.y = goal.y
        request.pose.pose.orientation.z = math.sin(goal.yaw / 2)
        request.pose.pose.orientation.w = math.cos(goal.yaw / 2)
        self._goal, self._handle, self._sent_at = goal, None, now
        self._plan_misses = 0
        self._sent_pose = self._pose
        self._nav.send_goal_async(request).add_done_callback(self._on_accepted)

    def _on_plan(self, path: Path) -> None:
        """巡邏目標導航中：實際路徑連續到不了目標就取消。不另外問規劃器，以免搶掉導航正在用的請求。"""
        if (self._state != "patrol" or self._goal is None or self._handle is None
                or self._arrived or self._unreachable or not path.poses):
            return
        if path.header.stamp.sec + path.header.stamp.nanosec * 1e-9 < self._sent_at:
            return      # 上一個目標留下的路徑
        end = path.poses[-1].pose.position
        missed = math.hypot(end.x - self._goal.x, end.y - self._goal.y) > self._p["arrive_radius_m"]
        self._plan_misses = self._plan_misses + 1 if missed else 0
        if self._plan_misses >= self._p["plan_miss_limit"]:
            self._unreachable = True
            self._handle.cancel_goal_async()

    def _on_accepted(self, future) -> None:
        handle = future.result()
        if not handle.accepted:
            self._finish(False)
            return
        self._handle = handle
        if self._estop:                  # 急停剛好在送出途中到達
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(
            lambda f: self._finish(f.result().status == GoalStatus.STATUS_SUCCEEDED))

    def _finish(self, succeeded: bool) -> None:
        goal, handle = self._goal, self._handle
        self._goal, self._handle = None, None
        succeeded, self._arrived = succeeded or self._arrived, False
        unreachable, self._unreachable = self._unreachable, False
        if self._estop:      # 急停取消的目標不算失敗
            return
        # 夾在轉不開的地方時，規劃器回的常是「到不了」，所以這裡不看失敗原因
        if not succeeded and handle is not None and self._try_retreat():
            if unreachable and self._state == "patrol":
                self._planner.skip(goal)
                self._planner.avoid(goal.x, goal.y)
            return
        # handle 為 None＝目標被拒；unreachable＝規劃到不了。兩者都不是車卡住
        if not succeeded and handle is not None and not unreachable and self._try_escape():
            return
        if self._state == "patrol" and unreachable and not succeeded:
            self.get_logger().warning(f"路徑到不了 ({goal.x:.2f}, {goal.y:.2f})，放棄換下一個")
            self._planner.skip(goal)
            self._planner.avoid(goal.x, goal.y)
        elif self._state in ("patrol", "perimeter"):
            if succeeded:
                self._planner.skip(goal)
                if self._state == "patrol":
                    self._look(goal.yaw)
            elif self._planner.fail(goal, self._car_stuck(), self._p["max_stuck_retries"]):
                self.get_logger().warning(f"車沒動就失敗 ({goal.x:.2f}, {goal.y:.2f})，清 costmap 後重試")
                for client in self._clearers:
                    if client.service_is_ready():
                        client.call_async(ClearEntireCostmap.Request())
                self._ready_at = self.get_clock().now().nanoseconds * 1e-9 + self._p["start_delay_s"]
                return
            else:
                self.get_logger().warning(f"到不了 ({goal.x:.2f}, {goal.y:.2f})，換下一個")
            if self._state == "perimeter":
                self._loop.pop(0)
        elif succeeded:
            self._state = "done"
            self.get_logger().info("已回到起點，巡邏完成")
        else:
            self._return_failures += 1
            if self._return_failures >= _RETURN_RETRIES:
                self._state = "done"
                self.get_logger().error(f"回起點失敗 {_RETURN_RETRIES} 次，停止；車不在起點")
            else:
                self._ready_at = self.get_clock().now().nanoseconds * 1e-9 + self._p["start_delay_s"]


def _raise_keyboard_interrupt(*_) -> None:
    raise KeyboardInterrupt


def main() -> None:
    # 不讓 rclpy 先關掉 context，Ctrl+C／SIGTERM 時才送得出零速（D14）
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    node = CoveragePatrolNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._stop_escape()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
