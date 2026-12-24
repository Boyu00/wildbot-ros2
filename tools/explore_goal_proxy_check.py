"""探索目標代理的行為檢查（需要 ROS 2；在容器內跑：python3 tools/explore_goal_proxy_check.py，exit 0 才算通過）。

用假的 Nav2 navigate_to_pose 伺服器與假的全域 costmap，扮演 explore_lite 送目標，驗證：
1 落在致命格的目標被挪到可停靠格；2 成功與失敗（含 error_code）原樣回傳；
3 「取消全部＋新目標」時，新目標在舊目標被取消之後才送出，且不會被取消（run 3 的回起點競爭）；
4 相距不到 same_goal_m 的新目標接手同一個 Nav2 目標，不重送；
5 進行中的目標沒結束就不換（D32）：不同的新目標進來時 Nav2 只收到舊目標、沒有取消，舊目標完成後新請求拿到成功；
5b 連續三個不同的新目標也都不換；5c 負對照：舊目標已完成後，新目標照常送出；
5d 沿用的舊目標失敗時，新目標以 error_code 0 結束（不會被 explore_lite 列黑名單），5e 失敗後的新目標照常送出；
6 預檢（D33）：兩個規劃器都回「目標到不了」就不送 Nav2、以該 error_code 結束；6b 只有 GridBased 失敗、NavFn 找得到路就照送；
6c 規劃器回與目標無關的錯誤（起點被佔）、6d 規劃器沒有回應都不擋；6e 沿用舊目標期間不重複預檢；
7 失敗記憶：沿用期間失敗的舊目標，之後同一處的目標直接以同一個 error_code 結束（explore_lite 才拉得黑），遠處的目標照常送出；
8 朝向與行為樹（D34）：探索目標改用 explore_bt、朝向改成從車朝向目標；回起點的目標（起點附近）原樣不動（負對照）；
9 失敗後恢復（D34）：9a 沒雷射資料 → 等 fallback_wait_s 後呼叫 backup 0.3 m（備案）；
  9b 轉不開（假雷射左右都有東西）→ 自己走到轉得開的地方（位置移動）、不呼叫 backup，走完才回失敗；
  9c 只有一側有東西、一樣轉不開 → 也要脫困（舊邏輯在這裡判定沒被夾住而卡死）；9d 回起點的目標失敗也脫困，但不呼叫 backup；
  9e 倒退期間新請求要等倒退結束才送 Nav2。
"""
from __future__ import annotations

import math
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2" / "wildbot_team_ros"))

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from nav2_msgs.action import BackUp, ComputePathToPose, NavigateToPose
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from wildbot_team_ros.explore_goal_proxy_node import ExploreGoalProxyNode

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
fails: list[str] = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("通過  " if ok else "失敗  ") + name + (f"  {detail}" if detail else ""))
    if not ok:
        fails.append(name)


class FakeNav2(Node):
    """navigate_to_pose：每個目標跑 run_s 秒；mode 決定結果。events 記錄 (時間, 事件, 座標)。"""

    def __init__(self) -> None:
        super().__init__("fake_nav2")
        self.events: list[tuple[float, str, tuple]] = []
        self.last: dict = {}             # 最近一次收到的目標：yaw、behavior_tree
        self.run_s = 1.0
        self.mode = "succeed"
        self.server = ActionServer(self, NavigateToPose, "navigate_to_pose", self._run,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())

    def _run(self, gh):
        p = gh.request.pose.pose.position
        q = gh.request.pose.pose.orientation
        self.last = {"yaw": 2 * math.atan2(q.z, q.w), "bt": gh.request.behavior_tree}
        self.events.append((time.time(), "goal", (round(p.x, 2), round(p.y, 2))))
        end = time.time() + self.run_s
        while time.time() < end:
            if gh.is_cancel_requested:
                self.events.append((time.time(), "canceled", (round(p.x, 2), round(p.y, 2))))
                gh.canceled()
                return NavigateToPose.Result()
            time.sleep(0.02)
        result = NavigateToPose.Result()
        if self.mode == "fail":
            result.error_code = 205
            gh.abort()
        else:
            gh.succeed()
        self.events.append((time.time(), "done", (round(p.x, 2), round(p.y, 2))))
        return result


class FakePlanner(Node):
    """compute_path_to_pose：rule(planner_id, x, y) 回 "ok"｜"nopath"（208）｜"other"（205 起點被佔）｜"hang"（不回應）。"""

    def __init__(self) -> None:
        super().__init__("fake_planner")
        self.calls: list[tuple[str, float, float]] = []
        self.rule = lambda planner, x, y: "ok"
        self.server = ActionServer(self, ComputePathToPose, "compute_path_to_pose", self._run,
                                   callback_group=ReentrantCallbackGroup())

    def _run(self, gh):
        g = gh.request
        x, y = round(g.goal.pose.position.x, 2), round(g.goal.pose.position.y, 2)
        self.calls.append((g.planner_id, x, y))
        kind = self.rule(g.planner_id, x, y)
        result = ComputePathToPose.Result()
        if kind == "hang":
            time.sleep(1.0)
        if kind == "ok":
            result.path.poses = [PoseStamped(), PoseStamped()]
            gh.succeed()
        else:
            result.error_code = ComputePathToPose.Result.NO_VALID_PATH if kind == "nopath" else ComputePathToPose.Result.START_OCCUPIED
            result.error_msg = "fake"
            gh.abort()
        return result


class FakeBackup(Node):
    """backup 行為伺服器：記錄 (時間, 距離)。"""

    def __init__(self) -> None:
        super().__init__("fake_backup")
        self.calls: list[tuple[float, float]] = []
        self.server = ActionServer(self, BackUp, "backup", self._run, callback_group=ReentrantCallbackGroup())

    def _run(self, gh):
        self.calls.append((time.time(), gh.request.target.x))
        time.sleep(0.1)
        gh.succeed()
        return BackUp.Result()


class FakeBase(Node):
    """假底盤：發 map→odom（恆等）、odom→base_rotation_center、base→lidar、/scan，並照 /base_controller/cmd_vel 積分位置。
    trapped=True 時在 odom (trap_x, ±0.25) 各有一個點（車開到那裡就轉不開）；only_left=True 時只有左側（貼著一面牆）。"""

    def __init__(self) -> None:
        super().__init__("fake_base")
        self.x = self.y = self.yaw = 0.0
        self.trapped = False
        self.only_left = False
        self.trap_x = 0.9              # 兩側障礙在 odom 的 x
        self.cmds: list[tuple[float, float]] = []      # (時間, v)
        self._v = self._w = 0.0
        self._tf = TransformBroadcaster(self)
        static = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = "base_rotation_center", "lidar"
        t.transform.rotation.w = 1.0
        static.sendTransform(t)
        self.create_subscription(TwistStamped, "/base_controller/cmd_vel", self._on_cmd, 10)
        self._scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self._cost_pub = self.create_publisher(OccupancyGrid, "/local_costmap/costmap", LATCHED)
        self.create_timer(0.5, self._cost)
        self.create_timer(0.02, self._tick)
        self.create_timer(0.1, self._scan)

    def _on_cmd(self, msg: TwistStamped) -> None:
        self._v, self._w = msg.twist.linear.x, msg.twist.angular.z
        self.cmds.append((time.time(), self._v))

    def _tick(self) -> None:
        self.x += self._v * math.cos(self.yaw) * 0.02
        self.y += self._v * math.sin(self.yaw) * 0.02
        self.yaw += self._w * 0.02
        now = self.get_clock().now().to_msg()
        for parent, child, x, y, yaw in (("map", "odom", 0.0, 0.0, 0.0), ("odom", "base_rotation_center", self.x, self.y, self.yaw)):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = now, parent, child
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self._tf.sendTransform(t)

    def _scan(self) -> None:
        msg = LaserScan()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), "lidar"
        n = 450
        msg.angle_min, msg.angle_increment = -math.pi, 2 * math.pi / n
        msg.range_min, msg.range_max = 0.05, 20.0
        ranges = [math.inf] * n                       # +inf＝沒打到
        sides = [0.25] * (self.trapped or self.only_left) + [-0.25] * (self.trapped and not self.only_left)
        c, si = math.cos(self.yaw), math.sin(self.yaw)
        for side in sides:                            # 障礙固定在 odom 的 (trap_x, ±0.25)，車會離它們而去
            dx, dy = self.trap_x - self.x, side - self.y
            bearing = math.atan2(-si * dx + c * dy, c * dx + si * dy)
            ranges[round((bearing + math.pi) / msg.angle_increment) % n] = math.hypot(dx, dy)
        msg.ranges = ranges
        self._scan_pub.publish(msg)

    def _cost(self) -> None:
        """空的局部 costmap（odom）：障礙只由雷射提供。"""
        msg = OccupancyGrid()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), "odom"
        msg.info.resolution, msg.info.width, msg.info.height = 0.05, 60, 60
        msg.data = [0] * 3600
        self._cost_pub.publish(msg)

    def drive_to(self, x: float, seconds: float) -> None:
        """讓車以固定速度前進到 x（模擬開進窄處；走的是 cmd_vel 以外的捷徑，只用來造出軌跡）。"""
        steps = max(1, round(seconds / 0.05))
        start = self.x
        for i in range(steps):
            self.x = start + (x - start) * (i + 1) / steps
            time.sleep(0.05)


def costmap_msg() -> OccupancyGrid:
    msg = OccupancyGrid()
    msg.info.resolution, msg.info.width, msg.info.height = 0.05, 60, 60
    msg.info.origin.position.x = msg.info.origin.position.y = 0.0
    data = np.zeros((60, 60), dtype=np.int8)
    data[28:33, 28:33] = 100                       # 中央 0.25 m 見方的致命塊
    msg.data = data.ravel().tolist()
    msg.header.frame_id = "map"
    return msg


def goal(x: float, y: float) -> NavigateToPose.Goal:
    g = NavigateToPose.Goal()
    g.pose.header.frame_id = "map"
    g.pose.pose.position.x, g.pose.pose.position.y = x, y
    g.pose.pose.orientation.w = 1.0
    return g


def wait(future, timeout=8.0):
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    done.wait(timeout)
    return future.result() if future.done() else None


def main() -> int:
    repo = Path(__file__).resolve().parents[1]
    rclpy.init(args=["--ros-args", "-p", "fallback_wait_s:=0.3", "-p", "explore_bt:=/fake/navigate_real_explore.xml",
                     "-p", f"geometry_file:={repo / 'ros2' / 'wildbot_team_ros' / 'config' / 'robot_geometry.yaml'}"])
    nav = FakeNav2()
    planner = FakePlanner()
    backup = FakeBackup()
    base = FakeBase()
    proxy = ExploreGoalProxyNode()
    helper = rclpy.create_node("explore_stub")
    pub = helper.create_publisher(OccupancyGrid, "/global_costmap/costmap", LATCHED)
    pub.publish(costmap_msg())
    client = ActionClient(helper, NavigateToPose, "explore_navigate_to_pose")
    executor = MultiThreadedExecutor(num_threads=8)
    for node in (nav, planner, backup, base, proxy, helper):
        executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    time.sleep(1.0)
    try:
        assert client.wait_for_server(timeout_sec=5.0), "explore_navigate_to_pose 沒有伺服器"

        # 1 致命格上的目標被挪走
        nav.events.clear(); nav.run_s = 0.3
        handle = wait(client.send_goal_async(goal(1.5, 1.5)))        # 中央致命塊的中心
        res = wait(handle.get_result_async())
        sent = [e for e in nav.events if e[1] == "goal"]
        moved = bool(sent) and math.hypot(sent[0][2][0] - 1.5, sent[0][2][1] - 1.5) >= 0.15
        check("1 致命格上的目標被挪到離不可通行格 ≥ 0.15 m", moved, f"轉發座標 {sent[0][2] if sent else None}")
        check("1 成功結果原樣回傳", res is not None and res.status == GoalStatus.STATUS_SUCCEEDED)

        # 1b 本來就可停靠的目標不動
        nav.events.clear()
        handle = wait(client.send_goal_async(goal(0.5, 0.5))); wait(handle.get_result_async())
        sent = [e for e in nav.events if e[1] == "goal"]
        check("1b 可停靠的目標不動", bool(sent) and sent[0][2] == (0.5, 0.5), f"{sent[0][2] if sent else None}")

        # 2 失敗與 error_code 原樣回傳
        nav.events.clear(); nav.mode = "fail"
        handle = wait(client.send_goal_async(goal(0.5, 0.5))); res = wait(handle.get_result_async())
        check("2 Nav2 失敗：狀態 ABORTED 且 error_code 保留", res is not None and res.status == GoalStatus.STATUS_ABORTED
              and res.result.error_code == 205, f"status={res.status if res else None} code={res.result.error_code if res else None}")
        nav.mode = "succeed"
        proxy._failed.clear()

        # 3 取消全部＋新目標（explore_lite stop() 的順序）
        nav.events.clear(); nav.run_s = 3.0
        first = wait(client.send_goal_async(goal(0.5, 0.5))); time.sleep(0.5)
        client._cancel_goal_async  # noqa: B018  確認私有 API 還在，缺了就會在這行丟例外
        cancel = helper.create_client(CancelGoal, "/explore_navigate_to_pose/_action/cancel_goal")
        cancel.wait_for_service(timeout_sec=3.0)
        # 暖機：服務第一次呼叫偶爾在伺服器端還沒配對好時遺失；先用一個不存在的 goal id 確認往返通了，
        # 否則下面「取消全部」可能根本沒送達（這一項現在真的依賴取消全部，不能靠新目標順便取消）
        probe = CancelGoal.Request()
        probe.goal_info.goal_id.uuid = [1] * 16
        check("3 前置：取消服務往返正常（暖機）", wait(cancel.call_async(probe), 3.0) is not None)
        request = CancelGoal.Request()                        # 全零的 goal id＋零時間 = 取消全部
        cancel.call_async(request)
        second_future = client.send_goal_async(goal(2.5, 0.5))
        second = wait(second_future)
        nav.run_s = 0.5
        res2 = wait(second.get_result_async(), 10.0)
        kinds = [(e[1], e[2]) for e in nav.events]
        canceled_first = ("canceled", (0.5, 0.5)) in kinds
        second_ok = ("done", (2.5, 0.5)) in kinds and ("canceled", (2.5, 0.5)) not in kinds
        ordered = canceled_first and kinds.index(("canceled", (0.5, 0.5))) < kinds.index(("goal", (2.5, 0.5))) if ("goal", (2.5, 0.5)) in kinds else False
        check("3 舊目標先被取消，新目標才送出", ordered, str(kinds))
        check("3 新目標（回起點）沒有被取消、成功完成", second_ok and res2 is not None and res2.status == GoalStatus.STATUS_SUCCEEDED)
        wait(first.get_result_async())

        # 3b 顛倒順序：新目標先到、取消全部晚到，新目標不能被取消
        nav.events.clear(); nav.run_s = 3.0
        old = wait(client.send_goal_async(goal(0.5, 0.5))); time.sleep(0.5)
        new_future = client.send_goal_async(goal(2.5, 0.5)); new = wait(new_future)
        cancel.call_async(CancelGoal.Request())               # 在新目標被接受之後才取消全部
        nav.run_s = 0.5
        res3 = wait(new.get_result_async(), 10.0)
        kinds = [(e[1], e[2]) for e in nav.events]
        check("3b 取消全部晚到：新目標仍成功完成、沒有被取消",
              ("done", (2.5, 0.5)) in kinds and ("canceled", (2.5, 0.5)) not in kinds
              and res3 is not None and res3.status == GoalStatus.STATUS_SUCCEEDED, str(kinds))
        wait(old.get_result_async())

        # 4 相距不到 0.3 m 的新目標接手同一個 Nav2 目標
        nav.events.clear(); nav.run_s = 2.0
        a = wait(client.send_goal_async(goal(0.5, 1.5))); time.sleep(0.4)
        b = wait(client.send_goal_async(goal(0.6, 1.55)))
        rb = wait(b.get_result_async(), 10.0); ra = wait(a.get_result_async(), 10.0)
        sent = [e for e in nav.events if e[1] == "goal"]
        check("4 相近的新目標不重送 Nav2", len(sent) == 1, f"Nav2 收到 {len(sent)} 個目標")
        check("4 新目標拿到成功結果", rb is not None and rb.status == GoalStatus.STATUS_SUCCEEDED)
        check("4 舊目標以 error_code 0 結束（explore_lite 不會列黑名單）",
              ra is not None and ra.result.error_code == 0 and ra.status != GoalStatus.STATUS_SUCCEEDED,
              f"status={ra.status if ra else None}")

        A, B = (0.5, 2.0), (2.5, 0.5)

        # 5 進行中的 A 還沒結束：B 不換
        nav.events.clear(); nav.run_s = 2.0
        a = wait(client.send_goal_async(goal(*A))); time.sleep(0.4)
        b = wait(client.send_goal_async(goal(*B)))
        rb = wait(b.get_result_async(), 10.0); wait(a.get_result_async(), 10.0)
        kinds = [(e[1], e[2]) for e in nav.events]
        check("5 A 還沒結束：Nav2 只收到 A、沒有取消、沒有 B", kinds.count(("goal", A)) == 1 and ("goal", B) not in kinds
              and not any(k[0] == "canceled" for k in kinds), str(kinds))
        check("5 B 拿到成功結果（A 完成後）", rb is not None and rb.status == GoalStatus.STATUS_SUCCEEDED)

        # 5b 連續三個不同的新目標都不換
        nav.events.clear(); nav.run_s = 2.0
        a = wait(client.send_goal_async(goal(*A))); time.sleep(0.3)
        others = [wait(client.send_goal_async(goal(x, y))) for x, y in ((2.5, 0.5), (1.5, 2.5), (0.3, 0.3))]
        for h in others:
            wait(h.get_result_async(), 10.0)
        wait(a.get_result_async(), 10.0)
        kinds = [(e[1], e[2]) for e in nav.events]
        check("5b 連續三個新目標：Nav2 仍只收到 A、沒有取消", [k for k in kinds if k[0] in ("goal", "canceled")] == [("goal", A)], str(kinds))

        # 5c 負對照：A 已完成，B 照常送出（不是永遠沿用）
        nav.events.clear(); nav.run_s = 0.3
        a = wait(client.send_goal_async(goal(*A))); wait(a.get_result_async(), 10.0); time.sleep(0.2)
        b = wait(client.send_goal_async(goal(*B))); rb = wait(b.get_result_async(), 10.0)
        kinds = [(e[1], e[2]) for e in nav.events]
        check("5c A 已完成：B 照常送出並完成", ("goal", B) in kinds and ("done", B) in kinds
              and rb is not None and rb.status == GoalStatus.STATUS_SUCCEEDED, str(kinds))

        # 5d 沿用的 A 失敗（205）：B 不能背黑名單（error_code 0）
        nav.events.clear(); nav.run_s = 1.5; nav.mode = "fail"
        a = wait(client.send_goal_async(goal(*A))); time.sleep(0.4)
        b = wait(client.send_goal_async(goal(*B)))
        rb = wait(b.get_result_async(), 10.0); wait(a.get_result_async(), 10.0)
        check("5d 沿用的舊目標失敗：新目標 ABORTED 且 error_code 0", rb is not None
              and rb.status == GoalStatus.STATUS_ABORTED and rb.result.error_code == 0,
              f"status={rb.status if rb else None} code={rb.result.error_code if rb else None}")

        check("5d 失敗的 A 被記住", any(abs(f[0] - A[0]) < 1e-6 and abs(f[1] - A[1]) < 1e-6 and f[2] == 205 for f in proxy._failed),
              str(proxy._failed))
        proxy._failed.clear()

        # 5e 負對照：A 失敗結束後，B 照常送出
        nav.events.clear(); nav.run_s = 0.3
        a = wait(client.send_goal_async(goal(*A))); wait(a.get_result_async(), 10.0); time.sleep(0.2)
        nav.mode = "succeed"
        b = wait(client.send_goal_async(goal(*B))); rb = wait(b.get_result_async(), 10.0)
        check("5e A 已失敗結束：B 照常送出並成功", ("goal", B) in [(e[1], e[2]) for e in nav.events]
              and rb is not None and rb.status == GoalStatus.STATUS_SUCCEEDED)
        nav.mode = "succeed"
        proxy._failed.clear()                  # 5e 的 A 在 fail 模式下也被記成失敗了，後面的測試要用乾淨的記憶

        # 6 預檢：兩個規劃器都回「到不了」→ 不送 Nav2，回 208
        U = (2.0, 1.0)
        planner.rule = lambda pid, x, y: "nopath" if (x, y) == U else "ok"
        planner.calls.clear(); nav.events.clear(); nav.run_s = 0.3
        h = wait(client.send_goal_async(goal(*U))); rh = wait(h.get_result_async(), 15.0)
        check("6 兩個規劃器都到不了：ABORTED 且 error_code 208（讓 explore_lite 拉黑）", rh is not None
              and rh.status == GoalStatus.STATUS_ABORTED and rh.result.error_code == 208,
              f"status={rh.status if rh else None} code={rh.result.error_code if rh else None}")
        check("6 Nav2 沒有收到目標；規劃器依序問了 GridBased、NavFn", not any(e[1] == "goal" for e in nav.events)
              and [c[0] for c in planner.calls] == ["GridBased", "NavFn"], f"{nav.events} {planner.calls}")

        # 6b 負對照：只有 GridBased 失敗，NavFn 找得到 → 照送（與行為樹的備援一致）
        planner.rule = lambda pid, x, y: "nopath" if (pid == "GridBased" and (x, y) == U) else "ok"
        planner.calls.clear(); nav.events.clear()
        h = wait(client.send_goal_async(goal(*U))); rh = wait(h.get_result_async(), 15.0)
        check("6b NavFn 找得到路：目標照送並成功", ("goal", U) in [(e[1], e[2]) for e in nav.events]
              and rh is not None and rh.status == GoalStatus.STATUS_SUCCEEDED, f"{nav.events} {planner.calls}")

        # 6c 負對照：規劃器回與目標無關的錯誤（起點被佔）→ 不擋
        planner.rule = lambda pid, x, y: "other"
        nav.events.clear()
        h = wait(client.send_goal_async(goal(*U))); rh = wait(h.get_result_async(), 15.0)
        check("6c 與目標無關的規劃錯誤：不擋，照送", ("goal", U) in [(e[1], e[2]) for e in nav.events]
              and rh is not None and rh.status == GoalStatus.STATUS_SUCCEEDED, str(nav.events))

        # 6d 負對照：規劃器沒有回應（逾時）→ 不擋
        planner.rule = lambda pid, x, y: "hang"
        proxy._precheck_timeout_s = 0.3
        nav.events.clear()
        h = wait(client.send_goal_async(goal(*U))); rh = wait(h.get_result_async(), 15.0)
        check("6d 規劃器逾時：不擋，照送", ("goal", U) in [(e[1], e[2]) for e in nav.events]
              and rh is not None and rh.status == GoalStatus.STATUS_SUCCEEDED, str(nav.events))
        proxy._precheck_timeout_s = 7.0
        planner.rule = lambda pid, x, y: "ok"

        # 6e 沿用舊目標期間不重複預檢（只在要送出時問）
        planner.calls.clear(); nav.events.clear(); nav.run_s = 1.5
        a = wait(client.send_goal_async(goal(*A))); time.sleep(0.4)
        b = wait(client.send_goal_async(goal(*B)))
        wait(b.get_result_async(), 10.0); wait(a.get_result_async(), 10.0)
        check("6e 沿用期間規劃器只被問到 A（沒問 B）", {(c[1], c[2]) for c in planner.calls} == {A}, str(planner.calls))

        # 7 失敗記憶：A 在沿用期間失敗 → 之後 A 附近的目標直接回同一個失敗碼；遠處的照常
        proxy._failed.clear()
        nav.events.clear(); nav.run_s = 1.2; nav.mode = "fail"
        a = wait(client.send_goal_async(goal(*A))); time.sleep(0.4)
        b = wait(client.send_goal_async(goal(*B)))
        wait(b.get_result_async(), 10.0); wait(a.get_result_async(), 10.0); time.sleep(0.2)
        nav.mode = "succeed"; nav.events.clear(); nav.run_s = 0.3
        near = (A[0] + 0.1, A[1] + 0.1)                 # 離 A 約 0.14 m，在 failed_radius_m 內
        h = wait(client.send_goal_async(goal(*near))); rh = wait(h.get_result_async(), 10.0)
        check("7 失敗過的 A 附近的目標：直接 ABORTED 且 error_code 205、Nav2 沒收到", rh is not None
              and rh.status == GoalStatus.STATUS_ABORTED and rh.result.error_code == 205
              and not any(e[1] == "goal" for e in nav.events), f"code={rh.result.error_code if rh else None} {nav.events}")
        far = (A[0] + 0.5, A[1])                        # 離 A 0.5 m，在範圍外
        h = wait(client.send_goal_async(goal(*far))); rh = wait(h.get_result_async(), 10.0)
        check("7 負對照：離 A 0.5 m 的目標照常送出並成功", ("goal", far) in [(e[1], e[2]) for e in nav.events]
              and rh is not None and rh.status == GoalStatus.STATUS_SUCCEEDED, str(nav.events))
        proxy._failed.clear()

        # 8 朝向與行為樹（D34）：探索目標用 explore_bt、朝向朝向目標；回起點的目標（起點在 (0,0)）不動
        nav.mode = "succeed"; nav.run_s = 0.3; nav.events.clear(); nav.last = {}
        base.x = base.y = 0.0
        handle = wait(client.send_goal_async(goal(1.0, 1.0))); wait(handle.get_result_async())
        check("8 探索目標：行為樹改為 explore_bt", nav.last.get("bt") == "/fake/navigate_real_explore.xml", str(nav.last))
        check("8 探索目標：朝向從車朝向目標（45°）", abs(nav.last.get("yaw", 9) - math.pi / 4) < 0.02, str(nav.last))
        nav.last = {}
        handle = wait(client.send_goal_async(goal(0.1, 0.1))); wait(handle.get_result_async())
        check("8 負對照：回起點的目標不換行為樹、不改朝向", nav.last.get("bt") == "" and abs(nav.last.get("yaw", 9)) < 0.02, str(nav.last))

        # 9a 雷射沒有東西（沒被夾住）→ 備案
        nav.mode = "fail"; nav.run_s = 0.2; nav.events.clear(); backup.calls.clear(); base.cmds.clear()
        t0 = time.time()
        h = wait(client.send_goal_async(goal(2.0, 2.0))); rh = wait(h.get_result_async(), 10.0)
        check("9a 沒被夾住：等 fallback_wait_s 後呼叫 backup 0.3 m、再回失敗", len(backup.calls) == 1
              and abs(backup.calls[0][1] + 0.3) < 1e-6 and backup.calls[0][0] - t0 >= 0.3 + 0.2
              and rh is not None and rh.status == GoalStatus.STATUS_ABORTED and rh.result.error_code == 205,
              f"backup={backup.calls} code={rh.result.error_code if rh else None}")
        check("9a 沒有倒退指令", not any(v < 0 for _, v in base.cmds), str(base.cmds[:3]))
        proxy._failed.clear()

        # 9b 轉不開：自己脫困，不呼叫 backup
        base.trapped = True; base.x = base.y = base.yaw = 0.0
        time.sleep(0.4)                                  # 讓代理收到有左右兩點的雷射
        nav.mode = "succeed"; nav.run_s = 1.8
        h = wait(client.send_goal_async(goal(2.0, 2.0)))   # Nav2 假裝在跑；同時車開進窄處、留下軌跡
        base.drive_to(0.9, 1.2)
        nav.mode = "fail"
        x_fail = base.x
        backup.calls.clear(); base.cmds.clear()
        rh = wait(h.get_result_async(), 20.0)
        moving = [v for _, v in base.cmds if v != 0.0]
        check("9b 轉不開：收到脫困速度指令", len(moving) >= 3, f"{len(moving)} 個非零速度")
        check("9b 車離開了原地", abs(x_fail - base.x) >= 0.1, f"{x_fail:.2f} → {base.x:.2f}")
        check("9b 沒有呼叫 backup 備案", len(backup.calls) == 0, str(backup.calls))
        check("9b 走完才回失敗（ABORTED、error_code 205）", rh is not None and rh.status == GoalStatus.STATUS_ABORTED
              and rh.result.error_code == 205, f"{rh.status if rh else None}")
        check("9b 結束時最後一個指令是零速", bool(base.cmds) and base.cmds[-1][1] == 0.0, str(base.cmds[-2:]))
        proxy._failed.clear()
        time.sleep(0.3)

        # 9c 只有一側有東西、一樣轉不開 → 也要脫困
        base.trapped = False; base.only_left = True; base.x = base.y = base.yaw = 0.0
        time.sleep(0.4)
        nav.mode = "succeed"; nav.run_s = 1.0
        h = wait(client.send_goal_async(goal(2.0, 1.0)))
        base.drive_to(0.9, 0.6)
        nav.mode = "fail"
        backup.calls.clear(); base.cmds.clear(); x_fail = base.x
        rh = wait(h.get_result_async(), 20.0)
        check("9c 只有一側有東西也轉不開：脫困、不呼叫 backup", any(v != 0.0 for _, v in base.cmds) and not backup.calls,
              f"非零速度 {sum(v != 0.0 for _, v in base.cmds)} 個、backup {backup.calls}")
        proxy._failed.clear()

        # 9d 回起點的目標失敗：也脫困，但不呼叫 backup（它的行為樹已經試過）
        base.only_left = False; base.trapped = True; base.trap_x = 0.0; base.x = base.y = base.yaw = 0.0
        time.sleep(0.4)
        nav.mode = "fail"; nav.run_s = 0.2; backup.calls.clear(); base.cmds.clear()
        h = wait(client.send_goal_async(goal(0.1, 0.1))); rh = wait(h.get_result_async(), 20.0)
        check("9d 回起點的目標失敗：有脫困、沒有呼叫 backup", len(backup.calls) == 0 and any(v != 0.0 for _, v in base.cmds)
              and rh is not None and rh.status == GoalStatus.STATUS_ABORTED, f"backup={backup.calls} cmds={len(base.cmds)}")
        proxy._failed.clear()
        base.trapped = False

        # 10 巡邏目標比照探索目標（D36）：另一個伺服器 patrol_navigate_to_pose，處理相同，只是不記失敗目標
        patrol = ActionClient(helper, NavigateToPose, "patrol_navigate_to_pose")
        assert patrol.wait_for_server(timeout_sec=5.0), "patrol_navigate_to_pose 沒有伺服器"
        base.x = base.y = base.yaw = 0.0
        nav.mode = "succeed"; nav.run_s = 0.3; nav.events.clear(); nav.last = {}
        h = wait(patrol.send_goal_async(goal(1.0, 1.0))); rh = wait(h.get_result_async(), 10.0)
        check("10a 巡邏目標：行為樹改為 explore_bt、朝向朝向目標（45°）、成功結果原樣回傳",
              nav.last.get("bt") == "/fake/navigate_real_explore.xml" and abs(nav.last.get("yaw", 9) - math.pi / 4) < 0.02
              and rh is not None and rh.status == GoalStatus.STATUS_SUCCEEDED, str(nav.last))
        nav.mode = "fail"; nav.run_s = 0.2; nav.events.clear(); backup.calls.clear(); proxy._failed.clear()
        h = wait(patrol.send_goal_async(goal(2.0, 2.0))); rh = wait(h.get_result_async(), 10.0)
        check("10b 巡邏目標失敗：error_code 205 回給呼叫端、也做了失敗後的恢復（backup 一次）",
              rh is not None and rh.status == GoalStatus.STATUS_ABORTED and rh.result.error_code == 205
              and len(backup.calls) == 1, f"code={rh.result.error_code if rh else None} backup={backup.calls}")
        check("10b 巡邏目標的失敗不進失敗記憶", not proxy._failed, str(proxy._failed))
        nav.events.clear()
        h = wait(patrol.send_goal_async(goal(2.0, 2.0))); rh = wait(h.get_result_async(), 10.0)
        check("10c 同一個巡邏目標再送（巡邏清 costmap 後重試）：照常送 Nav2、不被記憶拒絕",
              ("goal", (2.0, 2.0)) in [(e[1], e[2]) for e in nav.events], str(nav.events))
        proxy._failed.clear()
        nav.events.clear()
        h = wait(client.send_goal_async(goal(2.0, 2.0))); rh = wait(h.get_result_async(), 10.0)
        h = wait(client.send_goal_async(goal(2.0, 2.0))); nav.events.clear(); rh = wait(h.get_result_async(), 10.0)
        check("10d 負對照：探索目標失敗後同處再送仍被記憶拒絕（行為沒被改壞）",
              rh is not None and rh.result.error_code == 205 and not any(e[1] == "goal" for e in nav.events), str(nav.events))
        proxy._failed.clear()
        nav.mode = "succeed"
    except AssertionError as err:
        check(str(err), False)
    finally:
        executor.shutdown()
        rclpy.try_shutdown()
    print("結果：" + ("全部通過" if not fails else f"{len(fails)} 項失敗"))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
