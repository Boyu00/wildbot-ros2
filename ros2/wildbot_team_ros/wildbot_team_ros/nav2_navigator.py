"""Nav2Navigator（B，S03）：用 nav2_simple_commander 實作 common.types.Navigator（D04）。

MissionRunner 的要求：go_to() 回傳後 status() 立刻是 RUNNING；cancel() 之後到 Nav2 真的停下前仍是 RUNNING（D05）。
BasicNavigator 是獨立的節點，本類別只在呼叫端的執行緒 spin 它。
path_length()（S23）用 ComputePathToPose 只規劃不移動，給 TaskPlanner 依路徑長度挑目標。
"""
from __future__ import annotations

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from common.types import BehaviorStatus, Pose2D

_AMCL_WAIT_S = 10.0
# 初始位姿的不確定度（標準差）。BasicNavigator.setInitialPose() 送出的共變異數全是 0，AMCL 會把所有粒子放在同一點，
# 一開車就發散（M05 2026-12-11 Unity 實測：開車 4.5 s 後 yaw 變異數 > 0.5）。
# 取大於 MissionNode 的 localized_* 門檻，LOCALIZE 才要等 AMCL 真的用雷射收斂。
_INITIAL_STD_XY_M = 0.2
_INITIAL_STD_YAW_RAD = 0.2
# path_length() 最多等多久（s）。任務迴圈在這段時間停住，所以要短；初值，未實測規劃耗時（S23 試跑時記錄）
_PATH_TIMEOUT_S = 1.0
# 路徑終點離 goal 超過這個距離就當作到不了：D24 的 NavFn 有 tolerance，到不了時會只規劃到附近。
# 取 S03 的到達驗收（位置 ≤ 0.15 m），與 coverage_patrol_node 的 arrive_radius_m 同一個用意
_PATH_END_RADIUS_M = 0.15
# clear_costmaps() 兩個服務合計最多等多久（s）；任務迴圈在這段時間停住
_CLEAR_TIMEOUT_S = 1.0


class Nav2Navigator:
    def __init__(self, node, planner_id: str) -> None:
        """planner_id：path_length() 用的規劃器，nav2_params.yaml 的 planner_plugins 之一。
        planner_server 載了不只一個外掛，不指定的話每次都被拒絕（「planner  is not a valid planner」）。"""
        if not planner_id:
            raise ValueError("Nav2Navigator 需要 planner_id（config/coverage.yaml 的 path_planner_id）")
        self._planner_id = planner_id
        self._log = node.get_logger()
        self._nav = BasicNavigator(node_name=f"{node.get_name()}_navigator")
        self._checker_pub = self._nav.create_publisher(
            String, "goal_checker_selector",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self._rejected = False

    def go_to(self, goal: Pose2D, position_only: bool = False, precise: bool = False) -> None:
        # BT 的 GoalCheckerSelector 讀 /goal_checker_selector（transient_local）：每個目標都要明確送一次，不然會沿用上一個目標的
        if position_only:
            checker = "home_goal_checker" if precise else "explore_goal_checker"
        else:
            checker = "bridge_goal_checker" if precise else "general_goal_checker"
        self._checker_pub.publish(String(data=checker))
        # goToPose 等到 Nav2 接受或拒絕才回傳，所以回來後 status() 就是這個目標的狀態
        self._rejected = not self._nav.goToPose(self._stamped(goal))

    def status(self) -> BehaviorStatus:
        if self._rejected:
            return BehaviorStatus.FAILED
        # isTaskComplete 在沒完成時會卡 0.1 s；任務迴圈是 10 Hz，所以先不等待地收一次訊息
        rclpy.spin_once(self._nav, timeout_sec=0.0)
        future = self._nav.result_future
        if future is not None and not future.done():
            return BehaviorStatus.RUNNING
        self._nav.isTaskComplete()
        if self._nav.getResult() == TaskResult.SUCCEEDED:
            return BehaviorStatus.SUCCEEDED
        return BehaviorStatus.FAILED

    def cancel(self) -> None:
        if not self._rejected and self._nav.result_future is not None:
            self._nav.cancelTask()

    def set_initial_pose(self, pose: Pose2D) -> None:
        # /initialpose 只送一次：AMCL 還沒訂閱就送會遺失
        deadline = time.monotonic() + _AMCL_WAIT_S
        while self._nav.initial_pose_pub.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                self._log.error(f"{_AMCL_WAIT_S:.0f} s 內沒有節點訂閱 /initialpose，AMCL 有啟動嗎？")
                break
            time.sleep(0.1)
        msg = PoseWithCovarianceStamped()
        stamped = self._stamped(pose)
        msg.header = stamped.header
        msg.pose.pose = stamped.pose
        msg.pose.covariance[0] = msg.pose.covariance[7] = _INITIAL_STD_XY_M ** 2
        msg.pose.covariance[35] = _INITIAL_STD_YAW_RAD ** 2
        # 等同 BasicNavigator.setInitialPose()，只差帶共變異數
        self._nav.initial_pose_received = False
        self._nav.initial_pose = stamped
        self._nav.initial_pose_pub.publish(msg)

    def path_length(self, goal: Pose2D) -> float | None:
        """從目前位置（TF）到 goal 的規劃路徑長（m）；規劃失敗、逾時或沒有 planner_server 回 None。

        不用 BasicNavigator.getPath()：它會覆寫 goal_handle、result_future（status()、cancel() 看的是導航目標），
        而且沒有逾時。這裡另外送 ComputePathToPose，本類別記錄的導航目標不受影響。

        planner_id 是 NavFn 時把車當一個點：回傳有長度不代表車身過得去，到停靠點仍可能 NAV_FAILED。

        已知風險（待 S23 試跑確認）：planner_server 的 compute_path_to_pose 一次只跑一個目標、只留一個等待位置，
        導航中 bt_navigator 每次重新規劃也用它。兩邊的請求剛好重疊時，其中一個會被中止：
        被中止的是我們就回 None；是 bt_navigator 的就會觸發它的 recovery。
        """
        deadline = time.monotonic() + _PATH_TIMEOUT_S
        client = self._nav.compute_path_to_pose_client
        if not client.wait_for_server(timeout_sec=_PATH_TIMEOUT_S):
            self._log.warn("compute_path_to_pose 沒有回應，planner_server 有啟動嗎？")
            return None
        request = ComputePathToPose.Goal()
        request.goal = self._stamped(goal)
        request.planner_id = self._planner_id
        request.use_start = False
        sent = client.send_goal_async(request)
        rclpy.spin_until_future_complete(self._nav, sent, timeout_sec=_remaining(deadline))
        if not sent.done():
            # 之後才被接受的話也要取消，免得它在 planner_server 上佔位置
            sent.add_done_callback(_cancel_if_accepted)
            self._log.warn(f"規劃到 {goal} 的請求 {_PATH_TIMEOUT_S} s 內沒被接受，當作到不了")
            return None
        handle = sent.result()
        if handle is None or not handle.accepted:
            return None
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self._nav, result, timeout_sec=_remaining(deadline))
        if not result.done():
            handle.cancel_goal_async()
            self._log.warn(f"規劃到 {goal} 超過 {_PATH_TIMEOUT_S} s，當作到不了")
            return None
        response = result.result()
        poses = response.result.path.poses
        if response.status != GoalStatus.STATUS_SUCCEEDED or not poses:
            return None
        end = poses[-1].pose.position
        if math.hypot(end.x - goal.x, end.y - goal.y) > _PATH_END_RADIUS_M:
            return None
        return sum(
            math.hypot(b.pose.position.x - a.pose.position.x, b.pose.position.y - a.pose.position.y)
            for a, b in zip(poses, poses[1:])
        )

    def clear_costmaps(self) -> bool:
        """清除全域與局部 costmap，兩個都回應才回 True。

        不用 BasicNavigator.clearAllCostmaps()：服務不在時它會一直等，任務迴圈就停不下來。
        """
        deadline = time.monotonic() + _CLEAR_TIMEOUT_S
        futures = {}
        for name, client in (("global", self._nav.clear_costmap_global_srv), ("local", self._nav.clear_costmap_local_srv)):
            if client.wait_for_service(timeout_sec=_remaining(deadline)):
                futures[name] = client.call_async(ClearEntireCostmap.Request())
            else:
                self._log.warn(f"{name} costmap 的清除服務不在，Nav2 有啟動嗎？")
        for name, future in futures.items():
            rclpy.spin_until_future_complete(self._nav, future, timeout_sec=_remaining(deadline))
            if not future.done():
                self._log.warn(f"{name} costmap 的清除服務 {_CLEAR_TIMEOUT_S} s 內沒有回應")
        return len(futures) == 2 and all(f.done() and f.exception() is None for f in futures.values())

    def wait_until_active(self) -> None:
        """等 bt_navigator 啟用（要先給初始位姿）；啟動後馬上送目標會被拒絕。"""
        self._nav._waitForNodeToActivate("bt_navigator")

    def _stamped(self, pose: Pose2D) -> PoseStamped:
        # stamp 留 0：Nav2 與 AMCL 用最新的 TF（模擬時鐘會跳，docs/platform_notes.md）
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(pose.x)
        msg.pose.position.y = float(pose.y)
        msg.pose.orientation.z = math.sin(pose.yaw / 2.0)
        msg.pose.orientation.w = math.cos(pose.yaw / 2.0)
        return msg


def _remaining(deadline: float) -> float:
    return max(0.0, deadline - time.monotonic())


def _cancel_if_accepted(future) -> None:
    handle = future.result()
    if handle is not None and handle.accepted:
        handle.cancel_goal_async()
