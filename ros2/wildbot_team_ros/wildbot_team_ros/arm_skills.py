"""ArmSkills（C，M05）：手臂姿態與夾取，對應 class_mission_ros.puml 的 ArmSkills。

- 每個指令都是一個 FollowJointTrajectory goal（/arm_controller/follow_joint_trajectory），
  arm_1_joint、arm_2_joint、gripper_joint 三軸一起送（D14），每個角度先經 ArmLimits.clamp_rad() 夾限。
- 方法會卡住直到 action 回結果或逾時（MissionNode 讓 executor 在另一個執行緒轉，所以等得到結果）。
  模擬的 Unity 手臂一次只處理一個指令、約 5 s 才回報（D10），所以一定要等結果再送下一個。
- 姿態表：configs/arm_poses_sim.yaml（S06）、configs/arm_poses_real.yaml（M01），格式

      poses:
        HOME: {arm_1_deg: 35.0, arm_2_deg: 60.0, gripper_deg: 228.0}
        ...
      gripper_closed_deg: ...       # grasp() 夾合時送的夾爪角度
      gripper_empty_margin_deg: ... # 夾合後實際角度離 gripper_closed_deg 在這範圍內 → 沒夾到
      use_pre_grasp: true           # 可省略（預設 true）；false＝grasp() 不經 PRE_GRASP，直接到 GRASP

  值是 null 的姿態不能用：move_to() 回 False 並記錄原因（S06／M01 實測後填入）。
- grasp()：PRE_GRASP（use_pre_grasp 為 false 時跳過）→ GRASP → 夾合（GRASP 的手臂角度＋gripper_closed_deg）→ 等 settle_s 讀 /joint_states 的夾爪角度
  → 有夾到才 CARRY（保持夾合）並回 True；沒夾到回 False（手臂留在原地，由 RECOVERY 回 HOME 張開）。
- holding()：grasp() 成功之後，夾爪角度仍不在「全合」範圍內。release() 之後為 False。
- 維持當前位置（hold，實車用；M01，2026-12-17 組員 A／組員 B 在車上試過）：舵機停在離目標 1.3–2.3° 的地方會一直出力發熱
  （夾著罐子頂著 gripper_closed_deg 約 45 s 就過熱）。hold 開啟時，每個指令送完（不論成功、失敗或逾時）
  都等 /joint_states 三軸停住（joints_settled），再把「當前角度」經 ArmLimits 夾限後當新目標送一次。
  夾罐時夾爪被罐子擋住，就維持在擋住的角度。模擬（Unity 每個指令約 5 s，D10）預設不開。
- 夾罐後重送（M02，2026-12-19 組員 A 台架實測）：抬到 CARRY 時夾爪先被壓緊，hold 在這時讀值送出；
  約 1 s 後上游防卡死把夾爪退回，目標就比實際緊 3–4 ticks，舵機一直出力升溫。
  所以 grasp() 到 CARRY 後再等 regrip_delay_s（預設 3 s），重讀當前角度再送一次。等待中急停就不送。
- 急停：MissionNode 收到 /team/estop＝True 時呼叫 _set_abort(True)，正在等的手臂指令立刻取消並回 False，
  之後的指令在解除前都不送（手臂動作會卡住任務迴圈，不能等它做完才處理急停）。
"""
from __future__ import annotations

import math
import threading
import time

from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

from common.safety import ArmLimits
from wildbot_team_ros._ros_io_math import every_period, gripper_is_empty, joints_settled

ACTION_NAME = "/arm_controller/follow_joint_trajectory"
JOINT_STATE_HZ = 15.0   # 上游 joint_state_broadcaster（controllers.yaml state_publish_rate 15）


class ArmSkills:
    def __init__(
        self,
        node: Node,
        limits: ArmLimits,
        poses_config: dict,
        joint_names: list[str],
        gripper_joint: str,
        move_time_s: float,
        result_timeout_s: float,
        settle_s: float,
        hold: dict | None = None,
    ) -> None:
        """hold：None＝不維持當前位置；否則 {settle_tol_rad, settle_count, poll_s, timeout_s, move_time_s, regrip_delay_s}。

        regrip_delay_s 可省略或 ≤ 0：grasp() 到 CARRY 後不重送。"""
        if gripper_joint not in joint_names:
            raise ValueError(f"gripper_joint {gripper_joint} 不在 joint_names {joint_names}")
        self._node = node
        self._limits = limits
        self._joint_names = list(joint_names)
        self._gripper_joint = gripper_joint
        self._gripper_index = self._joint_names.index(gripper_joint)
        self._move_time_s = move_time_s
        self._result_timeout_s = result_timeout_s
        self._settle_s = settle_s
        self._poses_rad, self._pose_errors = _parse_poses(poses_config.get("poses") or {}, self._joint_names)
        self._closed_rad = _deg_or_none(poses_config.get("gripper_closed_deg"))
        self._empty_margin_rad = _deg_or_none(poses_config.get("gripper_empty_margin_deg"))
        self._use_pre_grasp = bool(poses_config.get("use_pre_grasp", True))
        self._client = ActionClient(node, FollowJointTrajectory, ACTION_NAME)
        self._lock = threading.Lock()
        self._gripper_rad: float | None = None
        self._last_pose: str | None = None
        self._grasped = False
        self._abort = threading.Event()
        self._goal_handle = None
        self._hold = hold
        self._joint_samples: list[list[float]] = []

    # MissionNode 的急停與結束時呼叫（私有：不在類別圖上）
    def _set_abort(self, abort: bool) -> None:
        if abort:
            self._abort.set()
            self._cancel()
        else:
            self._abort.clear()

    def _cancel(self) -> None:
        handle = self._goal_handle
        if handle is not None:
            handle.cancel_goal_async()

    # RosIO 收到 /joint_states 時呼叫（私有：不在類別圖上）
    def _on_gripper(self, position_rad: float) -> None:
        with self._lock:
            self._gripper_rad = position_rad

    # RosIO 收到 /joint_states 時呼叫（私有）：hold 判斷停住用
    def _on_joint_states(self, names: list[str], positions: list[float]) -> None:
        if not all(j in names for j in self._joint_names):
            return
        sample = [positions[names.index(j)] for j in self._joint_names]
        with self._lock:
            self._joint_samples.append(sample)
            del self._joint_samples[:-50]

    def move_to(self, pose: str) -> bool:
        """到指定姿態；已經在這個姿態（上一個成功的指令就是它）時直接回 True。"""
        if pose == self._last_pose:
            return True
        positions = self._poses_rad.get(pose)
        if positions is None:
            reason = self._pose_errors.get(pose, "姿態表沒有這個姿態")
            self._node.get_logger().error(f"move_to({pose}) 失敗：{reason}")
            return False
        ok = self._send(positions)
        self._last_pose = pose if ok else None
        return ok

    def grasp(self) -> bool:
        if self._closed_rad is None or self._empty_margin_rad is None:
            self._node.get_logger().error("grasp() 失敗：姿態表的 gripper_closed_deg、gripper_empty_margin_deg 未填（S06／M01）")
            return False
        if self._use_pre_grasp and not self.move_to("PRE_GRASP"):
            return False
        if not self.move_to("GRASP"):
            return False
        closed = list(self._poses_rad["GRASP"])
        closed[self._gripper_index] = self._closed_rad
        self._last_pose = None
        # 夾到東西時夾爪到不了全合角度，action 可能回報誤差過大，所以結果只記錄、以實際角度判斷
        if not self._send(closed):
            self._node.get_logger().warning("夾合指令沒有回報成功，改以 /joint_states 的夾爪角度判斷")
        time.sleep(self._settle_s)
        with self._lock:
            measured = self._gripper_rad
        if measured is None:
            self._node.get_logger().error("grasp() 失敗：沒有收到 /joint_states 的夾爪角度")
            return False
        if gripper_is_empty(measured, self._closed_rad, self._empty_margin_rad):
            self._node.get_logger().warning(f"沒夾到：夾爪 {math.degrees(measured):.1f}°，幾乎全合")
            return False
        carry = self._poses_rad.get("CARRY")
        if carry is None:
            self._node.get_logger().error(f"grasp() 失敗：{self._pose_errors.get('CARRY', '沒有 CARRY 姿態')}")
            return False
        carry = list(carry)
        carry[self._gripper_index] = self._closed_rad   # 搬運時保持夾合
        if not self._send(carry):
            self._node.get_logger().warning("CARRY 指令沒有回報成功（夾爪可能因夾著目標而不到位）")
        self._grasped = True
        self._regrip()
        return True

    def _regrip(self) -> None:
        """CARRY 後等夾爪被防卡死退回、停住，再把當前角度當目標送一次（M02）。

        急停時 _abort.wait() 立刻醒來、不送。夾著目標，所以不論有沒有重送，grasp() 都回 True。"""
        if self._hold is None:
            return
        delay_s = float(self._hold.get("regrip_delay_s") or 0.0)
        if delay_s <= 0.0:
            return
        if self._abort.wait(delay_s):
            return
        self._hold_current()

    def release(self) -> bool:
        """先把手臂降到 RELEASE 的高度、夾爪維持現在的角度（罐子還夾著），停住後才張開，再回 HOME。

        一次送 RELEASE 會讓手臂下降與夾爪張開同時進行，罐子可能還沒落地就鬆開（M02，組員 A 2026-12-21）。
        降下時夾爪到不了指令角度（被罐子擋住）也照樣往下張開，與 grasp() 的夾合一樣只記警告。"""
        self._grasped = False
        self._last_pose = None
        lower = self._poses_rad.get("RELEASE")
        if lower is None:
            self._node.get_logger().error(f"release() 失敗：{self._pose_errors.get('RELEASE', '沒有 RELEASE 姿態')}")
            return False
        lower = list(lower)
        with self._lock:
            measured = self._gripper_rad
        if measured is not None:
            lower[self._gripper_index] = measured
        elif self._closed_rad is not None:
            lower[self._gripper_index] = self._closed_rad
        if not self._send(lower):
            if self._abort.is_set():
                return False
            self._node.get_logger().warning("放低指令沒有回報成功（夾爪夾著罐子可能不到位），照樣張開")
        time.sleep(self._settle_s)
        return self.move_to("RELEASE") and self.move_to("HOME")

    def holding(self) -> bool:
        if not self._grasped:
            return False
        with self._lock:
            measured = self._gripper_rad
        if measured is None:
            return False
        return not gripper_is_empty(measured, self._closed_rad, self._empty_margin_rad)

    def _send(self, positions_rad: list[float]) -> bool:
        ok = self._send_goal(positions_rad, self._move_time_s)
        if self._hold is not None and not self._abort.is_set():
            self._hold_current()
        return ok

    def _hold_current(self) -> None:
        """等三軸停住，再把當前角度當目標送一次（不再 hold）。停不住也照樣送，記警告。"""
        h = self._hold
        with self._lock:
            self._joint_samples.clear()
        deadline = time.monotonic() + h["timeout_s"]
        settled = False
        while time.monotonic() < deadline and not self._abort.is_set():
            with self._lock:
                samples = list(self._joint_samples)
            # /joint_states 15 Hz，但舵機每顆約 4 Hz 才更新：每 poll_s 取一筆再比
            if joints_settled(every_period(samples, h["poll_s"], JOINT_STATE_HZ), h["settle_tol_rad"], h["settle_count"]):
                settled = True
                break
            time.sleep(0.05)
        if self._abort.is_set():
            return
        with self._lock:
            current = list(self._joint_samples[-1]) if self._joint_samples else None
        if current is None:
            self._node.get_logger().error("hold：沒有收到 /joint_states 的三軸角度，不送維持指令")
            return
        if not settled:
            self._node.get_logger().warning(f"hold：{h['timeout_s']} s 內三軸沒停住，照樣送當前位置")
        if not self._send_goal(current, h["move_time_s"]):
            self._node.get_logger().warning("hold：維持當前位置的指令沒有回報成功")

    def _send_goal(self, positions_rad: list[float], move_time_s: float) -> bool:
        clamped = [self._limits.clamp_rad(name, value) for name, value in zip(self._joint_names, positions_rad)]
        if self._abort.is_set():
            self._node.get_logger().warning("急停中，不送手臂指令")
            return False
        if not self._client.wait_for_server(timeout_sec=2.0):
            self._node.get_logger().error(f"{ACTION_NAME} 不存在（手臂控制器或 UnityBridgeNode 沒啟動）")
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self._joint_names)
        point = JointTrajectoryPoint()
        point.positions = clamped
        seconds = int(move_time_s)
        point.time_from_start = DurationMsg(sec=seconds, nanosec=int((move_time_s - seconds) * 1e9))
        goal.trajectory.points = [point]
        handle = _wait(self._client.send_goal_async(goal), 5.0, self._abort)
        if handle is None or not handle.accepted:
            self._node.get_logger().error("手臂指令沒有被接受（或急停）")
            return False
        self._goal_handle = handle
        try:
            response = _wait(handle.get_result_async(), self._result_timeout_s, self._abort)
        finally:
            self._goal_handle = None
        if response is None:
            self._node.get_logger().error(f"手臂指令 {self._result_timeout_s} s 內沒有結果（或急停），取消")
            handle.cancel_goal_async()
            return False
        result = response.result
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            self._node.get_logger().warning(f"手臂指令失敗：error_code {result.error_code} {result.error_string}")
            return False
        return True


def _wait(future, timeout_s: float, abort: threading.Event):
    """等 future 完成；逾時或 abort 被設定時回 None。每 0.05 s 檢查一次 abort。"""
    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    deadline = time.monotonic() + timeout_s
    while not done.wait(0.05):
        if abort.is_set() or time.monotonic() > deadline:
            return None
    return future.result()


def _deg_or_none(value) -> float | None:
    return None if value is None else math.radians(float(value))


def _pose_key(joint_name: str) -> str:
    """關節名 → 姿態表鍵名：arm_1_joint → arm_1_deg、gripper_joint → gripper_deg（S06 格式）。"""
    base = joint_name[: -len("_joint")] if joint_name.endswith("_joint") else joint_name
    return f"{base}_deg"


def _parse_poses(poses: dict, joint_names: list[str]) -> tuple[dict[str, list[float]], dict[str, str]]:
    ok: dict[str, list[float]] = {}
    errors: dict[str, str] = {}
    for name, joints in poses.items():
        keys = [_pose_key(j) for j in joint_names]
        values = [None if joints is None else joints.get(k) for k in keys]
        if any(v is None for v in values):
            errors[name] = f"{name} 有未填的角度（{keys}）"
            continue
        ok[name] = [math.radians(float(v)) for v in values]
    return ok, errors
