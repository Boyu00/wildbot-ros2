"""ArmSkills.grasp() 到 CARRY 後重送維持目標（M02，PR #77 的建議）的測試。

ArmSkills 要 ROS 2；這裡把 rclpy、control_msgs 等換成空殼，_send_goal 換成記錄送出角度的假函式，
只測 grasp() 的順序：CARRY → hold → 等 regrip_delay_s → 重讀當前角度再送一次。
執行（repo 根目錄）：python -m unittest discover -s tests -v
"""
import math
import sys
import threading
import time
import types
import unittest
from pathlib import Path
from unittest import mock

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "ros2" / "wildbot_team_ros"))


def _stub(name: str, **attrs) -> None:
    if name in sys.modules:
        return
    mod = types.ModuleType(name)
    for k, v in attrs.items():
        setattr(mod, k, v)
    sys.modules[name] = mod


class _Dummy:
    def __init__(self, *args, **kwargs):
        pass


try:
    import rclpy  # noqa: F401
except ImportError:
    for pkg in ("builtin_interfaces", "control_msgs", "rclpy", "trajectory_msgs"):
        _stub(pkg)
    _stub("builtin_interfaces.msg", Duration=_Dummy)
    _stub("control_msgs.action", FollowJointTrajectory=_Dummy)
    _stub("rclpy.action", ActionClient=_Dummy)
    _stub("rclpy.node", Node=_Dummy)
    _stub("trajectory_msgs.msg", JointTrajectoryPoint=_Dummy)

from common.safety import ArmLimits  # noqa: E402
from wildbot_team_ros.arm_skills import ArmSkills  # noqa: E402

JOINTS = ["arm_1_joint", "arm_2_joint", "gripper_joint"]
POSES = {
    "poses": {
        "PRE_GRASP": {"arm_1_deg": 30.0, "arm_2_deg": 60.0, "gripper_deg": 200.0},
        "GRASP": {"arm_1_deg": 20.0, "arm_2_deg": 70.0, "gripper_deg": 200.0},
        "CARRY": {"arm_1_deg": 40.0, "arm_2_deg": 50.0, "gripper_deg": 200.0},
        "RELEASE": {"arm_1_deg": 25.0, "arm_2_deg": 65.0, "gripper_deg": 228.0},
        "HOME": {"arm_1_deg": 35.0, "arm_2_deg": 60.0, "gripper_deg": 228.0},
    },
    "gripper_closed_deg": 168.0,
    "gripper_empty_margin_deg": 2.0,
}
# 夾著罐子：夾爪停在 173.76°（台架 A3 的實際角度），離 gripper_closed_deg 遠，不是空夾
HELD_RAD = math.radians(173.76)


class _Logger:
    def __init__(self):
        self.lines = []

    def error(self, msg):
        self.lines.append(("error", msg))

    def warning(self, msg):
        self.lines.append(("warning", msg))


class _Node:
    def __init__(self):
        self.logger = _Logger()

    def get_logger(self):
        return self.logger


class _Limits(ArmLimits):
    def __init__(self):
        pass

    def clamp_rad(self, name, value):
        return value


def _make(regrip_delay_s, hold=True):
    hold_cfg = None
    if hold:
        hold_cfg = {
            "settle_tol_rad": math.radians(0.25), "settle_count": 3, "poll_s": 0.0,
            "timeout_s": 0.5, "move_time_s": 0.5,
        }
        if regrip_delay_s is not None:
            hold_cfg["regrip_delay_s"] = regrip_delay_s
    # 有真的 rclpy 時（team 容器），ActionClient 不收假的 node；送指令的部分下面會換成 fake_send_goal，用不到它
    with mock.patch("wildbot_team_ros.arm_skills.ActionClient", _Dummy):
        arm = ArmSkills(_Node(), _Limits(), POSES, JOINTS, "gripper_joint",
                        move_time_s=0.0, result_timeout_s=1.0, settle_s=0.0, hold=hold_cfg)
    sent = []  # (time, positions)
    state = {"current": [math.radians(30.0), math.radians(60.0), math.radians(200.0)]}

    def fake_send_goal(positions_rad, move_time_s):
        sent.append((time.monotonic(), list(positions_rad)))
        # 送完之後手臂停在目標；夾爪被罐子擋住，停在 HELD_RAD
        current = list(positions_rad)
        if positions_rad[2] < HELD_RAD:
            current[2] = HELD_RAD
        state["current"] = current
        arm._on_gripper(current[2])
        return True

    arm._send_goal = fake_send_goal
    arm._on_gripper(HELD_RAD)

    # 假的 /joint_states：15 Hz 一直發當前角度（實車由 joint_state_broadcaster 發）
    stop = threading.Event()

    def publish():
        while not stop.is_set():
            arm._on_joint_states(JOINTS, list(state["current"]))
            stop.wait(1.0 / 15.0)

    th = threading.Thread(target=publish, daemon=True)
    th.start()
    return arm, sent, stop


def _is_hold(positions):
    return math.isclose(positions[2], HELD_RAD)


class GraspRegripTest(unittest.TestCase):
    def test_regrip_sends_current_again_after_delay(self):
        arm, sent, stop = _make(regrip_delay_s=0.2)
        self.addCleanup(stop.set)
        t0 = time.monotonic()
        self.assertTrue(arm.grasp())
        # PRE_GRASP、GRASP、夾合、CARRY 各一次 + hold 一次，最後再多一次重送
        self.assertEqual(len(sent), 9)
        carry_hold_t, carry_hold = sent[-2]
        regrip_t, regrip = sent[-1]
        self.assertTrue(_is_hold(carry_hold))
        self.assertTrue(_is_hold(regrip))
        self.assertEqual(regrip, carry_hold)  # 送的是讀到的角度本身，不往外加
        self.assertGreaterEqual(regrip_t - carry_hold_t, 0.2)
        self.assertLess(time.monotonic() - t0, 10.0)
        self.assertTrue(arm.holding())

    def test_no_regrip_when_delay_zero_or_missing(self):
        for delay in (0.0, None):
            with self.subTest(delay=delay):
                arm, sent, stop = _make(regrip_delay_s=delay)
                self.addCleanup(stop.set)
                self.assertTrue(arm.grasp())
                self.assertEqual(len(sent), 8)

    def test_no_regrip_without_hold(self):
        arm, sent, stop = _make(regrip_delay_s=3.0, hold=False)
        self.addCleanup(stop.set)
        t0 = time.monotonic()
        self.assertTrue(arm.grasp())
        self.assertEqual(len(sent), 4)
        self.assertLess(time.monotonic() - t0, 1.0)

    def test_estop_during_wait_skips_regrip_immediately(self):
        arm, sent, stop = _make(regrip_delay_s=3.0)
        self.addCleanup(stop.set)
        result = {}

        def run():
            result["ok"] = arm.grasp()
            result["t"] = time.monotonic()

        th = threading.Thread(target=run)
        th.start()
        # 等到 CARRY 的 hold 送出（第 8 筆），也就是進入 3 s 等待
        deadline = time.monotonic() + 10.0
        while len(sent) < 8 and time.monotonic() < deadline:
            time.sleep(0.01)
        self.assertEqual(len(sent), 8)
        t_abort = time.monotonic()
        arm._abort.set()  # 只設旗標：_cancel() 要 ROS，這裡沒有進行中的 goal
        th.join(timeout=2.0)
        self.assertFalse(th.is_alive())
        self.assertLess(result["t"] - t_abort, 0.5)  # 不用等滿 3 s
        self.assertEqual(len(sent), 8)               # 急停後不重送
        self.assertTrue(result["ok"])                # 罐子還夾著，grasp() 照樣回 True


class ReleaseOrderTest(unittest.TestCase):
    """release()：先降到 RELEASE 高度、夾爪不動，再張開，最後回 HOME（M02 2026-12-21）。"""

    def _sends(self, hold):
        arm, sent, stop = _make(regrip_delay_s=0.0, hold=hold)
        self.addCleanup(stop.set)
        self.assertTrue(arm.grasp())
        n = len(sent)
        self.assertTrue(arm.release())
        return arm, [p for _, p in sent[n:]]

    def test_lower_with_gripper_held_then_open_then_home(self):
        for hold in (True, False):
            with self.subTest(hold=hold):
                arm, sends = self._sends(hold)
                rel = POSES["poses"]["RELEASE"]
                home = POSES["poses"]["HOME"]
                first = sends[0]
                # 第一個指令：手臂到 RELEASE 高度，夾爪是讀到的夾罐角度（不張開）
                self.assertAlmostEqual(first[0], math.radians(rel["arm_1_deg"]))
                self.assertAlmostEqual(first[1], math.radians(rel["arm_2_deg"]))
                self.assertTrue(_is_hold(first))
                opens = [i for i, p in enumerate(sends) if math.isclose(p[2], math.radians(228.0))]
                self.assertTrue(opens)
                # 第一次張開在 RELEASE 高度（手臂不動），之後才回 HOME
                o = sends[opens[0]]
                self.assertAlmostEqual(o[0], math.radians(rel["arm_1_deg"]))
                self.assertAlmostEqual(o[1], math.radians(rel["arm_2_deg"]))
                self.assertGreater(opens[0], 0)
                last_cmd = [p for p in sends if not _is_hold(p)][-1]
                self.assertAlmostEqual(last_cmd[0], math.radians(home["arm_1_deg"]))
                self.assertAlmostEqual(last_cmd[2], math.radians(home["gripper_deg"]))
                self.assertFalse(arm.holding())

    def test_estop_before_release_does_not_open(self):
        arm, sent, stop = _make(regrip_delay_s=0.0)
        self.addCleanup(stop.set)
        self.assertTrue(arm.grasp())
        real_fake = arm._send_goal

        def refusing(positions_rad, move_time_s):
            # 與實際 _send_goal 相同：急停中不送、回 False
            if arm._abort.is_set():
                return False
            return real_fake(positions_rad, move_time_s)

        arm._send_goal = refusing
        n = len(sent)
        arm._abort.set()
        self.assertFalse(arm.release())
        self.assertEqual(len(sent), n)  # 放低失敗又是急停 → 不再送張開與 HOME


if __name__ == "__main__":
    unittest.main()
