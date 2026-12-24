"""tools/real_arm_teach.py 不需要 ROS 的部分：Ctrl+C 停手臂邏輯（M06，原則 III）、任務順序與 grip-sample 存檔（M01）。

假物件只代替 rclpy 的 Future 與 goal handle；要驗證的「何時取消、何時送停住目標」是真的程式。
上游 arm_controller 收到取消後手臂是否停在原地，這裡驗不到，待 M06 實車確認。
"""
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
from real_arm_teach import (  # noqa: E402
    SEQUENCES, GoalTracker, append_grip_sample, checked_closed_deg, load_limits, stop_arm, transition_steps,
)


class FakeFuture:
    def __init__(self, result=None, done=False):
        self._result, self._done = result, done

    def done(self):
        return self._done

    def result(self):
        return self._result if self._done else None

    def complete(self, result):
        self._result, self._done = result, True


class FakeCancelResponse:
    def __init__(self, canceling):
        self.goals_canceling = ["goal"] if canceling else []


class FakeHandle:
    def __init__(self, accepted=True, cancel_accepted=True, cancel_replies=True):
        self.accepted = accepted
        self.cancel_calls = 0
        self._cancel_accepted = cancel_accepted
        self._cancel_replies = cancel_replies

    def cancel_goal_async(self):
        self.cancel_calls += 1
        future = FakeFuture()
        if self._cancel_replies:
            future.complete(FakeCancelResponse(self._cancel_accepted))
        return future


class Harness:
    """spin_until 可以在「轉的時候」讓回覆抵達，模擬 Ctrl+C 後控制器才接受目標。"""

    def __init__(self, hold_ok=True, arrive=None):
        self.hold_calls = 0
        self.hold_ok = hold_ok
        self.logs = []
        self.arrive = arrive or {}   # id(future) → 轉的時候抵達的結果

    def spin_until(self, future, timeout_s):
        if id(future) in self.arrive and not future.done():
            future.complete(self.arrive.pop(id(future)))

    def send_hold(self):
        self.hold_calls += 1
        return self.hold_ok

    def log(self, text):
        self.logs.append(text)

    def stop(self, tracker):
        return stop_arm(tracker, self.spin_until, self.send_hold, self.log)


class StopArmTest(unittest.TestCase):
    def test_nothing_in_flight_sends_nothing(self):
        h = Harness()
        self.assertTrue(h.stop(GoalTracker()))
        self.assertEqual(h.hold_calls, 0)

    def test_accepted_goal_is_cancelled_then_held(self):
        handle = FakeHandle()
        tracker = GoalTracker()
        tracker.sent(FakeFuture(handle, done=True))
        tracker.accepted(handle)
        h = Harness()
        self.assertTrue(h.stop(tracker))
        self.assertEqual(handle.cancel_calls, 1)
        self.assertEqual(h.hold_calls, 1)
        self.assertFalse(tracker.in_flight())

    def test_ctrl_c_before_acceptance_still_cancels(self):
        # 原本的版本只在 handle 被接受後才記，這段按 Ctrl+C 不會取消（負對照：見下一個測試）
        handle = FakeHandle()
        goal_future = FakeFuture()
        tracker = GoalTracker()
        tracker.sent(goal_future)
        h = Harness(arrive={id(goal_future): handle})
        self.assertTrue(h.stop(tracker))
        self.assertEqual(handle.cancel_calls, 1)
        self.assertEqual(h.hold_calls, 1)

    def test_negative_control_tracking_only_accepted_handle_misses_cancel(self):
        # 若只在 accepted 後才記（舊作法），等回覆時按 Ctrl+C 就沒有東西可以取消
        handle = FakeHandle()
        goal_future = FakeFuture()
        tracker = GoalTracker()   # 沒呼叫 sent()：模擬舊作法
        h = Harness(arrive={id(goal_future): handle})
        h.stop(tracker)
        self.assertEqual(handle.cancel_calls, 0)
        self.assertEqual(h.hold_calls, 0)

    def test_no_reply_still_sends_hold(self):
        tracker = GoalTracker()
        tracker.sent(FakeFuture())   # 控制器一直沒回覆
        h = Harness()
        self.assertTrue(h.stop(tracker))
        self.assertEqual(h.hold_calls, 1)
        self.assertTrue(any("無法取消" in line for line in h.logs))

    def test_rejected_goal_is_not_cancelled(self):
        handle = FakeHandle(accepted=False)
        tracker = GoalTracker()
        tracker.sent(FakeFuture(handle, done=True))
        h = Harness()
        h.stop(tracker)
        self.assertEqual(handle.cancel_calls, 0)

    def test_cancel_refused_but_hold_sent_counts_as_stopped(self):
        handle = FakeHandle(cancel_accepted=False)
        tracker = GoalTracker()
        tracker.sent(FakeFuture(handle, done=True))
        tracker.accepted(handle)
        h = Harness()
        self.assertTrue(h.stop(tracker))
        self.assertEqual(h.hold_calls, 1)

    def test_cancel_refused_and_hold_failed_tells_operator_to_cut_power(self):
        handle = FakeHandle(cancel_accepted=False)
        tracker = GoalTracker()
        tracker.sent(FakeFuture(handle, done=True))
        tracker.accepted(handle)
        h = Harness(hold_ok=False)
        self.assertFalse(h.stop(tracker))
        self.assertTrue(any("關電源" in line for line in h.logs))

    def test_cancel_without_reply_is_not_counted_as_accepted(self):
        handle = FakeHandle(cancel_replies=False)
        tracker = GoalTracker()
        tracker.sent(FakeFuture(handle, done=True))
        tracker.accepted(handle)
        h = Harness(hold_ok=False)
        self.assertFalse(h.stop(tracker))

    def test_second_stop_is_noop(self):
        handle = FakeHandle()
        tracker = GoalTracker()
        tracker.sent(FakeFuture(handle, done=True))
        tracker.accepted(handle)
        h = Harness()
        h.stop(tracker)
        h.stop(tracker)
        self.assertEqual(handle.cancel_calls, 1)
        self.assertEqual(h.hold_calls, 1)


POSE = {"arm_1_deg": 148.6, "arm_2_deg": 81.6, "gripper_deg": 211.4}


def _filled(closed=168.0):
    names = ("HOME", "PRE_GRASP", "GRASP", "CARRY", "RELEASE", "ABOVE_HANDLE", "PRESS_HANDLE")
    return {"gripper_closed_deg": closed, "poses": {n: dict(POSE) for n in names}}


class TransitionStepsTest(unittest.TestCase):
    def test_grasp_sequence_matches_arm_skills_order(self):
        labels = [label for label, _ in transition_steps(_filled(), "grasp")]
        self.assertEqual(labels, ["HOME", "PRE_GRASP", "GRASP", "GRASP（夾合）", "CARRY（夾合）", "RELEASE", "HOME"])

    def test_closed_steps_use_gripper_closed_deg(self):
        steps = dict(transition_steps(_filled(170.0), "grasp"))
        self.assertEqual(steps["GRASP（夾合）"], [148.6, 81.6, 170.0])
        self.assertEqual(steps["CARRY（夾合）"], [148.6, 81.6, 170.0])
        self.assertEqual(steps["GRASP"], [148.6, 81.6, 211.4])

    def test_door_sequence(self):
        labels = [label for label, _ in transition_steps(_filled(), "door")]
        self.assertEqual(labels, ["HOME", "ABOVE_HANDLE", "PRESS_HANDLE", "HOME"])

    def test_null_pose_fails(self):
        data = _filled()
        data["poses"]["CARRY"]["arm_1_deg"] = None
        with self.assertRaises(ValueError):
            transition_steps(data, "grasp")

    def test_null_closed_fails(self):
        with self.assertRaises(ValueError):
            transition_steps(_filled(closed=None), "grasp")

    def test_current_real_file_is_rejected_until_measured(self):
        # configs/arm_poses_real.yaml 某個順序用到的姿態還有 null：transitions 一定要拒絕，不能送出半套姿態；
        # 都量好了（2026-12-18 起 grasp 的五個姿態）就要能產生步驟
        data = yaml.safe_load((REPO / "configs" / "arm_poses_real.yaml").read_text(encoding="utf-8"))
        for sequence in ("grasp", "door"):
            names = {name for name, _ in SEQUENCES[sequence]}
            with self.subTest(sequence=sequence):
                if any(v is None for name in names for v in data["poses"][name].values()):
                    with self.assertRaises(ValueError):
                        transition_steps(data, sequence)
                else:
                    self.assertEqual(len(transition_steps(data, sequence)), len(SEQUENCES[sequence]))


class GripSampleFileTest(unittest.TestCase):
    def test_appends_and_round_trips(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "grip.yaml"
            append_grip_sample(path, "empty", 168.0, 168.437)
            append_grip_sample(path, "can", 168.0, 190.2)
            data = append_grip_sample(path, "empty", 168.0, 169.0)
            self.assertEqual(data, {"closed_deg": 168.0, "empty": [168.44, 169.0], "can": [190.2]})
            self.assertEqual(yaml.safe_load(path.read_text(encoding="utf-8")), data)

    def test_rejects_different_closed_deg(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "grip.yaml"
            append_grip_sample(path, "empty", 168.0, 168.4)
            with self.assertRaises(ValueError):
                append_grip_sample(path, "can", 170.0, 190.0)


class CheckedClosedDegTest(unittest.TestCase):
    """grip-sample 的夾合角度要和實際送出的一致（configs/safety.yaml 夾爪 168–240°）。"""

    def setUp(self):
        self.limits = load_limits()

    def test_inside_limits_is_kept(self):
        self.assertAlmostEqual(checked_closed_deg(self.limits, 170.0), 170.0)

    def test_below_limit_is_rejected(self):
        # 負對照：160° 會被夾限改成 168°，margin 的基準就錯了，要拒絕而不是悄悄存 160°
        with self.assertRaises(ValueError):
            checked_closed_deg(self.limits, 160.0)


if __name__ == "__main__":
    unittest.main()
