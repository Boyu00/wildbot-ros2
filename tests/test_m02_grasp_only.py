"""tools/m02_grasp_only.py 的單元測試（M02）：不需要 ROS 與實車。

TargetApproach、SafetyGate、設定檔都是真的（mission.yaml／mission_field.yaml 的 approach_params_field、
configs/safety.yaml）；假的只有 io（底盤與相機，用簡單差速車運動學與針孔模型）與 arm（記錄被呼叫的方法）。
手臂是否真的停在原地、夾爪溫度、USB 斷線都驗不到，要實車（M02）。
"""
import math
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
from m02_grasp_only import (  # noqa: E402
    DetectionPairer, GraspRunner, load_approach, load_config, load_safety,
)
from common.types import Detection, Observation, Pose2D  # noqa: E402

W, FX = 1280, 889.0


class Clock:
    def __init__(self):
        self.t = 100.0
        self.on_advance = lambda dt: None

    def now(self):
        return self.t

    def sleep(self, dt):
        self.t += dt
        self.on_advance(dt)


class FakeIo:
    """差速車＋一個罐子（世界座標）；罐子進到 occlude_m 以內時相機看不到（被夾爪擋住）。"""

    def __init__(self, clock, can=None, temp=40.0, occlude_m=0.40):
        self.clock, self.can, self.temp, self.occlude_m = clock, can, temp, occlude_m
        self.x = self.y = self.yaw = 0.0
        self.cmd = (0.0, 0.0)
        self.sent = []
        self.fail_after = None   # 第 n 次 observe 丟例外（KeyboardInterrupt 測試用）
        self.observes = 0
        clock.on_advance = self._integrate

    def _integrate(self, dt):
        v, w = self.cmd
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt
        self.yaw += w * dt

    def _can_in_base(self):
        dx, dy = self.can[0] - self.x, self.can[1] - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return dx * c + dy * s, -dx * s + dy * c

    def observe(self):
        self.observes += 1
        if self.fail_after is not None and self.observes > self.fail_after:
            raise KeyboardInterrupt
        dets = []
        if self.can is not None:
            bx, by = self._can_in_base()
            if bx > self.occlude_m:
                u = W / 2 - FX * by / bx
                dets = [Detection("coke_can", 0.9, (u - 30, 300.0, u + 30, 420.0), math.hypot(bx, by))]
        return Observation(stamp_s=self.clock.now(), pose=Pose2D(self.x, self.y, self.yaw), front_min_m=9.0,
                           rear_min_m=9.0, detections=dets, image_width=W)

    def send_velocity(self, v, w):
        self.cmd = (v, w)
        self.sent.append((v, w))

    def target_point(self):
        return self._can_in_base() if self.can is not None else None

    def gripper_temp_c(self):
        return self.temp

    def gripper_deg(self):
        return 173.0

    def joints_deg(self):
        return [147.6, 82.3, 234.0]


class FakeArm:
    def __init__(self, grasp_ok=True, holding=True):
        self.calls, self.grasp_ok, self._holding, self.release_ok = [], grasp_ok, holding, True

    def move_to(self, name):
        self.calls.append(("move_to", name))
        return True

    def grasp(self):
        self.calls.append(("grasp",))
        return self.grasp_ok

    def holding(self):
        return self._holding

    def release(self):
        self.calls.append(("release",))
        return self.release_ok

    def emergency_hold(self):
        self.calls.append(("emergency_hold",))


def make_runner(io, arm, clock, **kw):
    cfg = load_config()
    gate, _limits = load_safety()
    kw.setdefault("log", lambda *_: None)
    return GraspRunner(io, arm, load_approach(cfg), gate, now=clock.now, sleep=clock.sleep, **kw)


class RunnerTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()

    def test_no_can_in_view_never_moves(self):
        io = FakeIo(self.clock, can=None)
        arm = FakeArm()
        result = make_runner(io, arm, self.clock, find_timeout_s=3.0).run()
        self.assertFalse(result.success)
        self.assertIn("看不到", result.reason)
        self.assertTrue(io.sent)
        self.assertTrue(all(cmd == (0.0, 0.0) for cmd in io.sent), "沒看到罐子時不可前進或轉向")
        self.assertNotIn(("grasp",), arm.calls)

    def test_can_seen_but_no_depth_never_moves_forward(self):
        io = FakeIo(self.clock, can=(1.5, 0.0))
        orig = io.observe

        def no_depth():
            obs = orig()
            for d in obs.detections:
                d.distance_m = None
            return obs
        io.observe = no_depth
        result = make_runner(io, FakeArm(), self.clock, find_timeout_s=2.0).run()
        self.assertFalse(result.success)
        self.assertTrue(all(v == 0.0 for v, _w in io.sent))

    def test_ctrl_c_sends_zero_velocity_and_holds_arm(self):
        io = FakeIo(self.clock, can=(1.5, 0.2))
        io.fail_after = 8   # 對位途中按 Ctrl+C
        arm = FakeArm()
        result = make_runner(io, arm, self.clock).run()
        self.assertTrue(result.interrupted)
        self.assertEqual(io.sent[-3:], [(0.0, 0.0)] * 3)
        self.assertIn(("emergency_hold",), arm.calls)
        self.assertNotIn(("grasp",), arm.calls)
        self.assertTrue(any(v > 0 for v, _w in io.sent), "測試前提：Ctrl+C 前車確實在動")

    def test_success_run_closed_loop(self):
        for can in [(1.5, 0.0), (1.2, 0.3), (2.0, -0.5)]:
            with self.subTest(can=can):
                clock = Clock()
                io = FakeIo(clock, can=can)
                arm = FakeArm()
                result = make_runner(io, arm, clock, speed_scale=1.0).run()
                self.assertTrue(result.success, result.reason)
                self.assertEqual(arm.calls[:2], [("move_to", "HOME"), ("grasp",)])
                self.assertIsNotNone(result.approach_to_carry_s)
                self.assertGreater(result.start_distance_m, 1.0)
                # 盲走後罐子應在兩爪處：base_link 前方約 0.358–0.369 m 再加罐半徑內的誤差
                bx, by = io._can_in_base()
                self.assertLess(abs(bx - 0.36), 0.08, f"罐子在 base_link 前 {bx:.3f} m")
                self.assertLess(abs(by), 0.05)
                self.assertEqual(io.cmd, (0.0, 0.0))

    def test_speed_scale_applies_to_approach_and_blind_scale_only_to_blind(self):
        def run(speed, blind):
            clock = Clock()
            io = FakeIo(clock, can=(1.5, 0.0))
            make_runner(io, FakeArm(), clock, speed_scale=speed, blind_scale=blind).run()
            return io.sent
        full = run(1.0, 1.0)
        mixed = run(1.0, 0.5)
        half_approach = run(0.5, 1.0)
        blind_v = 0.05   # TargetApproach._BLIND_SPEED_MPS
        self.assertAlmostEqual(max(v for v, _ in mixed), max(v for v, _ in full), places=6)        # 接近沒減
        self.assertAlmostEqual(max(v for v, _ in half_approach), 0.5 * max(v for v, _ in full), places=6)
        self.assertIn(blind_v, [round(v, 6) for v, _ in full])                                      # 全速盲走 0.05
        self.assertIn(0.5 * blind_v, [round(v, 6) for v, _ in mixed])                              # 盲走減半 0.025
        self.assertNotIn(blind_v, [round(v, 6) for v, _ in mixed])                                 # 盲走沒有漏網的全速

    def test_speed_never_exceeds_safety_limit(self):
        gate, _ = load_safety()
        io = FakeIo(self.clock, can=(2.0, 0.0))
        make_runner(io, FakeArm(), self.clock, speed_scale=1.0).run()
        self.assertLessEqual(max(abs(v) for v, _ in io.sent), gate.max_v_mps)
        self.assertLessEqual(max(abs(w) for _, w in io.sent), gate.max_w_radps)

    def test_empty_grasp_opens_gripper_and_fails(self):
        io = FakeIo(self.clock, can=(1.5, 0.0))
        arm = FakeArm(grasp_ok=False)
        result = make_runner(io, arm, self.clock, speed_scale=1.0).run()
        self.assertFalse(result.success)
        self.assertIn("沒夾到", result.reason)
        self.assertEqual(arm.calls[-1], ("move_to", "HOME"))   # 失敗後回 HOME 張開

    def test_can_dropped_after_carry_fails(self):
        io = FakeIo(self.clock, can=(1.5, 0.0))
        arm = FakeArm(holding=False)
        result = make_runner(io, arm, self.clock, speed_scale=1.0).run()
        self.assertFalse(result.success)
        self.assertIn("掉了", result.reason)

    def test_operator_says_not_lifted_is_failure(self):
        io = FakeIo(self.clock, can=(1.5, 0.0))
        result = make_runner(io, FakeArm(), self.clock, speed_scale=1.0, confirm=lambda: False).run()
        self.assertFalse(result.success)
        self.assertFalse(result.operator_confirmed_lift)

    def test_hot_gripper_refuses_to_start(self):
        for temp in (60.5, 70.0):
            with self.subTest(temp=temp):
                io = FakeIo(Clock(), can=(1.5, 0.0), temp=temp)
                arm = FakeArm()
                result = make_runner(io, arm, io.clock).run()
                self.assertFalse(result.success)
                self.assertEqual(arm.calls, [])
                self.assertEqual(io.sent, [])

    def test_nan_or_missing_temperature_refuses_and_names_restart(self):
        for temp in (float("nan"), None):
            with self.subTest(temp=temp):
                io = FakeIo(Clock(), can=(1.5, 0.0), temp=temp)
                result = make_runner(io, FakeArm(), io.clock).run()
                self.assertFalse(result.success)
                self.assertIn("compose-kros_car-1", result.reason)

    def test_stale_odometry_stops_the_car(self):
        io = FakeIo(self.clock, can=(1.5, 0.0))
        calls = {"n": 0}
        orig = io.observe

        def flaky():
            calls["n"] += 1
            if calls["n"] > 6:
                raise LookupError("里程計逾時")
            return orig()
        io.observe = flaky
        arm = FakeArm()
        result = make_runner(io, arm, self.clock).run()
        self.assertFalse(result.success)
        self.assertEqual(io.sent[-1], (0.0, 0.0))
        self.assertIn(("emergency_hold",), arm.calls)

    def test_bad_speed_scale_rejected(self):
        for bad in (0.0, 1.5, -1.0):
            with self.assertRaises(ValueError):
                make_runner(FakeIo(self.clock), FakeArm(), self.clock, speed_scale=bad)
            with self.assertRaises(ValueError):
                make_runner(FakeIo(self.clock), FakeArm(), self.clock, blind_scale=bad)


class ReleaseAndTraceTest(unittest.TestCase):
    def test_release_after_carry_when_asked(self):
        clock = Clock()
        io, arm = FakeIo(clock, can=(1.5, 0.0)), FakeArm()
        result = make_runner(io, arm, clock, release_after=True).run()
        self.assertTrue(result.success)
        self.assertTrue(result.released)
        self.assertEqual([c[0] for c in arm.calls if c[0] != "move_to"], ["grasp", "release"])   # 夾起之後才放下

    def test_no_release_by_default(self):
        clock = Clock()
        io, arm = FakeIo(clock, can=(1.5, 0.0)), FakeArm()
        result = make_runner(io, arm, clock).run()
        self.assertTrue(result.success)
        self.assertIsNone(result.released)
        self.assertNotIn(("release",), arm.calls)

    def test_release_failure_is_reported(self):
        clock = Clock()
        io, arm = FakeIo(clock, can=(1.5, 0.0)), FakeArm()
        arm.release_ok = False
        result = make_runner(io, arm, clock, release_after=True).run()
        self.assertFalse(result.released)
        self.assertTrue(any("release()" in n for n in result.notes))

    def test_overheat_during_carry_puts_can_down_early(self):
        clock = Clock()
        io, arm = FakeIo(clock, can=(1.5, 0.0)), FakeArm()
        io.gripper_temp_c = lambda: 61.0 if ("grasp",) in arm.calls else 30.0   # 夾取之後才過熱
        runner = make_runner(io, arm, clock, release_after=True, verify_s=60.0)
        result = runner.run()
        self.assertFalse(result.success)
        self.assertIn("提前放下", result.reason)
        self.assertTrue(result.released)
        self.assertGreater(result.max_gripper_temp_c, 60.0)
        carry_rows = [r for r in runner.trace if r["phase"] == "carry"]
        self.assertLessEqual(len(carry_rows), 2)   # 第一次讀到過熱就結束停留；正常溫度要停滿 verify_s（下一個測試）

    def test_normal_temperature_waits_full_carry_hold(self):
        clock = Clock()
        io, arm = FakeIo(clock, can=(1.5, 0.0)), FakeArm()
        runner = make_runner(io, arm, clock, release_after=True, verify_s=20.0)
        runner.run()
        carry = [r["t"] for r in runner.trace if r["phase"] == "carry"]
        self.assertGreaterEqual(carry[-1] - carry[0], 19.0)   # 停留滿 verify_s（負對照：過熱時會提前結束）

    def test_trace_records_commands_odometry_and_distance(self):
        clock = Clock()
        io = FakeIo(clock, can=(1.5, 0.0))
        runner = make_runner(io, FakeArm(), clock)
        runner.run()
        phases = {r["phase"] for r in runner.trace}
        self.assertTrue({"approach", "blind", "carry"} <= phases)
        approach = [r for r in runner.trace if r["phase"] == "approach"]
        self.assertTrue(all(r["can_dist_m"] is not None for r in approach))
        # 里程隨指令前進：第一列到最後一列的 odom_x 增加
        self.assertGreater(approach[-1]["odom_x"], approach[0]["odom_x"])


class ConfigTest(unittest.TestCase):
    def test_loads_field_approach_params(self):
        cfg = load_config()
        self.assertTrue(cfg["arm_hold_current"])           # mission_field.yaml 的覆蓋值有疊上
        approach = load_approach(cfg)
        self.assertEqual(approach._params.target_labels, ["coke_can"])


class PairerTest(unittest.TestCase):
    def setUp(self):
        self.now = [0.0]
        self.p = DetectionPairer(0.5, range_max_age_s=0.6, clock=lambda: self.now[0])

    def test_distance_from_older_3d_point_still_attaches_to_newest_box(self):
        # 2026-12-18 實車：3D 點到的時候已經收到更新的框；舊規則（同 stamp 才配）會得到 None
        self.p.on_points([("coke_can", 0.8, 0.1)])
        self.now[0] = 0.3
        self.p.on_boxes([("0", "coke_can", 0.9, (600.0, 300.0, 680.0, 420.0))])
        dets = self.p.detections()
        self.assertEqual(len(dets), 1)
        self.assertAlmostEqual(dets[0].distance_m, math.hypot(0.8, 0.1))
        self.assertEqual(dets[0].box_xyxy, (600.0, 300.0, 680.0, 420.0))   # 框用最新一張

    def test_nearest_same_label_point_only(self):
        self.p.on_boxes([("0", "coke_can", 0.9, (0, 0, 10, 10))])
        self.p.on_points([("coke_can", 1.5, 0.0), ("coke_can", 0.8, 0.1), ("red_bar", 0.3, 0.0)])
        self.assertAlmostEqual(self.p.detections()[0].distance_m, math.hypot(0.8, 0.1))
        self.assertEqual(self.p.target_point(), (0.8, 0.1))
        self.assertEqual(self.p.target_point("red_bar"), (0.3, 0.0))

    def test_old_3d_point_gives_no_distance_negative_control(self):
        self.p.on_points([("coke_can", 0.8, 0.0)])
        self.now[0] = 0.7   # 超過 range_max_age_s
        self.p.on_boxes([("0", "coke_can", 0.9, (0, 0, 10, 10))])
        self.assertIsNone(self.p.detections()[0].distance_m)
        self.assertIsNone(self.p.target_point())

    def test_empty_3d_message_clears_distance(self):
        self.p.on_points([("coke_can", 0.8, 0.0)])
        self.p.on_points([])   # 這一幀沒算出距離（深度無效）
        self.p.on_boxes([("0", "coke_can", 0.9, (0, 0, 10, 10))])
        self.assertIsNone(self.p.detections()[0].distance_m)

    def test_stale_boxes_disappear(self):
        self.p.on_boxes([("0", "coke_can", 0.9, (0, 0, 10, 10))])
        self.now[0] = 1.0
        self.assertEqual(self.p.detections(), [])


if __name__ == "__main__":
    unittest.main()
