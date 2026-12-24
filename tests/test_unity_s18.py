"""S18：橋接節點對齊實車行為的純 Python 部分（CmdVelGate、ScanNoiseModel、ImuHeadingOdometry 里程雜訊）。

不需要 ROS 或 Unity；節點本身（計時器、WebSocket）要在 Unity 實測，記入 docs/test_log.md。
"""
import math
import statistics
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros.unity_codec import (  # noqa: E402
    CmdVelGate, ImuHeadingOdometry, ScanNoiseModel, UnityScan)


class CmdVelGateTest(unittest.TestCase):
    def setUp(self):
        self.gate = CmdVelGate(0.546, 3.983, 0.5)

    def test_reads_single_source_safety_yaml(self):
        gate = CmdVelGate.from_safety_yaml(str(REPO / "configs" / "safety.yaml"), 0.5)
        self.assertEqual((gate.max_linear_mps, gate.max_angular_radps), (0.546, 3.983))

    def test_safety_yaml_without_limits_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "safety.yaml"
            path.write_text("stop_distance_m: null\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                CmdVelGate.from_safety_yaml(str(path), 0.5)

    def test_clamps_each_axis_both_directions(self):
        self.assertEqual(self.gate.accept(0.947, 5.0, 0.0), (0.546, 3.983))
        self.assertEqual(self.gate.accept(-1.0, -5.0, 0.0), (-0.546, -3.983))

    def test_within_limits_unchanged(self):
        # 負對照：上限內的指令不能被改
        self.assertEqual(self.gate.accept(0.3, -1.2, 0.0), (0.3, -1.2))

    def test_non_finite_becomes_zero(self):
        self.assertEqual(self.gate.accept(math.nan, math.inf, 0.0), (0.0, 0.0))

    def test_one_bad_axis_stops_both(self):
        self.assertEqual(self.gate.accept(0.3, math.nan, 0.0), (0.0, 0.0))
        self.assertEqual(self.gate.accept(math.inf, 1.0, 0.0), (0.0, 0.0))

    def test_no_timeout_before_any_command(self):
        self.assertFalse(self.gate.expired(100.0))

    def test_not_expired_at_exactly_timeout(self):
        self.gate.accept(0.3, 0.0, 10.0)
        self.assertFalse(self.gate.expired(10.49))
        self.assertFalse(self.gate.expired(10.5))

    def test_expired_after_timeout_only_once(self):
        self.gate.accept(0.3, 0.0, 10.0)
        self.assertTrue(self.gate.expired(10.51))
        self.assertFalse(self.gate.expired(11.0))
        self.assertFalse(self.gate.expired(20.0))

    def test_new_command_restarts_timer(self):
        self.gate.accept(0.3, 0.0, 10.0)
        self.gate.accept(0.3, 0.0, 10.4)   # 10 Hz 的行為指令持續進來就不停車
        self.assertFalse(self.gate.expired(10.8))
        self.assertTrue(self.gate.expired(10.91))
        self.gate.accept(0.2, 0.0, 12.0)   # 停車後再來新指令，重新計時
        self.assertTrue(self.gate.expired(12.6))

    def test_invalid_parameters_rejected(self):
        for args in ((0.0, 1.0, 0.5), (1.0, -1.0, 0.5), (1.0, 1.0, 0.0), (math.nan, 1.0, 0.5)):
            with self.assertRaises(ValueError):
                CmdVelGate(*args)


def _scan(ranges, angle_min=-math.radians(179.0), step=math.radians(2.0)):
    return UnityScan(angle_min_rad=angle_min, angle_increment_rad=step, range_min_m=0.12,
                     range_max_m=12.0, ranges_m=list(ranges), odom_pose=(1.0, 2.0, 0.3))


class ScanNoiseModelTest(unittest.TestCase):
    def test_full_range_without_noise_is_identity(self):
        scan = _scan([1.0 + 0.01 * i for i in range(180)])
        out = ScanNoiseModel().apply(scan)
        self.assertEqual(out, scan)

    def test_crop_keeps_only_rays_inside_range(self):
        scan = _scan([float(i) for i in range(180)])  # 射線 k 的角度 = -179° + 2k°
        out = ScanNoiseModel(math.radians(-90.0), math.radians(90.0)).apply(scan)
        angles = [math.degrees(out.angle_min_rad + k * out.angle_increment_rad) for k in range(len(out.ranges_m))]
        self.assertAlmostEqual(angles[0], -89.0)
        self.assertAlmostEqual(angles[-1], 89.0)
        self.assertEqual(len(out.ranges_m), 90)
        self.assertEqual(out.ranges_m[0], 45.0)  # -89° 是原本第 45 條射線
        self.assertEqual(out.angle_increment_rad, scan.angle_increment_rad)
        self.assertEqual(out.odom_pose, scan.odom_pose)

    def test_boundary_ray_kept(self):
        scan = _scan([1.0] * 180)
        out = ScanNoiseModel(math.radians(-89.0), math.radians(89.0)).apply(scan)
        self.assertEqual(len(out.ranges_m), 90)

    def test_empty_crop_rejected(self):
        with self.assertRaises(ValueError):
            ScanNoiseModel(math.radians(179.5), math.radians(179.9)).apply(_scan([1.0] * 180))

    def test_noise_std_matches_parameter(self):
        model = ScanNoiseModel(range_noise_std_m=0.02, seed=2)
        errors = []
        for _ in range(50):  # 50 次 × 180 條射線
            errors += [r - 3.0 for r in model.apply(_scan([3.0] * 180)).ranges_m]
        self.assertAlmostEqual(statistics.pstdev(errors), 0.02, delta=0.001)
        self.assertAlmostEqual(statistics.fmean(errors), 0.0, delta=0.001)

    def test_inf_stays_inf(self):
        out = ScanNoiseModel(range_noise_std_m=0.05, seed=3).apply(_scan([math.inf] * 180))
        self.assertTrue(all(math.isinf(r) for r in out.ranges_m))

    def test_noise_beyond_max_becomes_inf_and_below_min_clamped(self):
        out = ScanNoiseModel(range_noise_std_m=0.05, seed=4).apply(_scan([11.999] * 90 + [0.121] * 90))
        far, near = out.ranges_m[:90], out.ranges_m[90:]
        self.assertTrue(any(math.isinf(r) for r in far))
        self.assertTrue(all(math.isinf(r) or r <= 12.0 for r in far))
        self.assertTrue(all(r >= 0.12 for r in near))
        self.assertTrue(all(math.isfinite(r) for r in near))  # 近處障礙不會被雜訊變不見

    def test_seed_reproducible(self):
        a = ScanNoiseModel(range_noise_std_m=0.01, seed=7).apply(_scan([2.0] * 180))
        b = ScanNoiseModel(range_noise_std_m=0.01, seed=7).apply(_scan([2.0] * 180))
        self.assertEqual(a.ranges_m, b.ranges_m)


class ImuHeadingOdometryDistanceScaleTest(unittest.TestCase):
    OFFSET = (-0.114, 0.334)

    def _drive_straight(self, scale):
        odom = ImuHeadingOdometry(self.OFFSET, scale)
        pose = None
        for i in range(11):  # 根物件沿 x 走 1 m，航向 0
            pose = odom.step((0.1 * i - self.OFFSET[0], -self.OFFSET[1], 0.0), 0.0)
        return pose

    def test_scale_one_is_unchanged(self):
        x, y, yaw = self._drive_straight(1.0)
        self.assertAlmostEqual(x, 1.0 - self.OFFSET[0])
        self.assertAlmostEqual(y, -self.OFFSET[1])

    def test_scale_three_percent_over_one_metre(self):
        x, _, _ = self._drive_straight(1.03)
        self.assertAlmostEqual(x - (1.0 - self.OFFSET[0]), 0.03, places=9)

    def test_rotation_in_place_has_no_position_error_from_scale(self):
        # 根物件不動、只轉向時，比例誤差不影響位置（誤差只乘在位移上）
        odom = ImuHeadingOdometry((0.0, 0.0), 1.5)
        odom.step((1.0, 1.0, 0.0), 0.0)
        x, y, yaw = odom.step((1.0, 1.0, 0.5), 0.5)
        self.assertAlmostEqual((x, y, yaw), (1.0, 1.0, 0.5))

    def test_turn_noise_becomes_lateral_drift(self):
        # 直走 1 m，第一步累積 0.05 rad 雜訊轉角：之後的位移跟著偏，y 約漂 sin(0.05)×0.9 m
        odom = ImuHeadingOdometry((0.0, 0.0))
        odom.step((0.0, 0.0, 0.0), 0.0)
        x, y, yaw = odom.step((0.1, 0.0, 0.0), 0.0, 0.05)
        self.assertAlmostEqual((x, y), (0.1, 0.0))  # 這一步的位移還沒偏
        for i in range(2, 11):
            x, y, yaw = odom.step((0.1 * i, 0.0, 0.0), 0.0)
        self.assertAlmostEqual(yaw, 0.05)
        self.assertAlmostEqual(y, 0.9 * math.sin(0.05), places=9)
        self.assertAlmostEqual(x, 0.1 + 0.9 * math.cos(0.05), places=9)

    def test_without_noise_offset_follows_imu_heading_when_turning(self):
        # 負對照：沒有雜訊、比例 1 時與 S02 的算法相同（偏移用 IMU 航向轉，位置不偏）
        offset = self.OFFSET
        odom = ImuHeadingOdometry(offset)
        odom.step((0.0, 0.0, 0.0), 0.0)
        x, y, yaw = odom.step((0.0, 0.0, 0.0), 0.3)  # Unity 指令航向沒變、IMU 轉了 0.3 rad
        c, s = math.cos(0.3) - 1.0, math.sin(0.3)
        self.assertAlmostEqual(x, c * offset[0] - s * offset[1])
        self.assertAlmostEqual(y, s * offset[0] + c * offset[1])
        self.assertAlmostEqual(yaw, 0.3)

    def test_reset_clears_accumulated_root(self):
        odom = ImuHeadingOdometry((0.0, 0.0), 2.0)
        odom.step((0.0, 0.0, 0.0), 0.0)
        odom.step((1.0, 0.0, 0.0), 0.0)
        odom.reset()
        self.assertEqual(odom.step((5.0, 0.0, 0.0), 0.0), (5.0, 0.0, 0.0))

    def test_invalid_scale_rejected(self):
        for scale in (0.0, -1.0, math.nan):
            with self.assertRaises(ValueError):
                ImuHeadingOdometry((0.0, 0.0), scale)


if __name__ == "__main__":
    unittest.main()
