"""tools/unity_disturb_proxy.py（S21）：Unity 與橋接節點之間的擾動代理。只測換算，不開網路。"""
import math
import random
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "tools"), str(REPO)]
from unity_disturb_proxy import (DelayLine, Levels, OdomError, load_levels,  # noqa: E402
                                 noisy_scan, wheel_data)

FULL_V, FULL_W = 0.5, 2.0


def wheel(left, right, **values):
    return wheel_data([left, right, left, right], Levels(**values), FULL_V, FULL_W)


class WheelTest(unittest.TestCase):
    def test_no_disturbance_is_identity(self):
        for data, expected in zip(wheel(200.0, 100.0), [200.0, 100.0, 200.0, 100.0]):
            self.assertAlmostEqual(data, expected)

    def test_slip_scales_forward_and_turn_separately(self):
        forward_only = wheel(250.0, 250.0, v_scale_frac=-0.2)
        self.assertAlmostEqual(forward_only[0], 200.0)
        turn_only = wheel(-100.0, 100.0, w_scale_frac=-0.5)
        self.assertEqual([round(v) for v in turn_only[:2]], [-50, 50])

    def test_deadband_only_blocks_slow_in_place_turns(self):
        # raw ±20 → w = 0.08 rad/s
        self.assertEqual(wheel(-20.0, 20.0, w_deadband_radps=0.2)[:2], [0.0, 0.0])
        self.assertNotEqual(wheel(-60.0, 60.0, w_deadband_radps=0.2)[:2], [0.0, 0.0])
        self.assertNotEqual(wheel(100.0, 110.0, w_deadband_radps=0.2)[:2], [100.0, 100.0])

    def test_drift_turns_only_while_driving(self):
        self.assertEqual(wheel(0.0, 0.0, yaw_drift_radps=0.1)[:2], [0.0, 0.0])
        left, right = wheel(200.0, 200.0, yaw_drift_radps=0.1)[:2]
        self.assertLess(left, right)                 # 正的偏航＝往左

    def test_never_exceeds_unity_full_scale(self):
        self.assertLessEqual(max(map(abs, wheel(500.0, 400.0, yaw_drift_radps=1.0))), 500.0)


class DelayLineTest(unittest.TestCase):
    def test_every_reply_arrives_once_and_late_by_n(self):
        line = DelayLine(2)
        self.assertEqual([line.push(i) for i in range(5)], [None, None, 0, 1, 2])

    def test_zero_delay_passes_through(self):
        self.assertEqual(DelayLine(0).push("a"), "a")


class SensorTest(unittest.TestCase):
    MSG = {"ranges": [1.0, 2.0, 12.0], "hits": [True, True, False], "odomAvailable": True,
           "odomX": 0.0, "odomZ": 0.0, "imuAvailable": True, "imuGyroY": 0.0, "scannerX": 3.0}

    def test_noise_touches_only_hit_ranges_and_leaves_truth_alone(self):
        out = noisy_scan(self.MSG, Levels(scan_noise_m=0.02), random.Random(0))
        self.assertNotEqual(out["ranges"][0], 1.0)
        self.assertEqual((out["ranges"][2], out["scannerX"]), (12.0, 3.0))
        self.assertEqual(self.MSG["ranges"], [1.0, 2.0, 12.0])

    def test_odom_scale_error_accumulates_over_a_closed_loop(self):
        odom = OdomError(Levels(odom_scale_frac=0.1))
        path = [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]
        for x, z in path:
            out = odom.apply(dict(self.MSG, odomX=float(x), odomZ=float(z)))
        self.assertAlmostEqual(math.hypot(out["odomX"], out["odomZ"]), 0.0)   # 均勻比例：繞回原點
        odom = OdomError(Levels(odom_scale_frac=0.1))
        for x in (0.0, 1.0):
            out = odom.apply(dict(self.MSG, odomX=x))
        self.assertAlmostEqual(out["odomX"], 1.1)

    def test_gyro_bias_is_added(self):
        out = OdomError(Levels(gyro_bias_radps=0.01)).apply(self.MSG)
        self.assertAlmostEqual(out["imuGyroY"], 0.01)

    def test_gyro_scale_error_applies_to_reading_and_travel_direction(self):
        # E07：實車 EKF 原地轉一圈仍有比例殘差；航向多算的量也要讓之後的位移方向歪掉
        odom = OdomError(Levels(gyro_scale_frac=0.1))
        msg = dict(self.MSG, imuWindowSeconds=1.0, imuGyroY=1.0)
        odom.apply(msg)                                        # 第一筆只當起點
        out = odom.apply(dict(msg, odomZ=1.0))
        self.assertAlmostEqual(out["imuGyroY"], 1.1)
        self.assertAlmostEqual(out["odomX"], math.sin(0.1))

    def test_gyro_bias_also_turns_the_travel_direction(self):
        # 輪式里程是用自己的航向積分：航向歪 0.1 rad，之後的位移方向也要歪 0.1 rad
        odom = OdomError(Levels(gyro_bias_radps=0.1))
        msg = dict(self.MSG, imuWindowSeconds=1.0)
        odom.apply(msg)                                        # 第一筆只當起點
        out = odom.apply(dict(msg, odomZ=1.0))                 # Unity 往 +Z（車頭）走 1 m
        self.assertAlmostEqual(out["odomX"], math.sin(0.1))    # +gyroY：+Z 轉向 +X
        self.assertAlmostEqual(out["odomZ"], math.cos(0.1))


class LevelsTest(unittest.TestCase):
    def test_levels_come_from_the_shared_config(self):
        harsh = load_levels(REPO, "harsh")
        self.assertEqual((harsh.cmd_delay_s, harsh.pose_delay_s), (0.3, 0.3))
        self.assertLess(harsh.v_scale_frac, 0.0)     # 打滑＝實際比指令慢
        self.assertEqual(load_levels(REPO, "none"), Levels())
        with self.assertRaises(KeyError):
            load_levels(REPO, "harhs")

    def test_real_preset_keeps_the_measured_sign_of_slip(self):
        # 實車：轉向比指令快（比例 1.04）、直行略慢（0.98）
        real = load_levels(REPO, "real")
        self.assertGreater(real.w_scale_frac, 0.0)
        self.assertLess(real.v_scale_frac, 0.0)
        self.assertEqual(real.w_deadband_radps, 0.0)    # 實車 0.05 rad/s 就會轉

    def test_selected_items_can_be_switched_off_to_find_the_cause(self):
        levels = load_levels(REPO, "mild", off=("gyro_bias_radps", "odom_scale_frac"))
        self.assertEqual((levels.gyro_bias_radps, levels.odom_scale_frac), (0.0, 0.0))
        self.assertEqual(levels.cmd_delay_s, load_levels(REPO, "mild").cmd_delay_s)
        with self.assertRaises(KeyError):
            load_levels(REPO, "mild", off=("gyro_bais",))


if __name__ == "__main__":
    unittest.main()
