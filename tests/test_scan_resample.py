"""ros2/wildbot_team_ros/wildbot_team_ros/_scan_resample.py 的測試（N01）。不需要 ROS。"""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros._scan_resample import resample_ranges  # noqa: E402

STEP = 2.0 * math.pi / 450


def resample(ranges, angle_min=0.0, inc=STEP, beams=450):
    return resample_ranges(ranges, angle_min, inc, 0.05, 20.0, beams)


class ResampleRangesTest(unittest.TestCase):
    def test_count_is_fixed_for_every_measured_input_count(self):
        for n in range(444, 454):
            self.assertEqual(len(resample([1.0] * n, 0.01, 6.26 / (n - 1))), 450)

    def test_a_point_keeps_its_direction_within_half_a_bin(self):
        for n in (448, 451):
            inc, angle_min = 6.264 / (n - 1), 0.0099
            for i in (0, n // 4, n - 2):
                ranges = [math.inf] * n
                ranges[i] = 3.0
                k = resample(ranges, angle_min, inc).index(3.0)
                error = math.remainder(k * STEP - (angle_min + i * inc), 2.0 * math.pi)
                self.assertLessEqual(abs(error), STEP / 2 + 1e-9)

    def test_negative_angle_min_wraps_to_the_same_direction(self):
        self.assertEqual(resample([2.0], angle_min=-math.pi / 2).index(2.0), round(1.5 * math.pi / STEP) % 450)

    def test_invalid_ranges_do_not_hide_a_valid_one_in_the_same_bin(self):
        out = resample([0.0, math.nan, 2.5, math.inf, 30.0], inc=STEP / 10)
        self.assertEqual(out[0], 2.5)

    def test_nearest_wins_and_empty_bins_are_inf(self):
        out = resample([3.0, 1.0], inc=STEP / 10)
        self.assertEqual(out[0], 1.0)
        self.assertEqual(out[1], math.inf)


if __name__ == "__main__":
    unittest.main()
