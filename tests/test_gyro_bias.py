"""開機靜止量陀螺零偏（S22 項目 5）。不需要 ROS。"""
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros.gyro_bias import GyroBiasEstimator  # noqa: E402


def feed(estimator, start, count, wz, noise=0.004, seed=0):
    rng = random.Random(seed)
    for i in range(count):
        estimator.add(start + i * 0.1, (0.0, 0.0, wz + rng.gauss(0.0, noise)))
    return start + count * 0.1


class GyroBiasEstimatorTest(unittest.TestCase):
    def test_no_bias_until_enough_still_samples_then_it_is_their_mean(self):
        estimator = GyroBiasEstimator()
        feed(estimator, 0.0, 99, 0.02)
        self.assertIsNone(estimator.bias)
        feed(estimator, 9.9, 1, 0.02)
        self.assertAlmostEqual(estimator.bias[2], 0.02, delta=0.002)

    def test_later_turns_do_not_change_the_bias(self):
        estimator = GyroBiasEstimator()
        end = feed(estimator, 0.0, 100, 0.02)
        before = estimator.bias
        feed(estimator, end, 300, 0.1)
        self.assertEqual(estimator.bias, before)

    def test_a_drive_command_restarts_the_window_and_skips_the_coasting(self):
        estimator = GyroBiasEstimator()
        feed(estimator, 0.0, 90, 0.02)
        estimator.moving(9.0)
        feed(estimator, 9.0, 10, 0.05)      # 停車後 1 s 內的滑行不算
        feed(estimator, 10.0, 99, 0.02)
        self.assertIsNone(estimator.bias)
        feed(estimator, 19.9, 1, 0.02)
        self.assertAlmostEqual(estimator.bias[2], 0.02, delta=0.002)

    def test_shaking_or_turning_by_hand_is_not_taken_as_bias(self):
        shaking = GyroBiasEstimator()
        feed(shaking, 0.0, 300, 0.02, noise=0.1)
        self.assertIsNone(shaking.bias)
        turning = GyroBiasEstimator()
        feed(turning, 0.0, 300, 0.3)        # 穩定但太大，不可能是零偏
        self.assertIsNone(turning.bias)


if __name__ == "__main__":
    unittest.main()
