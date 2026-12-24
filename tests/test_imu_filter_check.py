"""IMU 零偏濾波檢查的合成資料與判定（S22 項目 5）。不需要 ROS。"""
import statistics
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from imu_filter_check import BIAS, PHASES, judge, synth  # noqa: E402


class SynthTest(unittest.TestCase):
    def test_gyro_is_true_rate_plus_bias_and_gravity_is_on_z(self):
        samples = synth(seed=1)
        for name, seconds, rate in PHASES:
            part = [s for s in samples if s[0] == name]
            self.assertEqual(len(part), int(seconds * 10), name)
            self.assertAlmostEqual(statistics.mean(s[1] for s in part), rate + BIAS, delta=0.002, msg=name)
            self.assertAlmostEqual(statistics.mean(s[2] for s in part), 9.81, delta=0.02, msg=name)

    def test_includes_a_slow_turn_below_the_filter_threshold(self):
        self.assertTrue(any(0.0 < rate < 0.2 for _, _, rate in PHASES))


class JudgeTest(unittest.TestCase):
    def outputs(self, error_by_phase):
        return [(name, rate + error_by_phase.get(name, 0.0)) for name, seconds, rate in PHASES
                for _ in range(int(seconds * 10))]

    def test_removed_bias_and_untouched_turns_pass(self):
        self.assertTrue(all(ok for _, _, ok in judge(self.outputs({}))))

    def test_unremoved_bias_fails_the_still_phase(self):
        verdict = {name: ok for name, _, ok in judge(self.outputs({"靜止": BIAS}))}
        self.assertFalse(verdict["靜止"])

    def test_turn_absorbed_as_bias_fails_that_phase_only(self):
        verdict = {name: ok for name, _, ok in judge(self.outputs({"慢轉": -0.05}))}
        self.assertEqual(verdict, {"靜止": True, "快轉": True, "靜止二": True, "慢轉": False})


if __name__ == "__main__":
    unittest.main()
