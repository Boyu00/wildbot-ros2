"""tools/sim_disturb.py（S20）：過橋的擾動模擬。不需要 ROS 或 Unity。"""
import dataclasses
import math
import random
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "tools"), str(REPO)]
from sim_disturb import Disturbance, load_setup, run_batch, run_trial, synth_scan  # noqa: E402

SETUP = load_setup(REPO)
# 雷射看不到護欄：行為退回只照定位走，用來確認碰撞判定與擾動本身有作用
BLIND = dataclasses.replace(SETUP, scan_max_range_m=0.0)


def trial(setup=SETUP, **values):
    return run_trial(setup, Disturbance(**values), seed=0)


class SetupTest(unittest.TestCase):
    def test_reads_the_values_the_real_node_uses(self):
        self.assertEqual(SETUP.bridge_params.cross_speed_mps, 0.45)
        self.assertEqual(SETUP.gate.max_v_mps, 0.546)
        self.assertEqual(SETUP.car_half_width_m, 0.173)


class ControlTest(unittest.TestCase):
    def test_positive_control_no_disturbance_crosses(self):
        result = trial()
        self.assertEqual(result.outcome, "success")
        self.assertLess(result.max_abs_lateral_m, 1e-6)
        self.assertGreaterEqual(result.final_along_m, SETUP.entry_to_exit_m)

    def test_negative_control_entry_offset_beyond_margin_hits_rail(self):
        margin = SETUP.deck_inner_width_m / 2 - SETUP.car_half_width_m
        self.assertEqual(trial(BLIND, entry_lateral_m=margin + 0.03).outcome, "rail_contact")
        self.assertEqual(trial(BLIND, entry_lateral_m=margin - 0.03).outcome, "success")

    def test_rails_in_view_recover_from_the_same_offset(self):
        margin = SETUP.deck_inner_width_m / 2 - SETUP.car_half_width_m
        self.assertEqual(trial(entry_lateral_m=margin + 0.03).outcome, "success")

    def test_heading_bias_of_localization_drives_into_rail(self):
        self.assertEqual(trial(BLIND, loc_yaw_deg=10.0).outcome, "rail_contact")

    def test_deadband_stops_in_place_alignment(self):
        self.assertEqual(trial(entry_yaw_deg=5.0, w_deadband_radps=0.5).outcome, "behavior_failed")


class DisturbanceTakesEffectTest(unittest.TestCase):
    def test_command_delay_overshoots_the_exit(self):
        extra = trial(cmd_delay_s=0.3).final_along_m - trial().final_along_m
        self.assertAlmostEqual(extra, 0.3 * SETUP.bridge_params.cross_speed_mps, delta=0.05)

    def test_pose_delay_overshoots_the_exit(self):
        self.assertGreater(trial(pose_delay_s=0.3).final_along_m, trial().final_along_m + 0.08)

    def test_slow_wheels_take_longer(self):
        self.assertGreater(trial(v_scale_frac=-0.25).duration_s, trial().duration_s * 1.2)

    def test_yaw_drift_pushes_sideways(self):
        self.assertGreater(trial(BLIND, yaw_drift_radps=0.05).max_abs_lateral_m, 0.02)


class ScanModelTest(unittest.TestCase):
    """2026-12-12 Unity bag：護欄只有車還在橋前平地時看得到，內面淨寬約 0.645 m。"""

    def points(self, x):
        ranges, angles = synth_scan(SETUP, x, 0.0, 0.0, 0.0, random.Random(0))
        return [(r * math.cos(a), r * math.sin(a)) for r, a in zip(ranges, angles) if math.isfinite(r)]

    def test_both_rail_faces_seen_from_the_entry(self):
        sides = {round(y, 3) for _, y in self.points(0.0)}
        self.assertEqual(sides, {round(SETUP.deck_inner_width_m / 2, 3), round(-SETUP.deck_inner_width_m / 2, 3)})
        self.assertGreaterEqual(len(self.points(0.0)), 6)

    def test_nothing_once_the_car_is_on_the_ramp(self):
        self.assertEqual(self.points(SETUP.entry_to_bridge_m + 0.01), [])


class BatchTest(unittest.TestCase):
    def test_same_seed_same_summary(self):
        ranges = Disturbance(entry_lateral_m=0.2, pose_delay_s=0.2, pose_noise_m=0.02, drop_prob=0.1)
        first = run_batch(SETUP, ranges, trials=40, seed=3)
        self.assertEqual(first, run_batch(SETUP, ranges, trials=40, seed=3))
        self.assertEqual(sum(first["outcomes"].values()), 40)

    def test_batch_reports_partial_failure(self):
        summary = run_batch(BLIND, Disturbance(entry_lateral_m=0.3), trials=200, seed=1)
        self.assertGreater(summary["success_rate"], 0.3)
        self.assertLess(summary["success_rate"], 0.9)

    def test_unknown_factor_is_rejected(self):
        with self.assertRaises(ValueError):
            Disturbance.from_dict({"cmd_dealy_s": 0.1})


if __name__ == "__main__":
    unittest.main()
