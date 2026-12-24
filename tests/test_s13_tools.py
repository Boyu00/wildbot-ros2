"""S13 驗收與校正工具的純函式（tools/s13_trial_check.py、tools/s13_grasp_calib.py），以及 mission.yaml 的模擬對位參數。"""
import math
import sys
import unittest
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO))

from s12_localize_check import TruthBlock, TruthTarget, parse_truth  # noqa: E402
from s13_grasp_calib import suggest_blind_forward, suggest_empty_margin  # noqa: E402
from s13_trial_check import (  # noqa: E402
    MIN_MOVE_M, base_pose_from_camera, delivered_panda, judge, load_home, start_offset, states_ok, summary,
    unity_to_map,
)

HOME = (1.50, 1.65, math.pi)
OK_STATES = ["INIT", "LOCALIZE", "SELECT_TASK", "NAVIGATE", "APPROACH_TARGET", "GRASP", "SELECT_TASK",
             "NAVIGATE", "RELEASE", "SELECT_TASK", "DONE"]


def _panda(name, map_x, map_y):
    # map (x, y) → Unity 世界 (x = −map_y, z = map_x)
    return TruthTarget(name, (0.0, 0.0, 1.0), (0.08, 0.11, 0.06), (-map_y, 0.05, map_x))


def _block(seq, pandas, camera=None):
    return TruthBlock(seq, 1000 + seq, list(pandas), camera)


class ParseWorldTest(unittest.TestCase):
    def test_new_probe_lines_have_world_and_camera(self):
        text = ("S12_TRUTH begin seq=3 unix=99\n"
                "S12_TRUTH camera world_x=-1.6500 world_y=0.3000 world_z=1.3765 fwd_x=0.0000 fwd_z=-1.0000\n"
                "S12_TRUTH name=Panda_LocalTest x=0.1 y=0.2 z=0.9 size_x=0.08 size_y=0.11 size_z=0.06 "
                "world_x=-0.80 world_y=0.05 world_z=1.45\n"
                "S12_TRUTH end\n")
        (block,) = parse_truth(text)
        self.assertEqual(block.camera, (-1.65, 0.3, 1.3765, 0.0, -1.0))
        self.assertEqual(block.targets[0].world, (-0.8, 0.05, 1.45))
        self.assertEqual(block.targets[0].optical, (0.1, 0.2, 0.9))

    def test_old_probe_lines_parse_without_world(self):
        text = ("S12_TRUTH begin seq=1 unix=5\n"
                "S12_TRUTH name=Panda_LocalTest x=0.1 y=0.2 z=0.9 size_x=0.08 size_y=0.11 size_z=0.06\n"
                "S12_TRUTH end\n")
        (block,) = parse_truth(text)
        self.assertIsNone(block.camera)
        self.assertIsNone(block.targets[0].world)


class FrameTest(unittest.TestCase):
    def test_unity_to_map(self):
        self.assertEqual(unity_to_map(-1.65, 1.50), (1.50, 1.65))

    def test_camera_facing_unity_minus_z_is_map_yaw_pi(self):
        # 相機在 base_link 前 0.1025 m：車在 home、朝 map −x（yaw 180°）
        x, y, yaw = base_pose_from_camera((-1.65, 0.3, 1.50 - 0.1025, 0.0, -1.0))
        self.assertAlmostEqual(x, 1.50, places=6)
        self.assertAlmostEqual(y, 1.65, places=6)
        self.assertAlmostEqual(abs(yaw), math.pi, places=6)

    def test_start_offset(self):
        block = _block(1, [], camera=(-1.65, 0.3, 1.50 - 0.1025 + 0.1, 0.0, -1.0))
        dist, dyaw = start_offset(block, HOME)
        self.assertAlmostEqual(dist, 0.1, places=6)
        self.assertAlmostEqual(dyaw, 0.0, places=6)
        self.assertIsNone(start_offset(_block(1, []), HOME))


class StatesTest(unittest.TestCase):
    def test_full_sequence_ok(self):
        self.assertEqual(states_ok(OK_STATES), (True, ""))

    def test_failures(self):
        self.assertFalse(states_ok(OK_STATES[:-1])[0])                          # 沒到 DONE
        self.assertFalse(states_ok(["INIT", "LOCALIZE", "SELECT_TASK", "DONE"])[0])  # 沒夾
        self.assertFalse(states_ok(["INIT", "GRASP", "RECOVERY", "DONE"])[0])    # 沒放
        self.assertFalse(states_ok(OK_STATES[:5] + ["ESTOP"] + OK_STATES[5:])[0])
        self.assertFalse(states_ok([])[0])


class JudgeTest(unittest.TestCase):
    start = _block(1, [_panda("Panda_LocalTest", -1.66, 1.65), _panda("Panda_LocalTest_1_orange", 1.45, -0.80)])

    def test_delivered_to_home_passes(self):
        end = _block(2, [_panda("Panda_LocalTest", 1.30, 1.60), _panda("Panda_LocalTest_1_orange", 1.45, -0.80)])
        trial = judge(OK_STATES, 120.0, self.start, end, HOME, 0.5)
        self.assertTrue(trial.passed, trial.reason)
        self.assertEqual(trial.panda, "Panda_LocalTest")
        self.assertAlmostEqual(trial.to_home_m, math.hypot(0.2, 0.05), places=6)

    def test_negative_control_dropped_outside_home_fails(self):
        end = _block(2, [_panda("Panda_LocalTest", 0.90, 1.65), _panda("Panda_LocalTest_1_orange", 1.45, -0.80)])
        trial = judge(OK_STATES, 120.0, self.start, end, HOME, 0.5)
        self.assertFalse(trial.passed)
        self.assertIn("離起點", trial.reason)

    def test_nothing_moved_fails(self):
        end = _block(2, [_panda("Panda_LocalTest", -1.66 + MIN_MOVE_M / 2, 1.65),
                         _panda("Panda_LocalTest_1_orange", 1.45, -0.80)])
        self.assertFalse(judge(OK_STATES, 60.0, self.start, end, HOME, 0.5).passed)

    def test_bad_states_fail_even_if_panda_at_home(self):
        end = _block(2, [_panda("Panda_LocalTest", 1.30, 1.60)])
        self.assertFalse(judge(OK_STATES[:-1], 60.0, self.start, end, HOME, 0.5).passed)

    def test_old_probe_without_world_fails(self):
        old = _block(2, [TruthTarget("Panda_LocalTest", (0, 0, 1), (0.08, 0.11, 0.06))])
        self.assertFalse(judge(OK_STATES, 60.0, old, old, HOME, 0.5).passed)

    def test_delivered_panda_picks_largest_move(self):
        end = _block(2, [_panda("Panda_LocalTest", 1.30, 1.60), _panda("Panda_LocalTest_1_orange", 1.45, -0.70)])
        self.assertEqual(delivered_panda(self.start, end, HOME[:2]).name, "Panda_LocalTest")


class SummaryTest(unittest.TestCase):
    def test_one_success_passes(self):
        self.assertEqual(summary([{"passed": False}, {"passed": True}]), (1, 2, True))
        self.assertEqual(summary([{"passed": True}]), (1, 1, True))

    def test_no_success_fails(self):
        # 負對照：沒有任何一次成功（含還沒試跑）就不算通過
        self.assertFalse(summary([{"passed": False}] * 3)[2])
        self.assertFalse(summary([])[2])


class ConfigTest(unittest.TestCase):
    def test_load_home_from_repo_configs(self):
        home, radius = load_home(REPO / "configs" / "waypoints_sim_task2_3.yaml",
                                 REPO / "ros2" / "wildbot_team_ros" / "config" / "mission.yaml")
        self.assertEqual(home[:2], (1.50, 1.65))
        self.assertAlmostEqual(home[2], math.pi)
        self.assertGreater(radius, 0)

    def test_approach_params_sim_builds_target_approach(self):
        from common.behaviors.target_approach import ApproachParams, TargetApproach
        p = yaml.safe_load((REPO / "ros2" / "wildbot_team_ros" / "config" / "mission.yaml").read_text(encoding="utf-8"))
        raw = yaml.safe_load(p["mission_node"]["ros__parameters"]["approach_params_sim"])
        if raw is None:
            self.skipTest("mission.yaml 的 approach_params_sim 還沒填（S13 校正後由 C 同意再填）")
        params = ApproachParams(**raw)
        TargetApproach(params)
        self.assertEqual(params.target_labels, ["purple_panda_figure"])
        self.assertEqual(params.grasp_distance_m, 0.45)


class CalibTest(unittest.TestCase):
    def test_blind_forward(self):
        self.assertAlmostEqual(suggest_blind_forward(0.35), 0.125, places=6)
        self.assertEqual(suggest_blind_forward(0.60), 0.0)

    def test_empty_margin_is_midpoint(self):
        self.assertAlmostEqual(suggest_empty_margin(180.0), (0.37 + 12.0) / 2, places=6)

    def test_empty_margin_none_when_indistinguishable(self):
        self.assertIsNone(suggest_empty_margin(169.5))
        self.assertIsNone(suggest_empty_margin(168.37))


if __name__ == "__main__":
    unittest.main()
