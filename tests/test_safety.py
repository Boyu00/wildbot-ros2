"""common/safety.py 的測試：SafetyGate 速度夾限與前方停車、ArmLimits 關節夾限（D14）。

執行（repo 根目錄）：python -m unittest discover -s tests -v
"""
import math
import sys
import unittest
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.safety import ArmLimits, SafetyGate  # noqa: E402
from common.types import Command, Observation, Pose2D  # noqa: E402

REPO = Path(__file__).resolve().parents[1]


def obs(front=5.0, rear=5.0):
    return Observation(stamp_s=0.0, pose=Pose2D(0.0, 0.0, 0.0), front_min_m=front, rear_min_m=rear)


class SafetyGateTest(unittest.TestCase):
    def test_clamps_both_directions(self):
        gate = SafetyGate(0.5, 2.0)
        out = gate.filter(Command(v_mps=3.0, w_radps=-9.0), obs())
        self.assertEqual((out.v_mps, out.w_radps), (0.5, -2.0))
        out = gate.filter(Command(v_mps=-3.0, w_radps=9.0), obs())
        self.assertEqual((out.v_mps, out.w_radps), (-0.5, 2.0))

    def test_within_limits_unchanged_and_fields_kept(self):
        gate = SafetyGate(0.5, 2.0)
        cmd = Command(v_mps=0.2, w_radps=-0.3, arm_pose="HOME", contact_mode=True)
        self.assertEqual(gate.filter(cmd, obs()), cmd)

    def test_non_finite_becomes_zero(self):
        gate = SafetyGate(0.5, 2.0)
        out = gate.filter(Command(v_mps=math.nan, w_radps=math.inf), obs())
        self.assertEqual((out.v_mps, out.w_radps), (0.0, 0.0))

    def test_stop_distance_off_by_default(self):
        gate = SafetyGate(0.5, 2.0)
        self.assertIsNone(gate.stop_distance_m)
        self.assertEqual(gate.filter(Command(v_mps=0.3), obs(front=0.01)).v_mps, 0.3)

    def test_stop_distance_blocks_only_moving_direction(self):
        gate = SafetyGate(0.5, 2.0, stop_distance_m=0.3)
        self.assertEqual(gate.filter(Command(v_mps=0.3, w_radps=0.4), obs(front=0.2)).v_mps, 0.0)
        self.assertEqual(gate.filter(Command(v_mps=0.3, w_radps=0.4), obs(front=0.2)).w_radps, 0.4)
        # 負對照：前方近但在後退 → 放行；後方近但在前進 → 放行
        self.assertEqual(gate.filter(Command(v_mps=-0.2), obs(front=0.2)).v_mps, -0.2)
        self.assertEqual(gate.filter(Command(v_mps=0.2), obs(rear=0.1)).v_mps, 0.2)
        self.assertEqual(gate.filter(Command(v_mps=-0.2), obs(rear=0.1)).v_mps, 0.0)
        # 負對照：距離剛好大於門檻 → 放行
        self.assertEqual(gate.filter(Command(v_mps=0.3), obs(front=0.31)).v_mps, 0.3)

    def test_contact_mode_skips_distance_but_not_speed_limit(self):
        gate = SafetyGate(0.5, 2.0, stop_distance_m=0.3)
        out = gate.filter(Command(v_mps=0.9, contact_mode=True), obs(front=0.05))
        self.assertEqual(out.v_mps, 0.5)

    def test_rejects_bad_limits(self):
        for args in ((0.0, 1.0), (1.0, -1.0), (1.0, 1.0, 0.0)):
            with self.assertRaises(ValueError):
                SafetyGate(*args)


class ArmLimitsTest(unittest.TestCase):
    def setUp(self):
        self.limits = ArmLimits({"arm_1_joint": (math.radians(30), math.radians(210))})

    def test_clamps(self):
        self.assertAlmostEqual(self.limits.clamp_rad("arm_1_joint", 0.0), math.radians(30))
        self.assertAlmostEqual(self.limits.clamp_rad("arm_1_joint", 4.0), math.radians(210))
        self.assertAlmostEqual(self.limits.clamp_rad("arm_1_joint", 1.0), 1.0)

    def test_unknown_joint_and_nan_rejected(self):
        with self.assertRaises(KeyError):
            self.limits.clamp_rad("arm_3_joint", 1.0)
        with self.assertRaises(ValueError):
            self.limits.clamp_rad("arm_1_joint", math.nan)

    def test_bad_limits_rejected(self):
        with self.assertRaises(ValueError):
            ArmLimits({"a": (1.0, 0.5)})
        with self.assertRaises(ValueError):
            ArmLimits({})


class RepoSafetyConfigTest(unittest.TestCase):
    """configs/safety.yaml 要和 D14 一致，而且能建出 SafetyGate、ArmLimits。"""

    def test_config_matches_d14(self):
        data = yaml.safe_load((REPO / "configs" / "safety.yaml").read_text(encoding="utf-8"))
        gate = SafetyGate(data["max_v_mps"], data["max_w_radps"], data["stop_distance_m"])
        self.assertEqual((gate.max_v_mps, gate.max_w_radps, gate.stop_distance_m), (0.546, 3.983, None))
        limits_deg = data["arm_limits_deg"]
        self.assertEqual(limits_deg, {"arm_1_joint": [30.0, 210.0], "arm_2_joint": [0.0, 240.0],
                                      "gripper_joint": [168.0, 240.0]})
        ArmLimits({j: (math.radians(lo), math.radians(hi)) for j, (lo, hi) in limits_deg.items()})


if __name__ == "__main__":
    unittest.main()
