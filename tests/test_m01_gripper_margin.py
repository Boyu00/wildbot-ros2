"""tools/m01_gripper_margin.py 的測試（M01）。不需要 ROS。"""
import math
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "ros2" / "wildbot_team_ros"))
from m01_gripper_margin import compute_margin  # noqa: E402
from wildbot_team_ros._ros_io_math import gripper_is_empty  # noqa: E402

EMPTY = [168.4, 168.9, 169.2, 168.1, 169.6]
CAN = [189.8, 191.0, 190.4, 192.3, 190.1]


class GripperMarginTest(unittest.TestCase):
    def test_margin_is_midpoint_between_groups(self):
        out = compute_margin(168.0, EMPTY, CAN)
        self.assertAlmostEqual(out["empty_max_deg"], 1.6)
        self.assertAlmostEqual(out["can_min_deg"], 21.8)
        self.assertAlmostEqual(out["margin_deg"], (1.6 + 21.8) / 2)

    def test_margin_classifies_every_sample(self):
        # 算出的 margin 交給 ArmSkills 用的同一個判斷函式：空夾全判成空、夾罐全判成有
        margin = compute_margin(168.0, EMPTY, CAN)["margin_deg"]
        closed, m = math.radians(168.0), math.radians(margin)
        for a in EMPTY:
            self.assertTrue(gripper_is_empty(math.radians(a), closed, m), a)
        for a in CAN:
            self.assertFalse(gripper_is_empty(math.radians(a), closed, m), a)

    def test_rejects_overlapping_groups(self):
        # 負對照：有一次夾罐只停在 169.0°（防卡死退回全合附近）→ 分不開，不能給 margin
        with self.assertRaises(ValueError):
            compute_margin(168.0, EMPTY, CAN[:-1] + [169.0])

    def test_rejects_small_gap(self):
        # 負對照：夾罐最少離全合 3.0°、空夾最多 1.6°，間隙 1.4° < 2°
        with self.assertRaises(ValueError):
            compute_margin(168.0, EMPTY, [171.0, 171.5, 172.0, 171.2, 171.8])

    def test_real_car_2026_12_15(self):
        # 實車 grip-sample：空夾、夾直立零卡可樂罐各 5 次（/joint_states 夾爪角度）
        empty = [169.92, 170.16, 169.92, 169.92, 169.92]
        can = [172.8, 172.8, 173.04, 172.8, 173.04]
        out = compute_margin(168.0, empty, can)
        self.assertAlmostEqual(out["gap_deg"], 2.64, places=2)
        self.assertAlmostEqual(out["margin_deg"], 3.48, places=2)
        closed, m = math.radians(168.0), math.radians(round(out["margin_deg"], 1))
        for a in empty:
            self.assertTrue(gripper_is_empty(math.radians(a), closed, m), a)
        for a in can:
            self.assertFalse(gripper_is_empty(math.radians(a), closed, m), a)

    def test_requires_five_samples_each(self):
        with self.assertRaises(ValueError):
            compute_margin(168.0, EMPTY[:4], CAN)
        with self.assertRaises(ValueError):
            compute_margin(168.0, EMPTY, CAN[:4])


if __name__ == "__main__":
    unittest.main()
