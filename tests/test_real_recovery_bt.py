"""實車建圖的行為樹（D29）：恢復行為不清 costmap、不用 Spin，重規劃與 NavFn 備援仍在（D20）。"""
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

CONFIG = Path(__file__).resolve().parents[1] / "ros2" / "wildbot_team_ros" / "config"


def tags(name):
    return [element.tag for element in ET.parse(CONFIG / name).getroot().iter()]


class RealRecoveryTreeTest(unittest.TestCase):
    def test_real_tree_never_clears_costmaps_or_spins(self):
        real = tags("navigate_real_recovery.xml")
        self.assertNotIn("ClearEntireCostmap", real)
        self.assertNotIn("Spin", real)

    def test_real_tree_keeps_replanning_fallback_and_backup(self):
        real = tags("navigate_real_recovery.xml")
        self.assertEqual(real.count("ComputePathToPose"), 2)     # Lattice，失敗改 NavFn（D20）
        self.assertIn("RateController", real)
        self.assertIn("FollowPath", real)
        self.assertIn("BackUp", real)

    def test_default_tree_is_unchanged_negative_control(self):
        default = tags("navigate_with_planner_fallback.xml")      # 模擬與任務仍用原本的樹
        self.assertIn("Spin", default)
        self.assertIn("ClearEntireCostmap", default)


if __name__ == "__main__":
    unittest.main()
