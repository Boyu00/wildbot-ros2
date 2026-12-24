"""parse_start_pose（N04）：開機寫死的初始位姿。不需要 ROS。"""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.mission.planner import parse_start_pose  # noqa: E402


class ParseStartPoseTest(unittest.TestCase):
    def test_empty_means_use_home(self):
        self.assertIsNone(parse_start_pose(""))
        self.assertIsNone(parse_start_pose("  "))

    def test_parses_xy_and_degrees(self):
        pose = parse_start_pose("-0.01, 3.22, 90")
        self.assertEqual((pose.x, pose.y), (-0.01, 3.22))
        self.assertAlmostEqual(pose.yaw, math.pi / 2)

    def test_rejects_wrong_count_and_non_finite(self):
        for bad in ("1,2", "1,2,3,4", "a,b,c", "1,2,nan", "1,inf,0"):
            with self.assertRaises(ValueError, msg=bad):
                parse_start_pose(bad)


if __name__ == "__main__":
    unittest.main()
