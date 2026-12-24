"""tools/s03_nav_check.py 的換算與判定（S03 驗收腳本；真值只做驗收，D12）。不需要 ROS。"""
import math
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO))
from s03_nav_check import (UnityReference, exit_code, goal_errors, lidar_reading, passes,
                           point_passes)
from common.types import Pose2D  # noqa: E402

# base_link 物件原點在車中心的 前 +0.114、左 -0.334（docs/test_log.md 2026-12-09）
OFFSET_FWD, OFFSET_LEFT = -0.114, 0.334


def unity_reading(center_x, center_z, rot_y_deg):
    """由車中心的 Unity 世界座標（X、Z）反推 Inspector 會顯示的 base_link 物件位置。"""
    yaw = math.radians(rot_y_deg)
    forward = (math.sin(yaw), math.cos(yaw))
    left = (-math.cos(yaw), math.sin(yaw))
    x = center_x - OFFSET_FWD * forward[0] - OFFSET_LEFT * left[0]
    z = center_z - OFFSET_FWD * forward[1] - OFFSET_LEFT * left[1]
    return x, z, rot_y_deg


class UnityReferenceTest(unittest.TestCase):
    def setUp(self):
        # 起點：車中心在 Unity (2, 3)、朝 Unity +X（rotY 90°）；地圖上是 (1.5, 1.65, 180°)
        self.ref = UnityReference(unity_reading(2.0, 3.0, 90.0), Pose2D(1.5, 1.65, math.pi))

    def assert_pose(self, pose, x, y, yaw_deg):
        self.assertAlmostEqual(pose.x, x, places=6)
        self.assertAlmostEqual(pose.y, y, places=6)
        self.assertAlmostEqual(math.degrees(math.atan2(math.sin(pose.yaw - math.radians(yaw_deg)),
                                                      math.cos(pose.yaw - math.radians(yaw_deg)))), 0.0, places=6)

    def test_start_maps_to_start_pose(self):
        self.assert_pose(self.ref.to_map(unity_reading(2.0, 3.0, 90.0)), 1.5, 1.65, 180.0)

    def test_driving_forward_follows_map_heading(self):
        self.assert_pose(self.ref.to_map(unity_reading(3.0, 3.0, 90.0)), 0.5, 1.65, 180.0)

    def test_unity_right_turn_is_clockwise_in_map(self):
        self.assert_pose(self.ref.to_map(unity_reading(2.0, 3.0, 180.0)), 1.5, 1.65, 90.0)

    def test_vehicle_left_is_map_left(self):
        # 朝 Unity +X 時車的左邊是 Unity +Z；地圖朝 180° 時左邊是 -y
        self.assert_pose(self.ref.to_map(unity_reading(2.0, 4.0, 90.0)), 1.5, 0.65, 180.0)


class LidarTruthTest(unittest.TestCase):
    """真值改用 Unity LiDAR 訊息的雷射世界座標與朝向（s03_truth_tap.py 記下）。"""

    def test_lidar_reading_is_shifted_back_to_base_link(self):
        # 雷射在 base_link 前方 0.084 m；起點車中心在 Unity (2, 3)、朝 +X，之後原地轉成朝 +Z
        ref = UnityReference(lidar_reading({"scannerX": 2.084, "scannerZ": 3.0, "scannerForwardX": 1.0,
                                            "scannerForwardZ": 0.0}), Pose2D(1.5, 1.65, math.pi),
                             center_offset=(-0.084, 0.0))
        pose = ref.to_map(lidar_reading({"scannerX": 2.0, "scannerZ": 3.084, "scannerForwardX": 0.0,
                                         "scannerForwardZ": 1.0}))
        self.assertAlmostEqual(pose.x, 1.5, places=6)
        self.assertAlmostEqual(pose.y, 1.65, places=6)
        self.assertAlmostEqual(math.degrees(pose.yaw) % 360, 270.0, places=6)


class JudgeTest(unittest.TestCase):
    def test_errors_wrap_angle(self):
        pos, yaw = goal_errors(Pose2D(0, 0, math.radians(179)), Pose2D(0.03, 0.04, math.radians(-179)))
        self.assertAlmostEqual(pos, 0.05)
        self.assertAlmostEqual(math.degrees(yaw), 2.0)

    def test_thresholds_are_inclusive_acceptance(self):
        self.assertTrue(passes(0.15, math.radians(15)))
        self.assertFalse(passes(0.151, 0.0))
        self.assertFalse(passes(0.0, math.radians(15.1)))

    def test_idle_velocity_fails_the_point(self):
        # D05：到達了但 Nav2 閒置時還在送非零速度
        self.assertFalse(point_passes(reached=True, driving_nonzero=100, idle_nonzero=1))

    def test_no_velocity_seen_while_driving_fails_the_point(self):
        # 沒收到任何行駛指令時，「閒置 0 則」不代表乾淨（訂閱沒接上也會是 0）
        self.assertFalse(point_passes(reached=True, driving_nonzero=0, idle_nonzero=0))
        self.assertTrue(point_passes(reached=True, driving_nonzero=100, idle_nonzero=0))

    def test_exit_code_needs_nine_verified_points(self):
        self.assertEqual(exit_code(passed=9, verified=True), 0)
        self.assertEqual(exit_code(passed=8, verified=True), 1)
        self.assertEqual(exit_code(passed=10, verified=False), 1)   # --no-truth 不能當驗收


if __name__ == "__main__":
    unittest.main()
