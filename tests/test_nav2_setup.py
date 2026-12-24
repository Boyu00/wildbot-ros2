"""ros2/wildbot_team_ros/wildbot_team_ros/_nav2_setup.py 的測試（S03）。不需要 ROS。

執行（repo 根目錄）：python -m unittest discover -s tests -v
"""
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros._nav2_setup import (  # noqa: E402
    depth_obstacles_enabled, footprint_about_rotation_center, inflation_radius,
    load_geometry, planning_map_path)

GEOMETRY = {"body_front_m": 0.2, "body_rear_m": 0.1, "body_left_m": 0.15, "body_right_m": 0.05,
            "rotation_center_x_m": 0.1, "rotation_center_y_m": -0.02}


class FootprintTest(unittest.TestCase):
    def test_corners_are_shifted_to_rotation_center(self):
        self.assertEqual(footprint_about_rotation_center(GEOMETRY),
                         "[[0.100, 0.170], [0.100, -0.030], [-0.200, -0.030], [-0.200, 0.170]]")


class InflationRadiusTest(unittest.TestCase):
    PATH = str(REPO / "ros2" / "wildbot_team_ros" / "config" / "robot_geometry.yaml")

    def test_small_body_keeps_the_minimum(self):
        # 手臂收合時的外框（±0.194 × ±0.163，外接半徑 0.253 m）
        small = dict(body_front_m=0.194, body_rear_m=0.194, body_left_m=0.163, body_right_m=0.163,
                     rotation_center_x_m=0.0, rotation_center_y_m=0.0)
        self.assertEqual(inflation_radius(small), "0.28")

    def test_sim_body_is_the_extended_one(self):
        self.assertEqual(inflation_radius(load_geometry(self.PATH, "sim")), "0.39")

    def test_real_body_with_extended_arm_covers_the_gripper(self):
        # 前角 (0.3475, 0.173) 的外接半徑 0.388 m（含手臂夾爪總長 55 cm）
        self.assertEqual(inflation_radius(load_geometry(self.PATH, "real")), "0.39")


class LoadGeometryTest(unittest.TestCase):
    def _write(self, text):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        path = Path(d.name) / "geometry.yaml"
        path.write_text(text, encoding="utf-8")
        return str(path)

    def test_repo_sim_geometry_loads(self):
        path = REPO / "ros2" / "wildbot_team_ros" / "config" / "robot_geometry.yaml"
        self.assertIn("body_front_m", load_geometry(str(path), "sim"))

    def test_unmeasured_value_fails_and_names_it(self):
        body = "".join(f"  {k}: {v}\n" for k, v in GEOMETRY.items() if k != "rotation_center_x_m")
        path = self._write("real:\n" + body + "  rotation_center_x_m: null\n")
        with self.assertRaisesRegex(RuntimeError, "rotation_center_x_m"):
            load_geometry(path, "real")


class PlanningMapTest(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.dir = Path(d.name)
        (self.dir / "field.yaml").write_text("image: field.pgm\n", encoding="utf-8")

    def test_uses_nav_map_next_to_the_laser_map(self):
        (self.dir / "field_nav.yaml").write_text("image: field_nav.pgm\n", encoding="utf-8")
        self.assertEqual(planning_map_path(str(self.dir / "field.yaml")), str(self.dir / "field_nav.yaml"))

    def test_missing_nav_map_fails_instead_of_planning_on_laser_map(self):
        # 雷射地圖看不到橋端；默默退回會讓車開上橋（D17）
        with self.assertRaisesRegex(RuntimeError, "field_nav.yaml"):
            planning_map_path(str(self.dir / "field.yaml"))

    def test_missing_laser_map_fails(self):
        with self.assertRaisesRegex(RuntimeError, "nowhere.yaml"):
            planning_map_path(str(self.dir / "nowhere.yaml"))


class DepthObstaclesDefaultTest(unittest.TestCase):
    """D31：深度預設開；只有明確寫 false 才關。"""

    def test_empty_value_turns_on_everywhere(self):
        for robot, profile in (("sim", "sim_task1"), ("sim", "sim_task2"), ("sim", "sim_task3"),
                               ("real", "field_task1"), ("real", "field_task2")):
            self.assertTrue(depth_obstacles_enabled("", robot, profile), (robot, profile))

    def test_explicit_value_overrides(self):
        self.assertFalse(depth_obstacles_enabled("false", "sim", "sim_task1"))
        self.assertFalse(depth_obstacles_enabled("false", "real", "field_task1"))   # 負對照：明確關閉要生效
        self.assertTrue(depth_obstacles_enabled("True", "real", "field_task1"))

    def test_rejects_other_values(self):
        with self.assertRaises(RuntimeError):
            depth_obstacles_enabled("yes", "sim", "sim_task1")


if __name__ == "__main__":
    unittest.main()
