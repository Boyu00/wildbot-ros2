"""configs/waypoints_sim_task2_3.yaml 對照規劃地圖（S03）。不需要 ROS。"""
import math
import sys
import unittest
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO))
from s03_nav_check import acceptance_goals  # noqa: E402

MAPS = REPO / "ros2" / "wildbot_team_ros" / "maps"
# 車體外框 0.388 x 0.326 m 的外接半徑 0.253 m，再留一點定位誤差
MIN_CLEARANCE_M = 0.30


def occupied_cells(name):
    meta = yaml.safe_load((MAPS / f"{name}.yaml").read_text(encoding="utf-8"))
    data = (MAPS / meta["image"]).read_bytes()
    # P5：魔術字、(註解)、寬 高、最大值，之後是像素
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            i = data.index(b"\n", i) + 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    width, height = int(tokens[1]), int(tokens[2])
    pixels = data[i + 1:i + 1 + width * height]
    res, ox, oy = meta["resolution"], meta["origin"][0], meta["origin"][1]
    return [(ox + (k % width + 0.5) * res, oy + (height - 1 - k // width + 0.5) * res)
            for k, v in enumerate(pixels) if (255 - v) / 255 >= meta["occupied_thresh"]]


class SimTask23WaypointsTest(unittest.TestCase):
    def setUp(self):
        path = REPO / "configs" / "waypoints_sim_task2_3.yaml"
        self.doc = yaml.safe_load(path.read_text(encoding="utf-8"))
        self.cells = occupied_cells("task2_3_bridge_door_nav")

    def poses(self):
        for key in ("bridge_end_a", "bridge_end_b", "door_front", "deliver"):
            if key in self.doc:
                yield key, self.doc[key]
        for key in ("viewpoints", "check_goals"):
            for i, goal in enumerate(self.doc[key]):
                yield f"{key}[{i}]", goal

    def test_has_acceptance_waypoints_and_at_least_ten_goals(self):
        for key in ("home", "bridge_end_a", "bridge_end_b", "door_front", "viewpoints"):
            self.assertIn(key, self.doc)
        self.assertGreaterEqual(len(acceptance_goals(self.doc)), 10)

    def test_start_pose_footprint_does_not_overlap_obstacles(self):
        # home 是 Unity 實際起始位置，不能挪；檢查車體外框（config/robot_geometry.yaml 的 sim）
        home = self.doc["home"]
        geometry = yaml.safe_load((REPO / "ros2" / "wildbot_team_ros" / "config" / "robot_geometry.yaml")
                                  .read_text(encoding="utf-8"))["sim"]
        yaw = math.radians(home["yaw_deg"])
        inside = []
        for x, y in self.cells:
            dx, dy = x - home["x"], y - home["y"]
            ahead = dx * math.cos(yaw) + dy * math.sin(yaw)
            left = -dx * math.sin(yaw) + dy * math.cos(yaw)
            if (-geometry["body_rear_m"] <= ahead <= geometry["body_front_m"]
                    and -geometry["body_right_m"] <= left <= geometry["body_left_m"]):
                inside.append((x, y))
        self.assertEqual(inside, [])

    def test_every_pose_is_clear_of_obstacles(self):
        for name, pose in self.poses():
            with self.subTest(name):
                clearance = min(math.hypot(x - pose["x"], y - pose["y"]) for x, y in self.cells)
                self.assertGreaterEqual(clearance, MIN_CLEARANCE_M)

    def test_negative_control_bridge_centre_is_not_clear(self):
        self.assertLess(min(math.hypot(x - 0.45, y - 0.0) for x, y in self.cells), MIN_CLEARANCE_M)


if __name__ == "__main__":
    unittest.main()


class FieldWaypointsTest(unittest.TestCase):
    """configs/waypoints_field.yaml（N04）對照 run6 的規劃地圖：兩橋端要在地圖內、離障礙夠遠，且橋軸方向和兩點連線一致。"""

    def setUp(self):
        self.doc = yaml.safe_load((REPO / "configs" / "waypoints_field.yaml").read_text(encoding="utf-8"))
        self.cells = occupied_cells("field_1220_run6_nav")

    def test_bridge_ends_clear_of_obstacles(self):
        for key in ("bridge_end_a", "bridge_end_b"):
            p = self.doc[key]
            nearest = min(math.hypot(x - p["x"], y - p["y"]) for x, y in self.cells)
            self.assertGreaterEqual(nearest, MIN_CLEARANCE_M, f"{key} 離最近障礙 {nearest:.3f} m")

    def test_bridge_axis_matches_end_to_end_direction(self):
        a, b = self.doc["bridge_end_a"], self.doc["bridge_end_b"]
        axis = math.degrees(math.atan2(b["y"] - a["y"], b["x"] - a["x"]))
        self.assertAlmostEqual(axis, a["yaw_deg"], delta=3.0)
        self.assertAlmostEqual(math.hypot(b["x"] - a["x"], b["y"] - a["y"]), 2.95, delta=0.15)
