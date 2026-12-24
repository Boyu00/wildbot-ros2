"""模擬的雷射、手臂姿勢、車體外框、相機視角要和實車量測一致（docs/platform_notes.md「實車」）。"""
import math
import re
import sys
import unittest
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros.unity_codec import ArmSimMapping  # noqa: E402

LASER_X_M, LASER_Z_M = 0.035, 0.30                    # 雷射掃描平面（尺量）
ARM_REAL_DEG = (149.3, 81.8, 211.4)                   # 手臂伸出姿勢（實車關節角）
ARM_UNITY_DEG = [120.0, 81.8, 43.4]                   # 同一姿勢在 Unity 的偏移（爪尖位置實測吻合）
DEPTH_W, DEPTH_H, DEPTH_FY = 1280, 800, 953.52        # 實車深度內參
WIDTH, HEIGHT = 640, 400                              # 模擬影像：和實車深度同長寬比


def load(path):
    return yaml.safe_load((REPO / path).read_text(encoding="utf-8"))


def bridge_params():
    return load("ros2/wildbot_team_ros/config/unity_bridge_sim.yaml")["unity_bridge_node"]["ros__parameters"]


def constants(path):
    source = (REPO / path).read_text(encoding="utf-8")
    return {k: float(v) for k, v in re.findall(r"const (?:float|int) (\w+) = (-?[0-9.]+)f?;", source)}


class LaserTest(unittest.TestCase):
    def test_bridge_tf_unity_patch_and_tool_agree_with_the_real_car(self):
        params = bridge_params()
        self.assertEqual((params["laser_x_m"], params["laser_z_m"]), (LASER_X_M, LASER_Z_M))
        cs = constants("unity_patch/Assets/Scripts/Sensor/StudentLidarBridge.cs")
        self.assertEqual((cs["RealLaserForwardM"], cs["RealLaserHeightM"]), (LASER_X_M, LASER_Z_M))
        tool = (REPO / "tools/measure_gap.py").read_text(encoding="utf-8")
        self.assertIn(f"_LASER_X_M = {LASER_X_M}", tool)


class ArmTest(unittest.TestCase):
    def test_real_extended_pose_maps_to_the_matching_unity_pose(self):
        mapping = ArmSimMapping.from_yaml(str(REPO / "configs/arm_sim_mapping.yaml"))
        unity = mapping.to_unity([math.radians(v) for v in ARM_REAL_DEG])
        for got, want in zip(unity.values(), ARM_UNITY_DEG):
            self.assertAlmostEqual(got, want, places=3)

    def test_sim_starts_and_homes_in_the_extended_pose(self):
        self.assertEqual(bridge_params()["arm_init_offsets_deg"], ARM_UNITY_DEG)
        home = load("configs/arm_poses_sim.yaml")["poses"]["HOME"]
        self.assertEqual((home["arm_1_deg"], home["arm_2_deg"], home["gripper_deg"]), ARM_REAL_DEG)

    def test_sim_footprint_is_the_extended_real_one(self):
        geometry = load("ros2/wildbot_team_ros/config/robot_geometry.yaml")
        self.assertEqual(geometry["sim"], geometry["real"])


class CameraFovTest(unittest.TestCase):
    def test_image_size_and_fov_match_the_real_depth_camera(self):
        vfov_deg = round(math.degrees(2 * math.atan(DEPTH_H / 2 / DEPTH_FY)), 1)
        self.assertEqual(vfov_deg, 45.5)
        self.assertEqual(WIDTH / HEIGHT, DEPTH_W / DEPTH_H)
        self.assertEqual(bridge_params()["camera_vertical_fov_deg"], vfov_deg)
        cs = constants("unity_patch/Assets/Scripts/camera/StudentCameraBridge.cs")
        self.assertEqual((cs["RealVerticalFovDeg"], cs["RealImageWidth"], cs["RealImageHeight"]),
                         (vfov_deg, WIDTH, HEIGHT))


if __name__ == "__main__":
    unittest.main()
