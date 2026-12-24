"""模擬相機要和實車量測一致（S16）：橋接節點的 TF 與 unity_patch 擺相機的數值。"""
import re
import unittest
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
# 實車量測（E01，docs/platform_notes.md「尺寸」與「手臂伸出姿勢」）：基準四輪中心、地面；x 前、y 左、z 上
REAL = {"camera_x_m": 0.1025, "camera_y_m": 0.020, "camera_z_m": 0.250, "camera_pitch_deg": 25.3}


class SimCameraPoseTest(unittest.TestCase):
    def test_bridge_tf_matches_the_real_car(self):
        path = REPO / "ros2/wildbot_team_ros/config/unity_bridge_sim.yaml"
        params = yaml.safe_load(path.read_text(encoding="utf-8"))["unity_bridge_node"]["ros__parameters"]
        self.assertEqual({k: params[k] for k in REAL}, REAL)

    def test_unity_patch_places_the_camera_at_the_same_pose(self):
        source = (REPO / "unity_patch/Assets/Scripts/camera/StudentCameraBridge.cs").read_text(encoding="utf-8")
        found = dict(re.findall(r"const float (\w+) = (-?[0-9.]+)f;", source))
        self.assertEqual({"camera_x_m": float(found["RealForwardM"]), "camera_y_m": float(found["RealLeftM"]),
                          "camera_z_m": float(found["RealHeightM"]),
                          "camera_pitch_deg": float(found["RealPitchDeg"])}, REAL)
        self.assertIn("PlaceCameraLikeRealCar();", source)


if __name__ == "__main__":
    unittest.main()
