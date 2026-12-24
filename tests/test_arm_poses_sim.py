"""configs/arm_poses_sim.yaml 的檢查（S06）。

不需要 ROS 或 Unity。姿態在 Unity 實測填入前，這些測試會明確失敗（不是略過）。
D14 夾限的比對等 common/safety.py 的 ArmLimits（M05）完成後改用它，數值不在這裡另寫一份。

執行（repo 根目錄）：python -m unittest tests.test_arm_poses_sim -v
"""
import math
import sys
import unittest
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros.unity_codec import ArmSimMapping  # noqa: E402

POSES_PATH = REPO / "configs" / "arm_poses_sim.yaml"
MAPPING_PATH = REPO / "configs" / "arm_sim_mapping.yaml"
REQUIRED_POSES = ("HOME", "PRE_GRASP", "GRASP", "CARRY", "RELEASE", "ABOVE_HANDLE", "PRESS_HANDLE")
JOINT_KEYS = ("arm_1_deg", "arm_2_deg", "gripper_deg")


def load_poses():
    return yaml.safe_load(POSES_PATH.read_text(encoding="utf-8"))


class ArmPosesSimFileTest(unittest.TestCase):
    def setUp(self):
        self.data = load_poses()

    def test_has_exactly_required_poses(self):
        self.assertEqual(sorted(self.data["poses"]), sorted(REQUIRED_POSES))

    def test_every_pose_has_three_joint_keys(self):
        for name in REQUIRED_POSES:
            with self.subTest(pose=name):
                self.assertEqual(sorted(self.data["poses"][name]), sorted(JOINT_KEYS))

    def test_all_values_measured(self):
        missing = [f"{name}.{key}" for name in REQUIRED_POSES for key in JOINT_KEYS
                   if self.data["poses"][name][key] is None]
        for key in ("gripper_open_deg", "gripper_closed_deg"):
            if self.data.get(key) is None:
                missing.append(key)
        self.assertEqual(missing, [], "尚未在 Unity 實測（S06 用 tools/sim_arm_teach.py 量測後填入）")

    def test_values_are_finite_numbers(self):
        for name in REQUIRED_POSES:
            for key in JOINT_KEYS:
                value = self.data["poses"][name][key]
                if value is None:
                    continue  # 由 test_all_values_measured 回報
                with self.subTest(pose=name, joint=key):
                    self.assertIsInstance(value, (int, float))
                    self.assertTrue(math.isfinite(value))


class ArmPosesSimReachableTest(unittest.TestCase):
    """每個姿態經 arm_sim_mapping.yaml 換算後都在 Unity ±150° 內（換算表或姿態未填時明確失敗）。"""

    def test_every_pose_converts_to_unity(self):
        mapping = ArmSimMapping.from_yaml(str(MAPPING_PATH))
        data = load_poses()
        key_of = {"arm_1_joint": "arm_1_deg", "arm_2_joint": "arm_2_deg",
                  "gripper_joint": "gripper_deg"}
        for name in REQUIRED_POSES:
            pose = data["poses"][name]
            with self.subTest(pose=name):
                values = [pose[key_of[j]] for j in mapping.joint_names]
                self.assertNotIn(None, values, f"{name} 尚未實測")
                mapping.to_unity([math.radians(v) for v in values])


if __name__ == "__main__":
    unittest.main()
