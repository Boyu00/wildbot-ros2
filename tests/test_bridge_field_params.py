"""mission.yaml 的 bridge_params_field（N04）：能建成 BridgeCrossing，且與 組員 B 實量的橋尺寸一致。不需要 ROS。"""
import sys
import unittest
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
from common.behaviors.bridge import BridgeCrossing, BridgeParams  # noqa: E402

CONFIG = REPO / "ros2" / "wildbot_team_ros" / "config" / "mission.yaml"


class BridgeFieldParamsTest(unittest.TestCase):
    def setUp(self):
        doc = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))["mission_node"]["ros__parameters"]
        self.values = yaml.safe_load(doc["bridge_params_field"])

    def test_builds_behavior(self):
        BridgeCrossing(BridgeParams(**self.values))

    def test_rail_width_is_measured_60cm(self):
        self.assertAlmostEqual(self.values["rail_width_m"], 0.60)

    def test_field_speed_is_slower_than_sim(self):
        self.assertLess(self.values["cross_speed_mps"], 0.45)

    def test_timeout_covers_crossing_at_speed(self):
        # 起點到出口約 0.40 + 2.00 + 0.25 = 2.65 m，要留 2 倍以上餘裕
        self.assertGreater(self.values["timeout_s"], 2 * 2.65 / self.values["cross_speed_mps"] * 0.5)


if __name__ == "__main__":
    unittest.main()


class BridgeArmPoseConfigTest(unittest.TestCase):
    def test_real_bridge_pose_is_raised_and_within_limits(self):
        poses = yaml.safe_load((REPO / "configs" / "arm_poses_real.yaml").read_text(encoding="utf-8"))["poses"]
        limits = yaml.safe_load((REPO / "configs" / "safety.yaml").read_text(encoding="utf-8"))["arm_limits_deg"]
        self.assertEqual((poses["BRIDGE"]["arm_1_deg"], poses["BRIDGE"]["arm_2_deg"]), (115.7, 82.6))
        # 要比 CARRY 高（arm_1 角度越小手臂越高）
        self.assertLess(poses["BRIDGE"]["arm_1_deg"], poses["CARRY"]["arm_1_deg"] - 15)
        for joint, key in (("arm_1_joint", "arm_1_deg"), ("arm_2_joint", "arm_2_deg"), ("gripper_joint", "gripper_deg")):
            lo, hi = limits[joint]
            self.assertTrue(lo <= poses["BRIDGE"][key] <= hi, joint)

    def test_field_profile_sets_bridge_pose_sim_does_not(self):
        cfg = REPO / "ros2" / "wildbot_team_ros" / "config"
        get = lambda n: yaml.safe_load((cfg / n).read_text(encoding="utf-8"))["mission_node"]["ros__parameters"]
        self.assertEqual(get("mission_field.yaml")["bridge_arm_pose"], "BRIDGE")
        self.assertEqual(get("mission.yaml")["bridge_arm_pose"], "")
