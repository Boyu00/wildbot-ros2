"""bringup.launch.py 的 sim_odom_noise 參數（S18）。不需要 ROS。"""
import sys
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros._sim_setup import sim_bridge_overrides  # noqa: E402

BRINGUP = ROOT / "ros2" / "wildbot_team_ros" / "launch" / "bringup.launch.py"
BRIDGE_YAML = ROOT / "ros2" / "wildbot_team_ros" / "config" / "unity_bridge_sim.yaml"


class SimBridgeOverridesTest(unittest.TestCase):
    def test_noise_on_with_imu_heading(self):
        self.assertEqual(sim_bridge_overrides("imu_heading", "true"),
                         {"sim_odom": "imu_heading", "sim_odom_noise": True})
        self.assertEqual(sim_bridge_overrides("imu_heading", "TRUE")["sim_odom_noise"], True)

    def test_noise_off_passes_every_sim_odom(self):
        for mode in ("physics", "commanded", "imu_heading"):
            with self.subTest(mode=mode):
                self.assertEqual(sim_bridge_overrides(mode, "false"), {"sim_odom": mode, "sim_odom_noise": False})

    def test_noise_rejected_without_imu_heading(self):
        # 橋接節點本身也會拒絕（UnityBridgeNode 的 ValueError）；launch 先擋，錯誤訊息比較早出現
        for mode in ("physics", "commanded"):
            with self.subTest(mode=mode), self.assertRaises(RuntimeError):
                sim_bridge_overrides(mode, "true")

    def test_bad_values_rejected(self):
        with self.assertRaises(RuntimeError):
            sim_bridge_overrides("imu_heading", "yes")
        with self.assertRaises(RuntimeError):
            sim_bridge_overrides("odom", "false")

    def test_defaults_are_off(self):
        # 預設關閉（tasks.csv S18）：launch 參數與設定檔都要是 false
        src = BRINGUP.read_text(encoding="utf-8")
        self.assertIn('DeclareLaunchArgument("sim_odom_noise", default_value="false"', src)
        self.assertIn("sim_bridge_overrides(", src)
        params = yaml.safe_load(BRIDGE_YAML.read_text(encoding="utf-8"))["unity_bridge_node"]["ros__parameters"]
        self.assertIs(params["sim_odom_noise"], False)


if __name__ == "__main__":
    unittest.main()
