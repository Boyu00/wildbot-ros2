"""S22：Nav2 的原地轉指令第一步就要能越過轉向死區（用 S21 的 harsh 擾動值當檢查基準）。"""
import unittest
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]


def _load(path):
    return yaml.safe_load((REPO / path).read_text(encoding="utf-8"))


class InPlaceTurnTest(unittest.TestCase):
    def setUp(self):
        self.nav2 = _load("ros2/wildbot_team_ros/config/nav2_params.yaml")
        harsh = _load("configs/disturbance.yaml")["presets"]["harsh"]
        self.deadband = max(_values(harsh["w_deadband_radps"]))
        self.turn_left = 1.0 - max(abs(v) for v in _values(harsh["w_scale_frac"]))

    def test_controller_leaves_the_deadband_from_standstill(self):
        # Regulated Pure Pursuit 每步最多比里程現速多 max_angular_accel × 控制週期；
        # 車沒動時里程是 0，第一步不夠大就永遠停在那裡
        server = self.nav2["controller_server"]["ros__parameters"]
        first_step = server["FollowPath"]["max_angular_accel"] / server["controller_frequency"]
        self.assertGreater(first_step * self.turn_left, self.deadband)

    def test_recovery_spin_minimum_leaves_the_deadband(self):
        slowest = self.nav2["behavior_server"]["ros__parameters"]["min_rotational_vel"]
        self.assertGreater(slowest * self.turn_left, self.deadband)


def _values(entry):
    return entry if isinstance(entry, list) else [entry]


if __name__ == "__main__":
    unittest.main()
