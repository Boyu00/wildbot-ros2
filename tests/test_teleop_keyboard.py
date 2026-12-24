"""tools/teleop_keyboard.py 不需要 ROS 與終端機的部分：按鍵對應、速度上限、逾時停車、斜率（備援建圖）。"""
import ast
import sys
import unittest
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
import teleop_keyboard as tk  # noqa: E402


def run(t, seconds, start=0.0, dt=0.05):
    """每 dt 秒呼叫一次 step，回傳最後的 (vx, wz)。"""
    out, now = (0.0, 0.0), start
    for _ in range(int(round(seconds / dt))):
        now += dt
        out = t.step(now, dt)
    return out


class TeleopTest(unittest.TestCase):
    def test_forward_reaches_target_speed(self):
        t = tk.Teleop(0.15, 0.4)
        t.key("w", 0.0)
        vx, wz = run(t, 0.5)
        self.assertAlmostEqual(vx, 0.15)
        self.assertEqual(wz, 0.0)

    def test_rotate_signs(self):
        t = tk.Teleop(0.15, 0.4)
        t.key("a", 0.0)
        self.assertGreater(run(t, 0.5)[1], 0)
        t = tk.Teleop(0.15, 0.4)
        t.key("d", 0.0)
        self.assertLess(run(t, 0.5)[1], 0)

    def test_reverse_arc(self):
        t = tk.Teleop(0.15, 0.4)
        t.key("z", 0.0)
        vx, wz = run(t, 0.5)
        self.assertLess(vx, 0)
        self.assertGreater(wz, 0)

    def test_stops_after_hold_timeout(self):
        """負對照：沒有持續收到按鍵就必須停，不能一直開。"""
        t = tk.Teleop(0.15, 0.4)
        t.key("w", 0.0)
        run(t, 0.3)
        vx, _ = run(t, 2.0, start=0.3)
        self.assertEqual(vx, 0.0)

    def test_held_key_keeps_moving(self):
        t = tk.Teleop(0.15, 0.4)
        now = 0.0
        for _ in range(60):            # 3 s，每 0.05 s 都有重複按鍵
            now += 0.05
            t.key("w", now)
            vx, _ = t.step(now, 0.05)
        self.assertAlmostEqual(vx, 0.15)

    def test_space_stops_immediately(self):
        t = tk.Teleop(0.15, 0.4)
        t.key("w", 0.0)
        run(t, 0.5)
        t.key(" ", 0.6)
        self.assertEqual(t.step(0.65, 0.05), (0.0, 0.0))

    def test_acceleration_is_ramped(self):
        t = tk.Teleop(0.30, 0.4)
        t.key("w", 0.0)
        vx, _ = t.step(0.05, 0.05)
        self.assertAlmostEqual(vx, tk.ACCEL_MPS2 * 0.05)
        self.assertLess(vx, 0.30)

    def test_speed_never_exceeds_caps(self):
        t = tk.Teleop(5.0, 5.0)
        self.assertEqual((t.linear, t.angular), (tk.MAX_LINEAR_MPS, tk.MAX_ANGULAR_RADPS))
        for _ in range(30):
            t.key("r", 0.0)
        self.assertLessEqual(t.linear, tk.MAX_LINEAR_MPS)
        self.assertLessEqual(t.angular, tk.MAX_ANGULAR_RADPS)

    def test_slower_key_reduces_speed(self):
        t = tk.Teleop(0.15, 0.4)
        t.key("f", 0.0)
        self.assertLess(t.linear, 0.15)

    def test_unknown_key_does_not_move(self):
        t = tk.Teleop()
        t.key("p", 0.0)
        self.assertEqual(run(t, 0.5), (0.0, 0.0))


class ConsistencyTest(unittest.TestCase):
    def test_caps_match_velocity_smoother(self):
        params = yaml.safe_load((REPO / "ros2/wildbot_team_ros/config/nav2_params.yaml").read_text(encoding="utf-8"))
        limit = params["velocity_smoother"]["ros__parameters"]["max_velocity"][0]
        self.assertEqual(tk.MAX_LINEAR_MPS, limit)

    def test_publishes_to_same_topic_as_ros_io(self):
        src = (REPO / "ros2/wildbot_team_ros/wildbot_team_ros/ros_io.py").read_text(encoding="utf-8")
        self.assertIn(f'CMD_VEL_TOPIC = "{tk.CMD_VEL_TOPIC}"', src)

    def test_launch_file_parses_and_uses_shared_slam_params(self):
        text = (REPO / "ros2/wildbot_team_ros/launch/teleop_mapping.launch.py").read_text(encoding="utf-8")
        ast.parse(text)
        self.assertIn('"slam_toolbox.yaml"', text)
        self.assertNotIn("navigation_launch", text)      # 備援路徑不依賴 Nav2

    def test_launch_runs_the_same_depth_pipeline_as_mapping(self):
        """teleop 也要有深度記憶（/team/nav_map → save_map 的 _nav），閘門與門檻讀 mapping.launch.py，不另寫數值。"""
        text = (REPO / "ros2/wildbot_team_ros/launch/teleop_mapping.launch.py").read_text(encoding="utf-8")
        for node in ('"point_cloud_xyz_node"', '"self_filter_node"', '"depth_memory_node"'):
            self.assertIn(node, text)
        self.assertIn("mapping._REAL_ROTATION_GATE", text)
        self.assertIn("mapping._depth_memory_filter(", text)
        self.assertIn('"/camera/depth/image_raw/compressedDepth"', text)


if __name__ == "__main__":
    unittest.main()
