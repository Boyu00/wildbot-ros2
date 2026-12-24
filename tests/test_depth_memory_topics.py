"""局部 costmap 的深度記憶改成取代式的 StaticLayer 讀 /team/depth_memory_grid；全域仍讀點雲（D44）。不需要 ROS。

局部 costmap 在 odom 座標，ObstacleLayer 標過的格子不會自己消失：map 座標的記憶隨每次 SLAM 修正轉到不同的 odom 位置再標一次，
舊的清不掉（第五趟：局部 costmap 的 lethal 格 14–47% 沒有任何現在的感測支持，殘影讓往北的通道看起來被擋住）。
"""
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "ros2" / "wildbot_team_ros"
NAV2 = yaml.safe_load((PKG / "config" / "nav2_params.yaml").read_text(encoding="utf-8"))


def _layer(costmap: str) -> dict:
    return NAV2[costmap][costmap]["ros__parameters"]["depth_layer"]


class DepthMemoryTopicsTest(unittest.TestCase):
    def test_local_costmap_no_longer_accumulates_the_memory_through_an_obstacle_layer(self):
        """局部 depth_layer 不再有 depth_memory 來源（累積型的 ObstacleLayer 會留下殘影）；改由 depth_memory_layer（啟動檔加）。"""
        self.assertNotIn("depth_memory", _layer("local_costmap"))
        self.assertEqual(NAV2["local_costmap"]["local_costmap"]["ros__parameters"]["global_frame"], "odom")

    def test_global_costmap_keeps_the_map_frame_point_cloud_memory(self):
        self.assertEqual(_layer("global_costmap")["depth_memory"]["topic"], "/team/depth_memory")
        self.assertEqual(NAV2["global_costmap"]["global_costmap"]["ros__parameters"]["global_frame"], "map")

    def test_node_publishes_the_cloud_and_the_grid_in_the_map_frame(self):
        source = (PKG / "wildbot_team_ros" / "depth_memory_node.py").read_text(encoding="utf-8")
        self.assertIn('"/team/depth_memory"', source)
        self.assertIn('"/team/depth_memory_grid"', source)
        self.assertNotIn("depth_memory_odom", source)
        self.assertRegex(source, r'_frame\s*=\s*"map"')

    def test_launch_records_the_grid_and_not_the_removed_odom_topic(self):
        launch = (PKG / "launch" / "mapping.launch.py").read_text(encoding="utf-8")
        self.assertIn('"/team/depth_memory_grid"', launch)
        self.assertNotIn("depth_memory_odom", launch)

    def test_component_diagram_has_the_topic(self):
        puml = (ROOT / "diagrams" / "component_obstacles.puml").read_text(encoding="utf-8")
        self.assertRegex(puml, r"DMN --> NAV2 : .*/team/depth_memory_grid")
        self.assertNotIn("depth_memory_odom", puml)

    def test_class_diagram_has_window(self):
        puml = (ROOT / "diagrams" / "class_obstacles.puml").read_text(encoding="utf-8")
        self.assertIn("window(center_x_m: float, center_y_m: float, half_size_m: float) : Grid", puml)

    def test_clearing_is_off_by_default_and_switchable_from_launch(self):
        """清除（D43）：節點與啟動檔預設都關；depth_clear:=true 才開。"""
        source = (PKG / "wildbot_team_ros" / "depth_memory_node.py").read_text(encoding="utf-8")
        self.assertRegex(source, r'declare_parameter\("clear_min_misses",\s*0\)')
        launch = (PKG / "launch" / "mapping.launch.py").read_text(encoding="utf-8")
        self.assertRegex(launch, r'DeclareLaunchArgument\("depth_clear",\s*default_value="false"')
        self.assertIn('"clear_min_misses"', launch)


if __name__ == "__main__":
    unittest.main()
