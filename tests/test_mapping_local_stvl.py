"""實車局部即時深度層換成 STVL 並衰減（D47，N01 第七趟）；深度轉動閘門只給實車。

第七趟：局部 depth_layer 是 ObstacleLayer、clearing False，轉動時投影歪掉的格永遠留著，外框一開始就壓到 lethal。
這裡走真的暫存參數檔（需要 ROS，缺了就明確失敗）。負對照：共用的 nav2_params.yaml（模擬）仍是 ObstacleLayer。
"""
import sys
import unittest
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_mapping_local_resolution import LAUNCH, NAV2, PKG, _load_launch  # noqa: E402


def _local(params: dict) -> dict:
    return params["local_costmap"]["local_costmap"]["ros__parameters"]


class LocalStvlTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.launch = _load_launch()
        staged = cls.launch._with_local_stvl(cls.launch._with_local_depth_memory(str(NAV2)))
        cls.params = yaml.safe_load(Path(staged).read_text(encoding="utf-8"))
        cls.shared = yaml.safe_load(NAV2.read_text(encoding="utf-8"))

    def test_real_local_depth_layer_is_stvl_with_linear_decay(self):
        layer = _local(self.params)["depth_layer"]
        self.assertEqual(layer["plugin"], "spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer")
        self.assertEqual(layer["decay_model"], 0)
        self.assertAlmostEqual(layer["voxel_decay"], 5.0)
        self.assertTrue(layer["depth"]["marking"])
        self.assertFalse(layer["depth"]["clearing"])

    def test_thresholds_come_from_the_shared_depth_source(self):
        old = _local(self.shared)["depth_layer"]["depth"]
        new = _local(self.params)["depth_layer"]["depth"]
        self.assertEqual(new["topic"], old["topic"])
        self.assertAlmostEqual(new["min_obstacle_height"], old["min_obstacle_height"])
        self.assertAlmostEqual(new["max_obstacle_height"], old["max_obstacle_height"])
        self.assertAlmostEqual(new["obstacle_range"], old["obstacle_max_range"])

    def test_depth_memory_layer_kept_first_and_not_decayed(self):
        local = _local(self.params)
        self.assertEqual(local["plugins"][0], "depth_memory_layer")
        self.assertIn("depth_layer", local["plugins"])
        self.assertEqual(local["depth_memory_layer"]["plugin"], "nav2_costmap_2d::StaticLayer")

    def test_global_depth_layer_unchanged(self):
        g = self.params["global_costmap"]["global_costmap"]["ros__parameters"]["depth_layer"]
        self.assertEqual(g["plugin"], "nav2_costmap_2d::ObstacleLayer")

    def test_negative_control_shared_params_still_obstacle_layer(self):
        """負對照：沒經過 _with_local_stvl 的共用檔（模擬）仍是 ObstacleLayer、clearing False。"""
        layer = _local(self.shared)["depth_layer"]
        self.assertEqual(layer["plugin"], "nav2_costmap_2d::ObstacleLayer")
        self.assertFalse(layer["depth"]["clearing"])

    def test_launch_applies_stvl_and_rotation_gate_only_for_real(self):
        source = LAUNCH.read_text(encoding="utf-8")
        self.assertIn("source = _with_local_stvl(_with_local_depth_memory(source))", source)
        self.assertIn('**(_REAL_ROTATION_GATE if robot == "real" else {})', source)
        self.assertEqual(self.launch._REAL_ROTATION_GATE, {"rotation_max_radps": 0.1, "rotation_settle_s": 0.5})
        shared = yaml.safe_load((PKG / "config" / "self_filter.yaml").read_text(encoding="utf-8"))
        self.assertEqual(shared["self_filter_node"]["ros__parameters"]["rotation_max_radps"], 0.0)


class TeleopDepthNodesTest(unittest.TestCase):
    """teleop_mapping.launch.py 實際產生深度管線節點，閘門參數與 mapping.launch.py 相同（需要 ROS）。"""

    @classmethod
    def setUpClass(cls):
        _load_launch()      # 缺 ROS 就明確失敗
        import importlib.util
        path = PKG / "launch" / "teleop_mapping.launch.py"
        spec = importlib.util.spec_from_file_location("teleop_launch_under_test", path)
        cls.teleop = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.teleop)

    def _nodes(self, depth: str):
        from launch import LaunchContext
        ctx = LaunchContext()
        ctx.launch_configurations.update({"depth_obstacles": depth, "nav2_params_file": str(NAV2),
                                          "geometry_file": str(PKG / "config" / "robot_geometry.yaml"),
                                          "depth_image_topic": "/camera/depth/image_raw"})
        return self.teleop._depth_nodes(ctx)

    def test_three_depth_nodes_with_the_real_gate(self):
        nodes = self._nodes("true")
        names = [n._Node__node_executable for n in nodes]
        # 第一個是 base_link → base_rotation_center 靜態 TF（self_filter_node 要用；2026-12-21 漏了，深度點雲 0 張）
        self.assertEqual(names, ["static_transform_publisher", "point_cloud_xyz_node", "self_filter_node", "depth_memory_node"])
        self.assertIn("base_rotation_center", [a.text if hasattr(a, "text") else str(a)
                                               for part in nodes[0]._Node__arguments for a in (part if isinstance(part, (list, tuple)) else [part])])
        # launch_ros 把參數鍵正規化成 (TextSubstitution,) 元組
        params = {"".join(part.text for part in key): value for key, value in nodes[2]._Node__parameters[1].items()}
        self.assertEqual({k: params[k] for k in ("rotation_max_radps", "rotation_settle_s")},
                         self.teleop._mapping_launch()._REAL_ROTATION_GATE)

    def test_negative_control_depth_off_has_no_nodes(self):
        self.assertEqual(self._nodes("false"), [])


if __name__ == "__main__":
    unittest.main()
