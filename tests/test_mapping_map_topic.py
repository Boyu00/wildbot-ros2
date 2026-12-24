"""mapping.launch.py 的 map_topic 改寫（D39）：全域 static_layer 要讀 padded_map，膨脹帶那一層要保持讀 /team/obstacle_halo。

2026-12-19 第四、第五趟實車建圖：rewrites 裡有 "map_topic" 這個末端鍵名，RewrittenYaml 把任何層級的 map_topic 都改掉，
膨脹帶那一層也被改成 /team/padded_map，膨脹帶從來沒進過全域 costmap。這裡走真的啟動檔流程（_with_depth_inflation
產生暫存參數檔 → 真的 RewrittenYaml），不是模擬它；需要 ROS（launch、nav2_common），缺了就明確失敗。
"""
import ast
import importlib.util
import sys
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "ros2" / "wildbot_team_ros"
sys.path.insert(0, str(PKG))
LAUNCH = PKG / "launch" / "mapping.launch.py"
NAV2 = PKG / "config" / "nav2_params.yaml"
HALO = "/team/obstacle_halo"


def _load_launch():
    try:
        import nav2_common.launch  # noqa: F401
        import launch  # noqa: F401
    except ImportError as error:
        raise AssertionError(f"缺少 ROS 環境（{error}）：這個測試要在 team 容器內跑（source /opt/ros/<distro>/setup.bash）") from error
    spec = importlib.util.spec_from_file_location("mapping_launch_under_test", LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _global(params: dict) -> dict:
    return params["global_costmap"]["global_costmap"]["ros__parameters"]


class MapTopicRewriteTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.launch = _load_launch()

    def _rewritten(self, rewrites: dict) -> dict:
        from launch import LaunchContext
        from nav2_common.launch import RewrittenYaml
        staged = self.launch._with_depth_inflation(str(NAV2))     # 實車＋加寬：加上膨脹帶那一層的暫存參數檔
        out = RewrittenYaml(source_file=staged, param_rewrites=rewrites, convert_types=True).perform(LaunchContext())
        return yaml.safe_load(Path(out).read_text(encoding="utf-8"))

    def _rewrites(self, padding: bool) -> dict:
        from wildbot_team_ros._nav2_setup import static_map_topic_rewrite
        return {"inflation_radius": "0.42", **static_map_topic_rewrite(padding)}

    def test_static_layer_reads_padded_map_and_halo_layer_keeps_its_topic(self):
        g = _global(self._rewritten(self._rewrites(True)))
        self.assertEqual(g["static_layer"]["map_topic"], "/team/padded_map")
        self.assertEqual(g["depth_inflation_layer"]["map_topic"], HALO)

    def test_without_padding_static_layer_reads_map_and_halo_layer_keeps_its_topic(self):
        g = _global(self._rewritten(self._rewrites(False)))
        self.assertEqual(g["static_layer"]["map_topic"], "/map")
        self.assertEqual(g["depth_inflation_layer"]["map_topic"], HALO)

    def test_negative_control_bare_map_topic_key_clobbers_the_halo_layer(self):
        """負對照：舊寫法（末端鍵名 map_topic）會把膨脹帶那一層也改掉。這個前提成立，上面兩個測試才有意義。"""
        g = _global(self._rewritten({"inflation_radius": "0.42", "map_topic": "/team/padded_map"}))
        self.assertEqual(g["depth_inflation_layer"]["map_topic"], "/team/padded_map")

    def test_halo_layer_is_before_inflation_layer_in_the_plugin_list(self):
        g = _global(self._rewritten(self._rewrites(True)))
        plugins = g["plugins"]
        self.assertLess(plugins.index("depth_inflation_layer"), plugins.index("inflation_layer"))
        self.assertTrue(g["use_maximum"])
        self.assertFalse(g["trinary_costmap"])


class LocalDepthMemoryLayerTest(unittest.TestCase):
    """局部 costmap 的深度記憶層（D44）：走真的 _with_local_depth_memory 與真的 RewrittenYaml。需要 ROS，缺了就明確失敗。"""

    @classmethod
    def setUpClass(cls):
        cls.launch = _load_launch()

    def _local(self, padding: bool) -> dict:
        from launch import LaunchContext
        from nav2_common.launch import RewrittenYaml
        from wildbot_team_ros._nav2_setup import static_map_topic_rewrite
        staged = self.launch._with_local_depth_memory(str(NAV2))
        if padding:
            staged = self.launch._with_depth_inflation(staged)
        out = RewrittenYaml(source_file=staged, param_rewrites={"inflation_radius": "0.42", **static_map_topic_rewrite(padding)},
                            convert_types=True).perform(LaunchContext())
        return yaml.safe_load(Path(out).read_text(encoding="utf-8"))["local_costmap"]["local_costmap"]["ros__parameters"]

    def test_layer_reads_the_grid_topic_and_is_first(self):
        for padding in (True, False):
            local = self._local(padding)
            self.assertEqual(local["depth_memory_layer"]["map_topic"], "/team/depth_memory_grid")
            self.assertEqual(local["depth_memory_layer"]["plugin"], "nav2_costmap_2d::StaticLayer")
            self.assertEqual(local["plugins"][0], "depth_memory_layer")
            self.assertEqual(local["plugins"][1:], ["obstacle_layer", "depth_layer", "inflation_layer"])
            self.assertTrue(local["use_maximum"])

    def test_global_costmap_is_not_touched(self):
        from launch import LaunchContext  # noqa: F401
        staged = yaml.safe_load(Path(self.launch._with_local_depth_memory(str(NAV2))).read_text(encoding="utf-8"))
        original = yaml.safe_load(NAV2.read_text(encoding="utf-8"))
        self.assertEqual(staged["global_costmap"], original["global_costmap"])

    def test_memory_node_gets_a_grid_larger_than_the_local_window(self):
        params = self.launch._depth_memory_filter(str(NAV2))
        local = yaml.safe_load(NAV2.read_text(encoding="utf-8"))["local_costmap"]["local_costmap"]["ros__parameters"]
        self.assertAlmostEqual(params["grid_half_size_m"], max(local["width"], local["height"]) / 2 + 1.5)

    def test_local_depth_layer_lists_only_the_live_depth_source_on_the_real_car(self):
        self.assertEqual(self.launch._REAL_LOCAL_DEPTH_SOURCES, "depth")


class LaunchSourceTest(unittest.TestCase):
    """不需要 ROS：launch 檔不得再用末端鍵名 "map_topic" 當 rewrites 的鍵（有人加回去這裡就會失敗）。"""

    def test_rewrites_never_use_the_bare_map_topic_key(self):
        tree = ast.parse(LAUNCH.read_text(encoding="utf-8"))
        bad = []
        for node in ast.walk(tree):
            if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "rewrites" for t in node.targets):
                if isinstance(node.value, ast.Dict):
                    bad += [k.value for k in node.value.keys if isinstance(k, ast.Constant) and k.value == "map_topic"]
            if isinstance(node, ast.Subscript) and isinstance(node.value, ast.Name) and node.value.id == "rewrites":
                if isinstance(node.slice, ast.Constant) and node.slice.value == "map_topic":
                    bad.append("map_topic")
        self.assertEqual(bad, [], "rewrites 不能用 map_topic 這個末端鍵名；用 static_map_topic_rewrite（完整路徑）")

    def test_global_static_layer_path_exists_in_nav2_params(self):
        from wildbot_team_ros._nav2_setup import GLOBAL_STATIC_MAP_TOPIC_KEY
        node = yaml.safe_load(NAV2.read_text(encoding="utf-8"))
        for part in GLOBAL_STATIC_MAP_TOPIC_KEY.split("."):
            self.assertIn(part, node, f"{GLOBAL_STATIC_MAP_TOPIC_KEY} 在 nav2_params.yaml 裡找不到 {part}")
            node = node[part]


if __name__ == "__main__":
    unittest.main()
