"""實車局部 costmap 解析度（N01，2026-12-20 第六趟）：只改局部、全域維持 0.05，模擬不受影響。

第六趟離東牆 0.42 m 要原地轉 166°，雷射對矩形外框實際間隙 4.1 cm，0.05 m 的格把它吃掉，RPP 判 collision ahead，
探索最後一個邊界被列黑名單。這裡走真的 RewrittenYaml（需要 ROS，缺了就明確失敗），鍵用完整路徑，
負對照：末端鍵名 "resolution" 會連全域 costmap 一起改掉。
"""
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
LOCAL_KEY = "local_costmap.local_costmap.ros__parameters.resolution"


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


class LocalResolutionRewriteTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.launch = _load_launch()

    def _rewritten(self, rewrites: dict) -> dict:
        from launch import LaunchContext
        from nav2_common.launch import RewrittenYaml
        staged = self.launch._with_depth_inflation(self.launch._with_local_depth_memory(str(NAV2)))   # 實車的暫存參數檔
        out = RewrittenYaml(source_file=staged, param_rewrites=rewrites, convert_types=True).perform(LaunchContext())
        return yaml.safe_load(Path(out).read_text(encoding="utf-8"))

    @staticmethod
    def _res(params: dict, costmap: str) -> float:
        return params[costmap][costmap]["ros__parameters"]["resolution"]

    def test_real_value_is_finer_than_the_shared_value(self):
        shared = yaml.safe_load(NAV2.read_text(encoding="utf-8"))["local_costmap"]["local_costmap"]["ros__parameters"]["resolution"]
        self.assertAlmostEqual(shared, 0.05)
        self.assertAlmostEqual(float(self.launch._REAL_LOCAL_COSTMAP_RESOLUTION_M), 0.025)

    def test_full_path_key_changes_only_the_local_costmap(self):
        params = self._rewritten({LOCAL_KEY: self.launch._REAL_LOCAL_COSTMAP_RESOLUTION_M})
        self.assertAlmostEqual(self._res(params, "local_costmap"), 0.025)
        self.assertIsInstance(self._res(params, "local_costmap"), float)
        self.assertAlmostEqual(self._res(params, "global_costmap"), 0.05)

    def test_negative_control_bare_key_also_changes_the_global_costmap(self):
        """負對照：末端鍵名會改到每一層的 resolution，全域也變 0.025。這個前提成立，上面的完整路徑才有意義。"""
        params = self._rewritten({"resolution": "0.025"})
        self.assertAlmostEqual(self._res(params, "global_costmap"), 0.025)

    def test_launch_uses_the_full_path_key_only_for_the_real_car(self):
        source = LAUNCH.read_text(encoding="utf-8")
        self.assertIn(f'rewrites["{LOCAL_KEY}"] = _REAL_LOCAL_COSTMAP_RESOLUTION_M', source)
        real_block = source.split('if robot == "real":', 1)[1].split("source = LaunchConfiguration", 1)[0]
        self.assertIn(LOCAL_KEY, real_block)


if __name__ == "__main__":
    unittest.main()
