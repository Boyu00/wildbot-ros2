"""定位備案 localizer:=slam_toolbox 的設定（S22 項目 4）。不需要 ROS。"""
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros._nav2_setup import check_localizer, slam_localization_params  # noqa: E402

MAPS = ROOT / "ros2" / "wildbot_team_ros" / "maps"


class SlamLocalizationParamsTest(unittest.TestCase):
    def test_uses_the_posegraph_saved_next_to_the_map(self):
        params = slam_localization_params(str(MAPS / "task2_3_bridge_door.yaml"))
        self.assertEqual(params["mode"], "localization")
        self.assertEqual(Path(params["map_file_name"]), MAPS / "task2_3_bridge_door")
        self.assertEqual(params["transform_timeout"], 1.0)     # 比照 AMCL transform_tolerance

    def test_map_without_posegraph_raises(self):
        with tempfile.TemporaryDirectory() as folder:
            (Path(folder) / "m.yaml").write_text("image: m.pgm\n", encoding="utf-8")
            (Path(folder) / "m.posegraph").write_bytes(b"")     # 少 .data
            with self.assertRaisesRegex(RuntimeError, "m.data"):
                slam_localization_params(str(Path(folder) / "m.yaml"))


class CheckLocalizerTest(unittest.TestCase):
    def test_accepts_amcl_with_mission_and_slam_toolbox_without(self):
        check_localizer("amcl", "true")
        check_localizer("slam_toolbox", "false")

    def test_slam_toolbox_with_mission_raises_because_localize_needs_amcl(self):
        with self.assertRaisesRegex(RuntimeError, "request_nomotion_update"):
            check_localizer("slam_toolbox", "True")

    def test_unknown_localizer_raises(self):
        with self.assertRaisesRegex(RuntimeError, "amcl"):
            check_localizer("slam", "false")


if __name__ == "__main__":
    unittest.main()
