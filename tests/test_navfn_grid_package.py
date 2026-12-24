"""wildbot_navfn_grid 套件（D40）：外掛名稱、函式庫名稱與 mapping.launch.py 的替換字串要一致（不編譯 C++）。"""
import re
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "ros2" / "wildbot_navfn_grid"


class NavfnGridPackageTest(unittest.TestCase):
    def test_plugin_xml_matches_launch_and_sources(self):
        cls = ET.parse(PKG / "global_planner_plugin.xml").getroot().find("class")
        plugin = cls.get("type")
        launch = (ROOT / "ros2" / "wildbot_team_ros" / "launch" / "mapping.launch.py").read_text(encoding="utf-8")
        self.assertIn(f'"{plugin}"', launch)
        self.assertIn("planner_server.ros__parameters.NavFn.plugin", launch)
        ns, name = plugin.split("::")
        source = (PKG / "src" / "navfn_planner.cpp").read_text(encoding="utf-8")
        self.assertIn(f"PLUGINLIB_EXPORT_CLASS({ns}::{name}", source)

    def test_library_and_package_names_agree(self):
        lib = ET.parse(PKG / "global_planner_plugin.xml").getroot().get("path")
        cmake = (PKG / "CMakeLists.txt").read_text(encoding="utf-8")
        self.assertEqual(re.search(r"project\((\w+)\)", cmake).group(1), lib)
        self.assertEqual(ET.parse(PKG / "package.xml").getroot().find("name").text, lib)

    def test_negative_control_original_nav2_plugin_is_not_ours(self):
        # 對照：原版類別名不得出現在我們的外掛描述檔，否則會和 nav2_navfn_planner 衝突
        self.assertNotIn("nav2_navfn_planner", (PKG / "global_planner_plugin.xml").read_text(encoding="utf-8"))

    def test_no_env_switches_left_in_sources(self):
        self.assertNotIn("getenv", (PKG / "src" / "navfn.cpp").read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
