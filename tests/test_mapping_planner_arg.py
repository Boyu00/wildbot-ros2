"""mapping.launch.py 的 planner 參數：navfn＝只用 NavFn（預設）；lattice＝先 Smac Lattice 再退 NavFn。不需要 ROS（讀原始碼）。

實際行為（PlannerSelector 採用 transient_local 的 /planner_selector 字串；precheck_planners 解析成 ['NavFn']）在容器內另外驗證，
結果在 docs/data/2026-12-19_N01_第五趟膨脹帶讀錯topic/analysis/results/planner_parts.txt。
"""
import ast
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LAUNCH = (ROOT / "ros2" / "wildbot_team_ros" / "launch" / "mapping.launch.py").read_text(encoding="utf-8")
BT = ROOT / "ros2" / "wildbot_team_ros" / "config"


class PlannerArgTest(unittest.TestCase):
    def test_argument_defaults_to_navfn(self):
        tree = ast.parse(LAUNCH)
        defaults = {}
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and getattr(node.func, "id", "") == "DeclareLaunchArgument" and node.args:
                if isinstance(node.args[0], ast.Constant) and node.args[0].value == "planner":
                    defaults = {k.arg: k.value.value for k in node.keywords if isinstance(k.value, ast.Constant)}
        self.assertEqual(defaults.get("default_value"), "navfn")

    def test_navfn_publishes_the_selector_topic_the_behavior_trees_listen_to(self):
        self.assertRegex(LAUNCH, r'"/planner_selector",\s*"std_msgs/msg/String",\s*"\{data: NavFn\}"')
        self.assertIn('"--qos-durability", "transient_local"', LAUNCH)
        for name in ("navigate_real_recovery.xml", "navigate_real_explore.xml", "navigate_with_planner_fallback.xml"):
            xml = (BT / name).read_text(encoding="utf-8")
            self.assertRegex(xml, r'topic_name="planner_selector"', name)

    def test_selector_process_only_runs_for_navfn(self):
        start = LAUNCH.index("planner_selector = ExecuteProcess(")
        block = LAUNCH[start:LAUNCH.index("\n    )\n", start)]
        self.assertIn("condition=IfCondition(", block)
        self.assertIn("== 'navfn'", block)

    def test_precheck_follows_the_planner_argument(self):
        self.assertIn('"precheck_planners"', LAUNCH)
        self.assertRegex(LAUNCH, r"NavFn.*== 'navfn'.*GridBased")

    def test_selector_is_in_the_launch_description(self):
        self.assertRegex(LAUNCH, r"explore_proxy, planner_selector, explore")


if __name__ == "__main__":
    unittest.main()
