"""行為樹的 FollowPath 都要指定存在的 goal checker（D34 補充）。不需要 ROS。

nav2_params.yaml 的 controller_server 有兩個 goal checker 時，FollowPath 沒指定 goal_checker_id 會被 controller_server 拒絕
（"FollowPath called with goal_checker name '' ... which does not exist"）。第六趟實車（2026-12-20）巡邏結束後回起點因此
一直失敗：探索／巡邏用的 navigate_real_explore.xml 有指定，回起點用的 navigate_real_recovery.xml 沒有。
"""
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parents[1] / "ros2" / "wildbot_team_ros" / "config"
CONTROLLER = yaml.safe_load((CONFIG / "nav2_params.yaml").read_text(encoding="utf-8"))["controller_server"]["ros__parameters"]
CHECKERS = list(CONTROLLER["goal_checker_plugins"])


def unresolved_follow_paths(xml_text: str, checkers: list[str]) -> list[str]:
    """回傳沒辦法對到 goal checker 的 FollowPath（描述字串）；只有一個 checker 時空白可以（Nav2 會用唯一那個）。"""
    bad = []
    for node in ET.fromstring(xml_text).iter("FollowPath"):
        name = node.get("goal_checker_id", "")
        if name.startswith("{"):
            # 黑板變數：樹裡要有 GoalCheckerSelector 輸出它，且預設值是存在的 checker
            sel = [n for n in ET.fromstring(xml_text).iter("GoalCheckerSelector") if n.get("selected_goal_checker") == name]
            if not sel:
                bad.append(f"goal_checker_id 用黑板變數 {name}，但樹裡沒有 GoalCheckerSelector 輸出它")
            elif sel[0].get("default_goal_checker") not in checkers:
                bad.append(f"GoalCheckerSelector 預設 {sel[0].get('default_goal_checker')} 不在 {checkers}")
        elif name == "" and len(checkers) != 1:
            bad.append("沒指定 goal_checker_id")
        elif name and name not in checkers:
            bad.append(f"goal_checker_id={name} 不在 {checkers}")
    return bad


class BehaviorTreeGoalCheckerTest(unittest.TestCase):
    def test_params_really_have_more_than_one_checker(self):
        """前提：有兩個以上 checker，空白才會出錯；這個前提變了，下面的負對照要重新想。"""
        self.assertGreater(len(CHECKERS), 1)

    def test_every_follow_path_in_every_tree_names_an_existing_checker(self):
        trees = sorted(CONFIG.glob("*.xml"))
        self.assertGreaterEqual(len(trees), 3)
        for tree in trees:
            with self.subTest(tree=tree.name):
                text = tree.read_text(encoding="utf-8")
                self.assertIn("<FollowPath", text)
                self.assertEqual(unresolved_follow_paths(text, CHECKERS), [])

    def test_return_home_and_task_trees_use_the_general_checker(self):
        """回起點、任務導航要看朝向（yaw 0.26 rad）；只有探索樹用只看位置的 explore_goal_checker。"""
        expected = {"navigate_real_recovery.xml": "general_goal_checker",
                    "navigate_with_planner_fallback.xml": "general_goal_checker",
                    "navigate_real_explore.xml": "explore_goal_checker"}
        for name, checker in expected.items():
            with self.subTest(tree=name):
                root = ET.parse(CONFIG / name).getroot()
                ids = {n.get("goal_checker_id") for n in root.iter("FollowPath")}
                if ids == {"{selected_goal_checker}"}:   # 由 GoalCheckerSelector 決定，預設值要是 checker
                    ids = {n.get("default_goal_checker") for n in root.iter("GoalCheckerSelector")}
                self.assertEqual(ids, {checker})

    def test_goal_checker_selector_variable_needs_a_selector(self):
        """負對照：FollowPath 用 {selected_goal_checker} 但樹裡沒有 GoalCheckerSelector，要被抓到。"""
        tree = ('<root><BehaviorTree>%s<FollowPath path="{path}" goal_checker_id="{selected_goal_checker}"/></BehaviorTree></root>')
        sel = '<GoalCheckerSelector selected_goal_checker="{selected_goal_checker}" default_goal_checker="%s"/>'
        self.assertEqual(unresolved_follow_paths(tree % (sel % "general_goal_checker"), CHECKERS), [])
        self.assertEqual(len(unresolved_follow_paths(tree % "", CHECKERS)), 1)
        self.assertEqual(len(unresolved_follow_paths(tree % (sel % "nope"), CHECKERS)), 1)

    def test_navigation_launch_rewrites_only_the_general_checker(self):
        """launch 不可用不分層的 xy／yaw_goal_tolerance 改寫：會連 explore_goal_checker 一起蓋掉。"""
        text = (CONFIG.parent / "launch" / "navigation.launch.py").read_text(encoding="utf-8")
        self.assertNotIn('"xy_goal_tolerance"', text)
        self.assertNotIn('"yaw_goal_tolerance"', text)
        self.assertIn("general_goal_checker.xy_goal_tolerance", text)

    def test_negative_control_missing_id_is_caught(self):
        """負對照：第六趟實車用的寫法（沒指定）在兩個 checker 時要被抓到；只有一個 checker 時不算錯。"""
        old = '<root><BehaviorTree><FollowPath path="{path}" controller_id="{selected_controller}"/></BehaviorTree></root>'
        self.assertEqual(unresolved_follow_paths(old, CHECKERS), ["沒指定 goal_checker_id"])
        self.assertEqual(unresolved_follow_paths(old, CHECKERS[:1]), [])
        typo = old.replace('controller_id=', 'goal_checker_id="general_checker" controller_id=')
        self.assertEqual(len(unresolved_follow_paths(typo, CHECKERS)), 1)


if __name__ == "__main__":
    unittest.main()
