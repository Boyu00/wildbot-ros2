"""common/mission/planner.py 的測試：M03 驗收條件的下一步規則，每條都有負對照。

執行（repo 根目錄）：python -m unittest discover -s tests -v
"""
import itertools
import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.mission.planner import MissionProfile, TaskPlanner, TaskType  # noqa: E402
from common.types import Pose2D  # noqa: E402
from common.world import TargetStatus, TrackedTarget  # noqa: E402

HOME = Pose2D(0.0, 0.0, 0.0)
FAR = Pose2D(3.0, 0.0, 0.0)  # 離起始區 3 m
VIEWPOINTS = [Pose2D(2.0, 2.0, 0.0), Pose2D(4.0, -1.0, 1.57)]
BRIDGE = Pose2D(1.0, 5.0, 1.57)
BRIDGE_FAR = Pose2D(1.0, 8.0, 1.57)
DOOR = Pose2D(-2.0, 3.0, 3.14)


def target(tid, x, y, status=TargetStatus.SEEN, label="purple_panda_figure", hits=3):
    return TrackedTarget(id=tid, label=label, position=Pose2D(x, y, 0.0), hits=hits,
                         last_seen_s=10.0, status=status)


def planner(profile, target_count=1, **kw):
    args = dict(profile=profile, target_count=target_count, max_failures=2, min_hits=3, home=HOME,
                home_radius_m=0.5, viewpoints=list(VIEWPOINTS), bridge_ends=(BRIDGE, BRIDGE_FAR),
                door_front=DOOR, standoff_m=0.4)
    args.update(kw)
    return TaskPlanner(**args)


def choose(p, pose=FAR, holding=False, targets=(), completed=(), visited=(), failures=None):
    return p.choose(pose, holding, list(targets), set(completed), set(visited), dict(failures or {}))


class ProfileTest(unittest.TestCase):
    def test_profile_values_match_launch_argument(self):
        self.assertEqual({p.value for p in MissionProfile},
                         {"sim_task1", "sim_task2", "sim_task3",
                          "field_task1", "field_task2", "field_task3"})
        self.assertIs(MissionProfile("field_task2"), MissionProfile.FIELD_TASK2)

    def test_allowed_sets(self):
        t1 = {TaskType.SEARCH, TaskType.GRASP_TARGET, TaskType.DELIVER_TARGET, TaskType.RETURN_HOME}
        for p in (MissionProfile.SIM_TASK1, MissionProfile.FIELD_TASK1):
            self.assertEqual(p.allowed(), t1)
        for p in (MissionProfile.SIM_TASK2, MissionProfile.FIELD_TASK2):
            self.assertEqual(p.allowed(), {TaskType.BRIDGE, TaskType.RETURN_HOME})
        for p in (MissionProfile.SIM_TASK3, MissionProfile.FIELD_TASK3):
            self.assertEqual(p.allowed(), {TaskType.DOOR})

    def test_choice_never_leaves_allowed_set(self):
        # 隨機輸入下，choose() 的結果一定在 profile.allowed() 裡
        rng = random.Random(0)
        types = list(TaskType)
        statuses = list(TargetStatus)
        for profile in MissionProfile:
            p = planner(profile, target_count=rng.randint(1, 5))
            for _ in range(300):
                targets = [target(i, rng.uniform(-5, 5), rng.uniform(-5, 5), rng.choice(statuses))
                           for i in range(rng.randint(0, 6))]
                task = choose(
                    p, pose=Pose2D(rng.uniform(-5, 5), rng.uniform(-5, 5), 0.0),
                    holding=rng.random() < 0.3, targets=targets,
                    completed=set(rng.sample(types, rng.randint(0, 3))),
                    visited=set(rng.sample(range(len(VIEWPOINTS)), rng.randint(0, 2))),
                    failures={t: rng.randint(0, 3) for t in rng.sample(types, 2)})
                if task is not None:
                    self.assertIn(task.type, profile.allowed(), profile)

    def test_task2_and_task3_never_grasp_even_with_targets(self):
        # 負對照：同樣的輸入在任務一會選 GRASP_TARGET
        targets = [target(1, 1.0, 0.0)]
        self.assertIs(choose(planner(MissionProfile.SIM_TASK1), targets=targets).type,
                      TaskType.GRASP_TARGET)
        self.assertIs(choose(planner(MissionProfile.SIM_TASK2), targets=targets).type, TaskType.BRIDGE)
        self.assertIs(choose(planner(MissionProfile.SIM_TASK3), targets=targets).type, TaskType.DOOR)
        self.assertIsNone(choose(planner(MissionProfile.SIM_TASK2), holding=True, pose=HOME,
                                 targets=targets, completed={TaskType.BRIDGE}))

    def test_missing_waypoints_rejected(self):
        with self.assertRaises(ValueError):
            planner(MissionProfile.SIM_TASK2, bridge_ends=None)
        with self.assertRaises(ValueError):
            planner(MissionProfile.FIELD_TASK3, door_front=None)
        with self.assertRaises(ValueError):
            planner(MissionProfile.SIM_TASK1, standoff_m=math.nan)
        planner(MissionProfile.SIM_TASK1, bridge_ends=None, door_front=None)  # 任務一不需要

    def test_invalid_numbers_rejected(self):
        for kw in ({"target_count": 0}, {"home_radius_m": -0.1}, {"max_failures": 0}, {"min_hits": 0},
                   {"viewpoints": [VIEWPOINTS[0], VIEWPOINTS[0]]}):
            with self.assertRaises(ValueError, msg=kw):
                planner(MissionProfile.SIM_TASK1, **kw)


class Task1RuleTest(unittest.TestCase):
    def setUp(self):
        self.p = planner(MissionProfile.FIELD_TASK1, target_count=5)

    def test_holding_selects_deliver_target(self):
        task = choose(self.p, holding=True, targets=[target(1, 3.5, 0.0)])
        self.assertIs(task.type, TaskType.DELIVER_TARGET)
        self.assertEqual(task.goal, HOME)
        # 負對照：沒夾著、同樣目標 → 去夾
        self.assertIs(choose(self.p, holding=False, targets=[target(1, 3.5, 0.0)]).type,
                      TaskType.GRASP_TARGET)

    def test_deliver_goal_uses_deliver_pose_when_given(self):
        deliver = Pose2D(-0.4, 0.1, math.pi)
        p = planner(MissionProfile.FIELD_TASK1, target_count=5, deliver=deliver)
        task = choose(p, holding=True, targets=[target(1, 3.5, 0.0)])
        self.assertIs(task.type, TaskType.DELIVER_TARGET)
        self.assertEqual(task.goal, deliver)
        # 負對照：deliver 只影響送回；送夠後 RETURN_HOME 仍回 home
        done = [target(i, 0.0, 0.0, status=TargetStatus.DELIVERED) for i in range(5)]
        self.assertEqual(choose(p, targets=done).goal, HOME)

    def test_deliver_goal_falls_back_to_home_when_none(self):
        p = planner(MissionProfile.FIELD_TASK1, target_count=5, deliver=None)
        self.assertEqual(choose(p, holding=True, targets=[target(1, 3.5, 0.0)]).goal, HOME)

    def test_nearest_seen_target(self):
        targets = [target(1, 0.0, 1.0), target(2, 3.0, 1.0), target(3, 6.0, 0.0)]   # 目標 1 在起始區外（home 0.5 m 內的不選）
        task = choose(self.p, pose=FAR, targets=targets)
        self.assertIs(task.type, TaskType.GRASP_TARGET)
        self.assertEqual(task.target_id, 2)  # 距離 1.0，比 3.0 近
        # 負對照：車移到原點附近，最近的變成 1
        self.assertEqual(choose(self.p, pose=Pose2D(0.5, 0.0, 0.0), targets=targets).target_id, 1)

    def test_targets_below_min_hits_are_not_grasped(self):
        # 只看到 2 次的目標（可能是誤判）不選；負對照：同一目標看到 3 次就選
        self.assertIs(choose(self.p, targets=[target(1, 3.5, 0.0, hits=2)]).type, TaskType.SEARCH)
        self.assertEqual(choose(self.p, targets=[target(1, 3.5, 0.0, hits=3)]).target_id, 1)
        # 較近但次數不夠的目標被略過，選較遠但確定的
        targets = [target(1, 3.1, 0.0, hits=1), target(2, 5.0, 0.0, hits=4)]
        self.assertEqual(choose(self.p, targets=targets).target_id, 2)

    def test_unconfirmed_target_checked_after_viewpoints_exhausted(self):
        weak = [target(1, 3.5, 0.0, hits=1), target(2, 6.0, 0.0, hits=2)]
        # 還有視點：先搜尋
        self.assertIs(choose(self.p, targets=weak, visited={0}).type, TaskType.SEARCH)
        # 視點用完：回頭確認最近的次數不夠目標（負對照：沒有這種目標時是 RETURN_HOME）
        task = choose(self.p, targets=weak, visited={0, 1})
        self.assertIs(task.type, TaskType.GRASP_TARGET)
        self.assertEqual(task.target_id, 1)
        self.assertIs(choose(self.p, targets=[], visited={0, 1}).type, TaskType.RETURN_HOME)
        # SEARCH 停用也算沒有視點可去
        self.assertEqual(choose(self.p, targets=weak, failures={TaskType.SEARCH: 2}).target_id, 1)
        # GRASP_TARGET 停用時不回頭
        self.assertIs(choose(self.p, targets=weak, visited={0, 1},
                             failures={TaskType.GRASP_TARGET: 2}).type, TaskType.RETURN_HOME)
        # 確認過的目標仍優先於次數不夠的（即使較遠）
        both = weak + [target(3, 9.0, 0.0, hits=5)]
        self.assertEqual(choose(self.p, targets=both, visited={0, 1}).target_id, 3)

    def test_non_seen_targets_are_ignored(self):
        targets = [target(1, 3.1, 0.0, TargetStatus.GONE), target(2, 3.2, 0.0, TargetStatus.TAKEN),
                   target(3, 3.3, 0.0, TargetStatus.DELIVERED), target(4, 5.0, 0.0)]
        self.assertEqual(choose(self.p, targets=targets).target_id, 4)

    def test_standoff_pose_faces_target(self):
        task = choose(self.p, pose=Pose2D(0.0, 0.0, 0.0), targets=[target(7, 2.0, 0.0)])
        self.assertAlmostEqual(task.goal.x, 1.6)
        self.assertAlmostEqual(task.goal.y, 0.0)
        self.assertAlmostEqual(task.goal.yaw, 0.0)
        task = choose(self.p, pose=Pose2D(0.0, 0.0, 0.0), targets=[target(7, 0.0, -3.0)])
        self.assertAlmostEqual(task.goal.y, -2.6)
        self.assertAlmostEqual(task.goal.yaw, -math.pi / 2)
        # 已在停靠距離內：原地轉向目標
        task = choose(self.p, pose=Pose2D(1.0, 1.0, 0.0), targets=[target(7, 1.0, 1.2)])
        self.assertEqual((task.goal.x, task.goal.y), (1.0, 1.0))
        self.assertAlmostEqual(task.goal.yaw, math.pi / 2)

    def test_no_target_selects_unvisited_viewpoint_in_order(self):
        task = choose(self.p, targets=[])
        self.assertIs(task.type, TaskType.SEARCH)
        self.assertEqual(task.goal, VIEWPOINTS[0])
        self.assertIsNone(task.target_id)
        self.assertEqual(choose(self.p, visited={0}).goal, VIEWPOINTS[1])
        self.assertEqual(self.p.viewpoints.index(choose(self.p, visited={0}).goal), 1)

    def test_nothing_left_returns_home_or_all_done(self):
        everything = {0, 1}
        self.assertIs(choose(self.p, pose=FAR, visited=everything).type, TaskType.RETURN_HOME)
        self.assertIsNone(choose(self.p, pose=Pose2D(0.3, 0.0, 0.0), visited=everything))

    def test_seen_target_in_home_not_grasped(self):
        # 起始區（home 0.5 m 內）的 SEEN 目標是已送回的罐子，不選去夾；區外的照選
        task = choose(self.p, targets=[target(1, 0.3, 0.2), target(2, 2.0, 1.0)])
        self.assertIs(task.type, TaskType.GRASP_TARGET)
        self.assertEqual(task.target_id, 2)
        self.assertIs(choose(self.p, targets=[target(1, 0.3, 0.2)]).type, TaskType.SEARCH)

    def test_home_radius_boundary(self):
        # 距離剛好等於 home_radius_m 算在起始區內（程式用 >）
        done = {0, 1}
        self.assertIsNone(choose(self.p, pose=Pose2D(0.5, 0.0, 0.0), visited=done))
        self.assertIs(choose(self.p, pose=Pose2D(0.51, 0.0, 0.0), visited=done).type,
                      TaskType.RETURN_HOME)

    def test_target_count_delivered_selects_return_home(self):
        delivered = [target(i, 0.1 * i, 0.0, TargetStatus.DELIVERED) for i in range(5)]
        more = [target(9, 3.5, 0.0)]
        task = choose(self.p, pose=FAR, targets=delivered + more)
        self.assertIs(task.type, TaskType.RETURN_HOME)
        self.assertEqual(task.goal, HOME)
        # 負對照：只送回 4 個 → 還會去夾第 9 號
        task = choose(self.p, pose=FAR, targets=delivered[:4] + more)
        self.assertIs(task.type, TaskType.GRASP_TARGET)
        self.assertEqual(task.target_id, 9)

    def test_sim_task1_single_target_done_at_home(self):
        p = planner(MissionProfile.SIM_TASK1, target_count=1)
        delivered = [target(1, 0.1, 0.0, TargetStatus.DELIVERED)]
        self.assertIsNone(choose(p, pose=HOME, targets=delivered))
        self.assertIs(choose(p, pose=FAR, targets=delivered).type, TaskType.RETURN_HOME)

    def test_max_failures_disables_type(self):
        targets = [target(1, 3.5, 0.0)]
        once = choose(self.p, targets=targets, failures={TaskType.GRASP_TARGET: 1})
        self.assertIs(once.type, TaskType.GRASP_TARGET)  # 負對照：1 次還會選
        twice = choose(self.p, targets=targets, failures={TaskType.GRASP_TARGET: 2})
        self.assertIs(twice.type, TaskType.SEARCH)
        both = choose(self.p, targets=targets,
                      failures={TaskType.GRASP_TARGET: 2, TaskType.SEARCH: 2})
        self.assertIs(both.type, TaskType.RETURN_HOME)
        none = choose(self.p, targets=targets, failures={t: 2 for t in TaskType})
        self.assertIsNone(none)

    def test_other_type_failures_do_not_disable(self):
        task = choose(self.p, targets=[target(1, 3.5, 0.0)],
                      failures={TaskType.SEARCH: 5, TaskType.BRIDGE: 5})
        self.assertIs(task.type, TaskType.GRASP_TARGET)

    def test_holding_with_deliver_disabled_returns_home(self):
        task = choose(self.p, holding=True, targets=[target(1, 3.5, 0.0)],
                      failures={TaskType.DELIVER_TARGET: 2})
        self.assertIs(task.type, TaskType.RETURN_HOME)


class SearchGoalTest(unittest.TestCase):
    """S23：SEARCH 先問覆蓋搜尋，給不出才用視點。"""

    def setUp(self):
        self.p = planner(MissionProfile.SIM_TASK1)
        self.calls = 0

    def goal(self, value):
        def search_goal():
            self.calls += 1
            return value
        return search_goal

    def test_search_goal_used_before_viewpoints(self):
        g = Pose2D(1.5, -0.5, 0.3)
        task = self.p.choose(FAR, False, [], set(), set(), {}, self.goal(g))
        self.assertEqual((task.type, task.goal), (TaskType.SEARCH, g))

    def test_none_falls_back_to_viewpoints(self):
        task = self.p.choose(FAR, False, [], set(), set(), {}, self.goal(None))
        self.assertEqual((task.type, task.goal), (TaskType.SEARCH, VIEWPOINTS[0]))

    def test_not_called_when_confirmed_target_exists(self):
        # 負對照：有確認的目標就去夾，不查覆蓋搜尋（查詢要問 Nav2，會卡住迴圈）
        task = self.p.choose(FAR, False, [target(1, 3.5, 0.0)], set(), set(), {}, self.goal(Pose2D(1, 1, 0)))
        self.assertIs(task.type, TaskType.GRASP_TARGET)
        self.assertEqual(self.calls, 0)

    def test_not_called_when_search_disabled(self):
        task = self.p.choose(FAR, False, [], set(), set(), {TaskType.SEARCH: 2}, self.goal(Pose2D(1, 1, 0)))
        self.assertIs(task.type, TaskType.RETURN_HOME)
        self.assertEqual(self.calls, 0)


class Task2And3RuleTest(unittest.TestCase):
    def test_bridge_then_return_home(self):
        p = planner(MissionProfile.SIM_TASK2)
        task = choose(p, pose=HOME)
        self.assertEqual((task.type, task.goal), (TaskType.BRIDGE, BRIDGE))
        after = choose(p, pose=Pose2D(1.0, 8.0, 1.57), completed={TaskType.BRIDGE})
        self.assertEqual((after.type, after.goal), (TaskType.RETURN_HOME, HOME))
        self.assertIsNone(choose(p, pose=HOME, completed={TaskType.BRIDGE}))

    def test_bridge_failures(self):
        p = planner(MissionProfile.FIELD_TASK2)
        self.assertIs(choose(p, failures={TaskType.BRIDGE: 1}).type, TaskType.BRIDGE)
        self.assertIs(choose(p, failures={TaskType.BRIDGE: 2}).type, TaskType.RETURN_HOME)

    def test_door_then_all_done_without_return_home(self):
        p = planner(MissionProfile.SIM_TASK3)
        task = choose(p, pose=HOME)
        self.assertEqual((task.type, task.goal), (TaskType.DOOR, DOOR))
        # 門推開後不在起始區也直接結束（任務三不含 RETURN_HOME）
        self.assertIsNone(choose(p, pose=FAR, completed={TaskType.DOOR}))
        self.assertIsNone(choose(p, failures={TaskType.DOOR: 2}))

    def test_choose_is_deterministic(self):
        p = planner(MissionProfile.FIELD_TASK1, target_count=5)
        targets = [target(i, x, y) for i, (x, y) in enumerate(itertools.product([1, 2], [1, -1]))]
        first = choose(p, targets=targets)
        for _ in range(10):
            self.assertEqual(choose(p, targets=list(reversed(targets))), first)


class BridgeEndsTest(unittest.TestCase):
    """兩端都能當入口：依選任務當下的位姿決定。"""

    def test_enters_at_the_end_nearest_to_current_pose(self):
        task = choose(planner(MissionProfile.SIM_TASK2), pose=Pose2D(1.0, 9.0, 0.0))
        self.assertEqual((task.goal.x, task.goal.y), (BRIDGE_FAR.x, BRIDGE_FAR.y))
        self.assertEqual((task.exit_pose.x, task.exit_pose.y), (BRIDGE.x, BRIDGE.y))

    def test_other_side_enters_the_other_end(self):
        task = choose(planner(MissionProfile.SIM_TASK2), pose=Pose2D(1.0, 4.0, 0.0))
        self.assertEqual((task.goal, task.exit_pose), (BRIDGE, BRIDGE_FAR))


if __name__ == "__main__":
    unittest.main()
