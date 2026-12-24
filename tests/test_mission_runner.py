"""common/mission/runner.py 的測試：MissionRunner 依狀態機與下一步規則驅動 RobotIO、Navigator、手臂。

RobotIO、Navigator、手臂、TargetMemory、行為用假物件：這裡驗證的是 MissionRunner 的流程（什麼時候送哪個事件、
呼叫了什麼），不是那些元件本身；狀態機與 TaskPlanner 用真的。ROS 端（RosIO、ArmSkills、MissionNode）要在模擬驗收。

執行（repo 根目錄）：python -m unittest discover -s tests -v
"""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.mission.planner import MissionProfile, TaskPlanner, TaskType  # noqa: E402
from common.mission.runner import MissionRunner  # noqa: E402
from common.mission.target_history import SKIP_LOST_S  # noqa: E402
from common.mission.states import MissionMachine, MissionState  # noqa: E402
from common.safety import SafetyGate  # noqa: E402
from common.types import BehaviorStatus, Command, Observation, Pose2D  # noqa: E402
from common.world import TargetStatus, TrackedTarget  # noqa: E402

S = MissionState
HOME = Pose2D(0.0, 0.0, 0.0)
FAR = Pose2D(3.0, 0.0, 0.0)
BRIDGE_ENTRY = Pose2D(1.0, 5.0, 1.57)
BRIDGE_EXIT = Pose2D(1.0, 8.0, 1.57)
DOOR = Pose2D(-2.0, 3.0, 3.14)
VIEWPOINTS = [Pose2D(2.0, 2.0, 0.0), Pose2D(4.0, -1.0, 1.57)]


class FakeIO:
    def __init__(self, pose=FAR):
        self.pose = pose
        self.sent: list[Command] = []
        self.stops = 0

    def observe(self):
        return Observation(stamp_s=0.0, pose=self.pose, front_min_m=5.0, rear_min_m=5.0)

    def send(self, cmd):
        self.sent.append(cmd)

    def stop(self):
        self.stops += 1


class FakeNav:
    def __init__(self):
        self.goals: list[Pose2D] = []
        self.initial: list[Pose2D] = []
        self.cancels = 0
        self.position_only: list[bool] = []
        self.precise: list[bool] = []
        self.result = BehaviorStatus.RUNNING

    def go_to(self, goal, position_only=False, precise=False):
        self.goals.append(goal)
        self.position_only.append(position_only)
        self.precise.append(precise)
        self.result = BehaviorStatus.RUNNING

    def status(self):
        return self.result

    def cancel(self):
        self.cancels += 1
        self.result = BehaviorStatus.FAILED

    def set_initial_pose(self, pose):
        self.initial.append(pose)

    def clear_costmaps(self):
        self.clears = getattr(self, "clears", 0) + 1
        return getattr(self, "clear_ok", True)

    def path_length(self, goal):
        # 假物件：記下被問的點，給直線距離（FakeIO 的位姿固定在 FAR）；blocked(goal) 為真的點規劃不到
        self.path_queries = getattr(self, "path_queries", []) + [goal]
        blocked = getattr(self, "blocked", None)
        if blocked is not None and blocked(goal):
            return None
        return math.hypot(goal.x - FAR.x, goal.y - FAR.y)


class FakeArm:
    def __init__(self):
        self.calls: list[str] = []
        self.move_ok = True
        self.grasp_ok = True
        self.release_ok = True
        self.is_holding = False

    def move_to(self, pose):
        self.calls.append(f"move_to:{pose}")
        return self.move_ok

    def grasp(self):
        self.calls.append("grasp")
        self.is_holding = self.grasp_ok
        return self.grasp_ok

    def release(self):
        self.calls.append("release")
        self.is_holding = False
        return self.release_ok

    def holding(self):
        return self.is_holding


class FakeMemory:
    def __init__(self, targets=()):
        self._targets = {t.id: t for t in targets}

    def targets(self, status):
        return [t for t in self._targets.values() if t.status is status]

    def mark(self, target_id, status):
        self._targets[target_id].status = status

    def status_of(self, target_id):
        return self._targets[target_id].status


class FakeBehavior:
    """step() 依序回傳 script 裡的狀態，最後一個重複。"""

    def __init__(self, *script, cmd=None):
        self.script = list(script)
        self.cmd = cmd or Command(v_mps=0.1)
        self.resets = []

    def reset(self, *args):
        self.resets.append(args)

    def step(self, obs):
        status = self.script.pop(0) if len(self.script) > 1 else self.script[0]
        return self.cmd, status


def target(tid, x, y, status=TargetStatus.SEEN):
    return TrackedTarget(id=tid, label="purple_panda_figure", position=Pose2D(x, y, 0.0), hits=3,
                         last_seen_s=0.0, status=status)


class Harness:
    def __init__(self, profile, *, memory=None, approach=None, bridge=None, door=None, pose=FAR,
                 target_count=1, gate=None, timeouts=None, search=None, viewpoints=VIEWPOINTS, held_offset=0.0,
                 release_radius=0.3, bridge_arm_pose="", home_check=(0.0, 0.0, 0), initial_scan=0.0,
                 **runner_kw):
        self.io = FakeIO(pose)
        self.nav = FakeNav()
        self.arm = FakeArm()
        self.memory = memory
        self.logs: list[str] = []
        planner = TaskPlanner(profile=profile, target_count=target_count, max_failures=2, min_hits=3, home=HOME,
                              home_radius_m=0.5, viewpoints=list(viewpoints), bridge_ends=(BRIDGE_ENTRY, BRIDGE_EXIT),
                              door_front=DOOR, standoff_m=0.4)
        self.runner = MissionRunner(
            machine=MissionMachine(timeouts), planner=planner, io=self.io, navigator=self.nav, arm=self.arm,
            gate=gate or SafetyGate(0.5, 2.0), start_pose=HOME, memory=memory, approach=approach,
            bridge=bridge, door=door, search=search, localize_settle_s=1.0,
            recovery_backup_mps=0.1, recovery_backup_s=1.0, recovery_turn_radps=0.3,
            release_backup_mps=0.1, release_backup_s=1.5, held_target_offset_m=held_offset,
            release_radius_m=release_radius, bridge_arm_pose=bridge_arm_pose, home_check_s=home_check[0],
            home_check_radius_m=home_check[1], home_check_max_retries=home_check[2], initial_scan_s=initial_scan,
            log=self.logs.append, **runner_kw,
        )
        self.t = 0.0

    def tick(self, sensors_ready=True, localized=True, lost=False, estop=False, dt=0.1):
        self.t += dt
        return self.runner.tick(self.t, sensors_ready, localized, lost, estop)

    def run_until(self, state, limit=200, **kw):
        for _ in range(limit):
            if self.tick(**kw) is state:
                return
        raise AssertionError(f"{limit} 次 tick 內沒有到 {state}；紀錄：{self.logs[-5:]}")

    def to_navigate(self):
        self.run_until(S.NAVIGATE)
        self.tick()  # 進入 NAVIGATE 後下一次 tick 送 go_to


class StartupTest(unittest.TestCase):
    """M05 驗收的流程：INIT → LOCALIZE → SELECT_TASK → NAVIGATE。"""

    def test_init_to_navigate_task2(self):
        h = Harness(MissionProfile.SIM_TASK2)
        self.assertIs(h.tick(sensors_ready=False), S.INIT)
        self.assertEqual(h.arm.calls, [])
        self.assertIs(h.tick(), S.LOCALIZE)
        self.assertEqual(h.arm.calls, ["move_to:HOME"])
        self.assertIs(h.tick(), S.LOCALIZE)
        self.assertEqual(h.nav.initial, [HOME])
        # localize_settle_s（1 s）內即使 localized 也不前進
        for _ in range(8):
            self.assertIs(h.tick(), S.LOCALIZE)
        h.run_until(S.SELECT_TASK)
        self.assertIs(h.tick(), S.NAVIGATE)
        h.tick()
        self.assertEqual(h.nav.goals, [BRIDGE_ENTRY])
        self.assertTrue(any("SELECT_TASK --TASK_SELECTED--> NAVIGATE，任務 BRIDGE" in m for m in h.logs))

    def test_localize_waits_for_localized(self):
        h = Harness(MissionProfile.SIM_TASK2)
        h.run_until(S.LOCALIZE)
        for _ in range(50):
            self.assertIs(h.tick(localized=False), S.LOCALIZE)

    def test_init_timeout_is_sensors_missing(self):
        h = Harness(MissionProfile.SIM_TASK2)
        h.run_until(S.DONE, limit=400, sensors_ready=False)
        self.assertTrue(any("SENSORS_MISSING" in m for m in h.logs))
        self.assertGreaterEqual(h.t, 30.0)
        self.assertEqual(h.io.stops, 0)
        h.tick()
        self.assertEqual(h.io.stops, 1)  # DONE 停車

    def test_arm_home_failure_ends(self):
        h = Harness(MissionProfile.SIM_TASK2)
        h.arm.move_ok = False
        self.assertIs(h.tick(), S.DONE)

    def test_localize_timeout_ends(self):
        h = Harness(MissionProfile.SIM_TASK2)
        h.run_until(S.DONE, limit=400, localized=False)
        self.assertEqual(h.nav.goals, [])


class EstopTest(unittest.TestCase):
    def test_estop_during_navigate_then_clear(self):
        h = Harness(MissionProfile.SIM_TASK2)
        h.to_navigate()
        self.assertIs(h.tick(estop=True), S.ESTOP)
        self.assertEqual(h.nav.cancels, 1)
        stops = h.io.stops
        self.assertIs(h.tick(estop=True), S.ESTOP)
        self.assertGreater(h.io.stops, stops)
        self.assertIs(h.tick(estop=False), S.RECOVERY)
        h.run_until(S.SELECT_TASK)
        # 急停不算失敗
        self.assertFalse(any("失敗" in m for m in h.logs))

    def test_clear_does_not_back_up(self):
        h = Harness(MissionProfile.SIM_TASK2)
        h.to_navigate()
        h.tick(estop=True)
        self.assertIs(h.tick(estop=False), S.RECOVERY)
        self.assertIs(h.tick(), S.SELECT_TASK)
        self.assertEqual(h.io.sent, [])  # 急停解除後不自動移動

    def test_no_velocity_while_nav2_still_running(self):
        """D05 負對照：cancel() 後 Nav2 還沒停（status 仍 RUNNING）時 RECOVERY 只送零速。"""
        h = Harness(MissionProfile.SIM_TASK2, timeouts={S.NAVIGATE: 1.0})
        h.to_navigate()
        h.nav.cancel = lambda: None   # 取消送出但 Nav2 還在跑
        h.run_until(S.RECOVERY)
        for _ in range(5):
            h.tick()
        self.assertEqual(h.io.sent, [])
        h.nav.result = BehaviorStatus.FAILED  # Nav2 停了
        h.tick()
        self.assertTrue(h.io.sent and h.io.sent[-1].v_mps == -0.1)

    def test_estop_before_localized_ends(self):
        for state in (S.INIT, S.LOCALIZE):
            h = Harness(MissionProfile.SIM_TASK2)
            if state is S.LOCALIZE:
                h.run_until(S.LOCALIZE)
            self.assertIs(h.tick(sensors_ready=False, estop=True), S.DONE)

    def test_done_stays_done(self):
        h = Harness(MissionProfile.SIM_TASK2)
        h.arm.move_ok = False
        h.tick()
        for _ in range(5):
            self.assertIs(h.tick(estop=True), S.DONE)


class RecoveryClearCostmapTest(unittest.TestCase):
    """RECOVERY 最後停車清除 costmap，等 recovery_clear_wait_s 讓它重新標好才 RECOVERED。"""

    def _nav_failed(self, **kw):
        h = Harness(MissionProfile.SIM_TASK2, **kw)
        h.to_navigate()
        h.nav.result = BehaviorStatus.FAILED
        self.assertIs(h.tick(), S.RECOVERY)
        return h

    def test_clears_once_after_backing_up_and_waits_stopped(self):
        h = self._nav_failed(recovery_clear_wait_s=1.5)
        while not getattr(h.nav, "clears", 0):
            self.assertIs(h.tick(), S.RECOVERY)
            self.assertLess(h.t, 10.0, "一直沒有清除")
        cleared_at, sent = h.t, len(h.io.sent)
        while h.tick() is S.RECOVERY:
            pass
        self.assertGreaterEqual(h.t - cleared_at, 1.5 - 1e-6)   # 等滿才回 SELECT_TASK
        self.assertLess(h.t - cleared_at, 1.75)
        self.assertEqual(h.nav.clears, 1)
        self.assertTrue(any(c.v_mps < 0 for c in h.io.sent[:sent]), "清除前要先退後")
        self.assertTrue(all(c.v_mps == 0 and c.w_radps == 0 for c in h.io.sent[sent:]), "等待時車不能動")

    def test_zero_wait_does_not_clear(self):
        h = self._nav_failed()
        h.run_until(S.SELECT_TASK)
        self.assertEqual(getattr(h.nav, "clears", 0), 0)

    def test_failed_clear_is_logged_and_does_not_block(self):
        h = self._nav_failed(recovery_clear_wait_s=1.5)
        h.nav.clear_ok = False
        h.run_until(S.SELECT_TASK)
        self.assertEqual(h.nav.clears, 1)
        self.assertTrue(any("costmap 沒有清除" in m for m in h.logs), h.logs)

    def test_lost_localization_clears_only_after_converged(self):
        h = Harness(MissionProfile.SIM_TASK2, recovery_clear_wait_s=1.5)
        h.to_navigate()
        self.assertIs(h.tick(lost=True, localized=False), S.RECOVERY)
        for _ in range(10):
            self.assertIs(h.tick(localized=False), S.RECOVERY)
        self.assertEqual(getattr(h.nav, "clears", 0), 0)
        self.assertIs(h.tick(), S.RECOVERY)
        self.assertEqual(h.nav.clears, 1)
        # 清除後共變異數又變大也不重新轉、不重清
        sent = len(h.io.sent)
        h.run_until(S.SELECT_TASK, localized=False)
        self.assertEqual(h.nav.clears, 1)
        self.assertTrue(all(c.w_radps == 0 for c in h.io.sent[sent:]))

    def test_estop_release_neither_moves_nor_clears(self):
        h = Harness(MissionProfile.SIM_TASK2, recovery_clear_wait_s=1.5)
        h.to_navigate()
        self.assertIs(h.tick(estop=True), S.ESTOP)
        self.assertIs(h.tick(), S.RECOVERY)
        self.assertIs(h.tick(), S.SELECT_TASK)
        self.assertEqual(getattr(h.nav, "clears", 0), 0)

    def test_estop_while_waiting_then_next_recovery_clears_again(self):
        h = self._nav_failed(recovery_clear_wait_s=1.5)
        while not getattr(h.nav, "clears", 0):
            h.tick()
        self.assertIs(h.tick(estop=True), S.ESTOP)
        h.run_until(S.NAVIGATE)
        h.tick()
        h.nav.result = BehaviorStatus.FAILED
        h.run_until(S.RECOVERY)
        h.run_until(S.SELECT_TASK)
        self.assertEqual(h.nav.clears, 2)

    def test_wait_must_leave_room_before_timeout(self):
        for bad in (-0.1, math.nan, math.inf, 1000.0):
            with self.assertRaises(ValueError):
                Harness(MissionProfile.SIM_TASK2, recovery_clear_wait_s=bad)


class NavigateTest(unittest.TestCase):
    def _returning_home(self, **kw):
        """BRIDGE 失敗 2 次後停用 → 正在 RETURN_HOME 的 NAVIGATE。"""
        h = Harness(MissionProfile.SIM_TASK2, **kw)
        for _ in range(2):
            h.to_navigate()
            h.nav.result = BehaviorStatus.FAILED
            h.tick()
        h.to_navigate()
        self.assertEqual(h.nav.goals[-1], HOME)
        return h

    def test_return_home_done_once_inside_radius(self):
        # 2026-12-19 任務二錄影：車已在起始區，但牆角轉不到 home 的朝向，Nav2 一直不回報抵達
        h = self._returning_home(return_radius_m=0.25)
        cancels = h.nav.cancels
        h.io.pose = Pose2D(0.0, -0.26, 1.0)      # 還在半徑外：繼續導航
        self.assertIs(h.tick(), S.NAVIGATE)
        self.assertEqual(h.nav.cancels, cancels)
        h.io.pose = Pose2D(0.0, -0.24, 1.0)      # 半徑內、朝向差 1 rad、Nav2 仍 RUNNING
        self.assertIs(h.tick(), S.DONE)
        self.assertEqual(h.nav.cancels, cancels + 1)
        self.assertTrue(any("ARRIVED_HOME" in m and "已在起始區內" in m for m in h.logs), h.logs[-2:])

    def test_return_home_without_radius_waits_for_nav2(self):
        # 負對照：return_radius_m 0（預設、實車）照舊等 Nav2 抵達
        h = self._returning_home()
        h.io.pose = Pose2D(0.0, -0.1, 1.0)
        self.assertIs(h.tick(), S.NAVIGATE)
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.DONE)

    def test_return_radius_only_applies_to_return_home(self):
        # 負對照：去橋入口途中經過 home 旁邊，不能當成抵達
        h = Harness(MissionProfile.SIM_TASK2, return_radius_m=0.25)
        h.to_navigate()
        self.assertNotEqual(h.nav.goals[-1], HOME)
        h.io.pose = Pose2D(0.0, 0.1, 0.0)
        self.assertIs(h.tick(), S.NAVIGATE)

    def test_return_radius_must_be_finite_and_non_negative(self):
        for bad in (-0.1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                Harness(MissionProfile.SIM_TASK2, return_radius_m=bad)

    def test_nav_failed_counts_and_disables_after_max(self):
        h = Harness(MissionProfile.SIM_TASK2)
        for _ in range(2):
            h.to_navigate()
            h.nav.result = BehaviorStatus.FAILED
            self.assertIs(h.tick(), S.RECOVERY)
        h.run_until(S.SELECT_TASK)
        # BRIDGE 失敗 2 次後停用；不在起始區 → RETURN_HOME
        h.tick()
        h.tick()
        self.assertEqual(h.nav.goals[-1], HOME)
        self.assertTrue(any("BRIDGE 失敗 2 次" in m for m in h.logs))

    def test_navigate_timeout_cancels_and_counts(self):
        h = Harness(MissionProfile.SIM_TASK2, timeouts={S.NAVIGATE: 1.0})
        h.to_navigate()
        h.run_until(S.RECOVERY)
        self.assertEqual(h.nav.cancels, 1)
        self.assertTrue(any("BRIDGE 失敗 1 次（STEP_TIMEOUT）" in m for m in h.logs))

    def test_recovery_backs_up_then_returns(self):
        h = Harness(MissionProfile.SIM_TASK2)
        h.to_navigate()
        h.nav.result = BehaviorStatus.FAILED
        h.tick()
        h.run_until(S.SELECT_TASK)
        backs = [c for c in h.io.sent if c.v_mps < 0]
        self.assertGreaterEqual(len(backs), 9)
        self.assertTrue(all(c.v_mps == -0.1 for c in backs))

    def test_localization_lost_turns_until_localized(self):
        h = Harness(MissionProfile.SIM_TASK2)
        h.to_navigate()
        self.assertIs(h.tick(lost=True, localized=False), S.RECOVERY)
        for _ in range(20):
            self.assertIs(h.tick(localized=False), S.RECOVERY)
        self.assertTrue(all(c.w_radps == 0.3 and c.v_mps == 0 for c in h.io.sent))
        self.assertIs(h.tick(localized=True), S.SELECT_TASK)
        self.assertFalse(any("失敗" in m for m in h.logs))  # 失去定位不算任務失敗

    def test_search_arrival_and_failure_mark_visited(self):
        h = Harness(MissionProfile.SIM_TASK1, memory=FakeMemory(), approach=FakeBehavior(BehaviorStatus.RUNNING))
        h.to_navigate()
        self.assertEqual(h.nav.goals, [VIEWPOINTS[0]])
        h.nav.result = BehaviorStatus.FAILED
        h.tick()
        h.run_until(S.NAVIGATE)
        h.tick()
        self.assertEqual(h.nav.goals[-1], VIEWPOINTS[1])  # 去不了的視點算去過
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.SELECT_TASK)
        h.tick()
        h.tick()
        self.assertEqual(h.nav.goals[-1], HOME)  # 視點都去過、沒有目標 → RETURN_HOME
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.DONE)


class FakeSearch:
    """CoverageSearch 的假物件：依序給 goals 裡的點；元素是例外時丟出。"""

    def __init__(self, *goals):
        self.goals = list(goals)
        self.done_goals, self.failed, self.queries = [], [], []

    def next_goal(self, pose, path_length):
        self.queries.append(pose)
        item = self.goals.pop(0) if self.goals else None
        if isinstance(item, Pose2D):
            self.lengths = getattr(self, "lengths", []) + [path_length(item)]
        if isinstance(item, Exception):
            raise item
        return item

    def done(self, goal):
        self.done_goals.append(goal)

    def fail(self, goal, car_stuck, max_retries):
        self.failed.append((goal, car_stuck, max_retries))
        return False


class CoverageSearchTest(unittest.TestCase):
    """S23：任務一 SEARCH 改用覆蓋搜尋的點，視點是備案。"""

    G1, G2 = Pose2D(1.0, 1.0, 0.5), Pose2D(-1.0, 2.0, 1.0)

    def harness(self, search, viewpoints=VIEWPOINTS):
        return Harness(MissionProfile.SIM_TASK1, memory=FakeMemory(), approach=FakeBehavior(BehaviorStatus.RUNNING),
                       search=search, viewpoints=viewpoints)

    def test_path_length_comes_from_navigator(self):
        search = FakeSearch(self.G1)
        h = self.harness(search)
        h.to_navigate()
        self.assertEqual(h.nav.path_queries, [self.G1])
        self.assertAlmostEqual(search.lengths[0], math.hypot(2.0, 1.0))

    def test_transient_error_without_viewpoints_waits_instead_of_finishing(self):
        # 負對照：覆蓋搜尋暫時給不出（地圖或相機還沒到）不能當成看完了；沒有視點時留在 SELECT_TASK 再問
        search = FakeSearch(RuntimeError("還沒有相機位姿"), RuntimeError("還沒有相機位姿"), self.G1)
        h = self.harness(search, viewpoints=[])
        h.run_until(S.SELECT_TASK)
        self.assertIs(h.tick(), S.SELECT_TASK)
        self.assertIs(h.tick(), S.SELECT_TASK)
        self.assertEqual(h.nav.goals, [])
        self.assertIs(h.tick(), S.NAVIGATE)
        h.tick()
        self.assertEqual(h.nav.goals, [self.G1])

    def test_coverage_done_without_viewpoints_returns_home(self):
        # 對照：next_goal 回 None（真的看完了）就收尾
        h = self.harness(FakeSearch(None), viewpoints=[])
        h.to_navigate()
        self.assertEqual(h.nav.goals, [HOME])

    def test_coverage_failures_do_not_disable_search(self):
        goals = [Pose2D(float(i), 1.0, 0.0) for i in range(4)]
        search = FakeSearch(*goals)
        h = self.harness(search)
        for goal in goals[:3]:
            h.run_until(S.NAVIGATE)
            h.tick()
            self.assertEqual(h.nav.goals[-1], goal)
            h.nav.result = BehaviorStatus.FAILED
            self.assertIs(h.tick(), S.RECOVERY)
        h.run_until(S.NAVIGATE)
        h.tick()
        self.assertEqual(h.nav.goals[-1], goals[3])   # 3 個覆蓋點失敗後仍在搜尋
        self.assertFalse(any("SEARCH 失敗" in m for m in h.logs))

    def test_arrival_marks_done_and_asks_again(self):
        search = FakeSearch(self.G1, self.G2)
        h = self.harness(search)
        h.to_navigate()
        self.assertEqual(h.nav.goals, [self.G1])
        self.assertEqual(search.queries, [FAR])
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.SELECT_TASK)
        self.assertEqual(search.done_goals, [self.G1])
        h.tick()
        h.tick()
        self.assertEqual(h.nav.goals[-1], self.G2)

    def test_failure_drops_goal(self):
        search = FakeSearch(self.G1, self.G2)
        h = self.harness(search)
        h.to_navigate()
        h.nav.result = BehaviorStatus.FAILED
        self.assertIs(h.tick(), S.RECOVERY)
        self.assertEqual(search.failed, [(self.G1, False, 0)])
        self.assertEqual(search.done_goals, [])
        h.run_until(S.NAVIGATE)
        h.tick()
        self.assertEqual(h.nav.goals[-1], self.G2)

    def test_no_goal_or_error_falls_back_to_viewpoints(self):
        for item in (None, RuntimeError("還沒有地圖")):
            search = FakeSearch(item)
            h = self.harness(search)
            h.to_navigate()
            self.assertEqual(h.nav.goals, [VIEWPOINTS[0]])
            # 視點抵達照舊記成去過，不呼叫 CoverageSearch.done
            h.nav.result = BehaviorStatus.SUCCEEDED
            h.tick()
            self.assertEqual(search.done_goals, [])
            h.tick()
            h.tick()
            self.assertEqual(h.nav.goals[-1], VIEWPOINTS[1])

    def test_target_found_does_not_query_or_finish_search(self):
        memory = FakeMemory()
        search = FakeSearch(self.G1)
        h = Harness(MissionProfile.SIM_TASK1, memory=memory, approach=FakeBehavior(BehaviorStatus.RUNNING),
                    search=search)
        h.to_navigate()
        memory._targets[7] = target(7, 4.0, 0.0)
        self.assertIs(h.tick(), S.SELECT_TASK)
        self.assertEqual(len(search.queries), 1)   # 搜尋途中判斷改夾不查覆蓋搜尋
        self.assertEqual((search.done_goals, search.failed), ([], []))


class TargetFoundTest(unittest.TestCase):
    """S23：搜尋途中看到目標就改去夾，不必先到視點。"""

    def setUp(self):
        self.memory = FakeMemory()
        self.h = Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=FakeBehavior(BehaviorStatus.RUNNING))
        self.h.to_navigate()
        self.assertEqual(self.h.nav.goals, [VIEWPOINTS[0]])

    def see(self, tid, x, y, hits):
        t = target(tid, x, y)
        t.hits = hits
        self.memory._targets[tid] = t

    def test_confirmed_target_cancels_search_and_goes_to_grasp(self):
        h = self.h
        for _ in range(5):
            self.assertIs(h.tick(), S.NAVIGATE)
        self.see(7, 4.0, 0.0, hits=3)
        self.assertIs(h.tick(), S.SELECT_TASK)
        self.assertEqual(h.nav.cancels, 1)
        self.assertTrue(any("NAVIGATE --TARGET_FOUND--> SELECT_TASK" in m for m in h.logs))
        self.assertFalse(any("失敗" in m for m in h.logs))  # 不算 SEARCH 失敗
        self.assertIs(h.tick(), S.NAVIGATE)
        h.tick()
        self.assertEqual(h.nav.goals[-1], Pose2D(3.6, 0.0, 0.0))  # 目標前 standoff_m 的停靠點
        self.assertIs(h.tick(), S.NAVIGATE)  # 已經是 GRASP_TARGET：不會再送 TARGET_FOUND

    def test_unconfirmed_target_keeps_searching(self):
        # 負對照：hits < min_hits（3）不轉去夾，繼續往視點走
        h = self.h
        self.see(7, 4.0, 0.0, hits=2)
        for _ in range(20):
            self.assertIs(h.tick(), S.NAVIGATE)
        self.assertEqual(h.nav.cancels, 0)
        self.assertEqual(h.nav.goals, [VIEWPOINTS[0]])

    def test_viewpoint_is_not_marked_visited(self):
        h = self.h
        self.see(7, 4.0, 0.0, hits=3)
        self.assertIs(h.tick(), S.SELECT_TASK)
        # 回 SELECT_TASK 前目標不見了（例如被對手拿走）：回到同一個視點繼續搜尋
        self.memory.mark(7, TargetStatus.GONE)
        self.assertIs(h.tick(), S.NAVIGATE)
        h.tick()
        self.assertEqual(h.nav.goals[-1], VIEWPOINTS[0])

    def test_unreachable_nav_failures_do_not_disable_grasp(self):
        # 負對照（S23 2026-12-19 Unity）：兩個目標去停靠點都導航失敗，記成到不了但不算 GRASP_TARGET 失敗，
        # 之後看到的新目標仍要去夾（原本兩次就停用，其他熊貓都不能夾）
        h = self.h
        self.see(7, 4.0, 0.0, hits=3)
        self.see(8, 3.0, 3.0, hits=3)
        self.assertIs(h.tick(), S.SELECT_TASK)
        for _ in range(2):  # 去停靠點導航失敗 2 次
            h.run_until(S.NAVIGATE)
            h.tick()
            h.nav.result = BehaviorStatus.FAILED
            self.assertIs(h.tick(), S.RECOVERY)
            h.run_until(S.SELECT_TASK)
        self.see(9, 5.0, -2.0, hits=3)
        h.run_until(S.NAVIGATE)
        h.tick()
        self.assertFalse(any("GRASP_TARGET 失敗" in m for m in h.logs))
        goal = h.nav.goals[-1]
        self.assertAlmostEqual(math.hypot(goal.x - 5.0, goal.y + 2.0), 0.4)

    def test_grasp_disabled_keeps_searching(self):
        # 負對照：GRASP_TARGET 已因真正的抓取失敗達 max_failures（2）次停用，搜尋途中看到目標也不轉去夾
        h = self.h
        h.runner._failures[TaskType.GRASP_TARGET] = 2   # 等同 GRASP_FAILED 兩次（Task1Test 測過計數本身）
        self.see(9, 5.0, -2.0, hits=3)
        h.run_until(S.NAVIGATE)
        h.tick()
        self.assertEqual(h.nav.goals[-1], VIEWPOINTS[0])
        cancels = h.nav.cancels
        for _ in range(20):
            self.assertIs(h.tick(), S.NAVIGATE)
        self.assertEqual(h.nav.cancels, cancels)

    def test_arrival_wins_over_target_found(self):
        # 同一次 tick 抵達視點又看到目標：照抵達處理（視點記成去過），下一步一樣會去夾
        h = self.h
        self.see(7, 4.0, 0.0, hits=3)
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.SELECT_TASK)
        self.assertTrue(any("ARRIVED_VIEWPOINT" in m for m in h.logs))
        self.assertEqual(h.nav.cancels, 0)


class Task1Test(unittest.TestCase):
    def setUp(self):
        self.memory = FakeMemory([target(7, 4.0, 0.0), target(8, 9.0, 9.0)])
        self.approach = FakeBehavior(BehaviorStatus.RUNNING, BehaviorStatus.RUNNING, BehaviorStatus.SUCCEEDED,
                                     cmd=Command(v_mps=3.0))
        self.h = Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=self.approach)

    def grasp(self):
        h = self.h
        h.to_navigate()
        self.assertAlmostEqual(h.nav.goals[-1].x, 3.6)  # 停靠點在目標前 0.4 m
        self.assertNotIn(Pose2D(4.0, 0.0, 0.0), h.runner.target_cloud())  # 目前目標不放進點雲
        self.assertIn(Pose2D(9.0, 9.0, 0.0), h.runner.target_cloud())
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.APPROACH_TARGET)
        h.run_until(S.GRASP)
        self.assertEqual(self.approach.resets, [(Pose2D(4.0, 0.0, 0.0),)])
        self.assertTrue(h.io.sent and all(c.v_mps == 0.5 for c in h.io.sent))  # 經 SafetyGate 夾限

    def test_grasp_deliver_release(self):
        h = self.h
        self.grasp()
        self.assertIs(h.tick(), S.SELECT_TASK)
        self.assertIs(self.memory.status_of(7), TargetStatus.TAKEN)
        h.tick()
        h.tick()
        self.assertEqual(h.nav.goals[-1], HOME)  # DELIVER_TARGET
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.RELEASE)
        h.run_until(S.SELECT_TASK)
        self.assertIs(self.memory.status_of(7), TargetStatus.DELIVERED)
        self.assertIn("release", h.arm.calls)
        self.assertTrue(any(c.v_mps == -0.1 for c in h.io.sent))
        self.assertIn(Pose2D(4.0, 0.0, 0.0), h.runner.target_cloud())  # 已送回的仍放進點雲
        # 送回 1 個（target_count）而且不在起始區 → RETURN_HOME → DONE
        h.tick()
        h.tick()
        self.assertEqual(h.nav.goals[-1], HOME)
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.DONE)

    def test_delivery_releases_once_held_target_is_in_home(self):
        # 組員 A 2026-12-20：罐子進起始區就放下，朝向不重要。罐子＝車位姿往前 held_target_offset_m
        h = Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=self.approach, held_offset=0.36)
        self.h = h
        self.grasp()
        h.tick()
        h.tick()
        h.tick()
        self.assertEqual(h.nav.goals[-1], HOME)  # DELIVER_TARGET
        h.io.pose = Pose2D(0.8, 0.0, math.pi)    # 罐子在 (0.44, 0)：在 home_radius_m 0.5 內但 > release_radius_m 0.3，繼續導航
        self.assertIs(h.tick(), S.NAVIGATE)
        h.io.pose = Pose2D(0.62, 0.0, math.pi)   # 罐子在 (0.26, 0)：≤ 0.3 → 取消導航、放下，不等 Nav2 SUCCEEDED
        self.assertIs(h.tick(), S.RELEASE)
        self.assertEqual(h.nav.cancels, 1)
        self.assertTrue(any("已在起始區內" in m for m in h.logs), h.logs[-2:])
        h.run_until(S.SELECT_TASK)
        self.assertIs(self.memory.status_of(7), TargetStatus.DELIVERED)

    def test_delivery_without_offset_waits_for_nav2(self):
        # 負對照：held_target_offset_m 0（停用，模擬預設）時車在 home 旁也照舊等 Nav2 抵達
        h = self.h
        self.grasp()
        h.tick()
        h.tick()
        h.tick()
        h.io.pose = Pose2D(0.1, 0.0, 0.0)
        self.assertIs(h.tick(), S.NAVIGATE)
        self.assertIsNone(h.runner.held_target_position())
        self.assertEqual(h.nav.cancels, 0)

    def test_held_target_position(self):
        h = Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=self.approach, held_offset=0.36,
                    pose=Pose2D(1.0, 2.0, math.pi / 2))
        self.assertIsNone(h.runner.held_target_position())   # 沒夾著
        h.arm.is_holding = True
        p = h.runner.held_target_position()
        self.assertAlmostEqual(p.x, 1.0)
        self.assertAlmostEqual(p.y, 2.36)

    def test_negative_held_offset_raises(self):
        with self.assertRaises(ValueError):
            Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=self.approach, held_offset=-0.1)
        with self.assertRaises(ValueError):
            Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=self.approach, release_radius=-0.1)

    def test_slow_grasp_does_not_time_out_next_step(self):
        # grasp() 卡住 12 s（Unity 手臂每個指令約 5 s）：下一次 tick 的時間跳了 12 s，SELECT_TASK（逾時 5 s）不能因此逾時
        h = self.h
        self.grasp()
        self.assertIs(h.tick(), S.SELECT_TASK)
        self.assertIsNot(h.tick(dt=12.0), S.RECOVERY)
        self.assertFalse(any("STEP_TIMEOUT" in m for m in h.logs), h.logs[-3:])

    def test_dropped_during_delivery(self):
        h = self.h
        self.grasp()
        h.tick()
        h.tick()
        h.tick()
        h.arm.is_holding = False
        self.assertIs(h.tick(), S.RECOVERY)
        self.assertEqual(h.nav.cancels, 1)
        self.assertIs(self.memory.status_of(7), TargetStatus.GONE)
        self.assertTrue(any("DELIVER_TARGET 失敗 1 次（TARGET_DROPPED）" in m for m in h.logs))

    def test_grasp_failed_opens_and_counts(self):
        h = self.h
        h.arm.grasp_ok = False
        self.grasp()
        self.assertIs(h.tick(), S.RECOVERY)
        h.tick()
        self.assertEqual(h.arm.calls[-1], "move_to:HOME")
        self.assertIs(self.memory.status_of(7), TargetStatus.SEEN)
        self.assertTrue(any("GRASP_TARGET 失敗 1 次" in m for m in h.logs))

    def test_target_lost_not_counted_and_gone(self):
        self.approach.script = [BehaviorStatus.FAILED]
        h = self.h
        h.to_navigate()
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.tick()
        self.assertIs(h.tick(), S.RECOVERY)
        self.assertIs(self.memory.status_of(7), TargetStatus.GONE)
        self.assertFalse(any("失敗" in m and "次" in m for m in h.logs))
        self.assertEqual(h.io.sent, [])  # 失敗的那一步不送速度

    def test_task1_requires_memory_and_approach(self):
        with self.assertRaises(ValueError):
            Harness(MissionProfile.SIM_TASK1, approach=self.approach)
        with self.assertRaises(ValueError):
            Harness(MissionProfile.SIM_TASK1, memory=self.memory)

    def test_release_failure_goes_to_recovery_at_once(self):
        h = self.h
        self.grasp()
        h.tick()
        h.tick()
        h.tick()
        h.arm.release_ok = False
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.RELEASE)
        self.assertIs(h.tick(), S.RECOVERY)
        self.assertIs(self.memory.status_of(7), TargetStatus.TAKEN)  # 沒放下就不算送回
        self.assertTrue(any("DELIVER_TARGET 失敗 1 次" in m for m in h.logs))


class StandoffTest(unittest.TestCase):
    """停靠點規劃不到：換角度；全部不到就換目標、不算失敗（2026-12-17 Unity 任務一）。

    FakeIO 的車在 FAR (3, 0)；目標 7 在 (4, 0)，原停靠點 (3.6, 0)；目標 8 在 (3, 3)。
    """

    def setUp(self):
        self.memory = FakeMemory([target(7, 4.0, 0.0), target(8, 3.0, 3.0)])
        self.h = Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=FakeBehavior(BehaviorStatus.RUNNING))

    def test_reachable_standoff_unchanged(self):
        # 對照：原停靠點規劃得到就照用，只問一次
        h = self.h
        h.to_navigate()
        self.assertEqual(h.nav.goals, [Pose2D(3.6, 0.0, 0.0)])
        self.assertEqual(h.nav.path_queries, [Pose2D(3.6, 0.0, 0.0)])

    def test_blocked_standoff_tries_other_angle(self):
        # 目標西側（x < 4）都規劃不到：±10°…±80° 還在西側，+90° 是目標正南 (4, -0.4)、車頭朝北
        h = self.h
        h.nav.blocked = lambda g: g.x < 4.0 - 1e-6
        h.to_navigate()
        goal = h.nav.goals[-1]
        self.assertAlmostEqual(goal.x, 4.0)
        self.assertAlmostEqual(goal.y, -0.4)
        self.assertAlmostEqual(goal.yaw, math.pi / 2)
        self.assertEqual(len(h.nav.path_queries), 18)   # 原點、±10°…±80°（16 個）、+90°
        self.assertFalse(any("失敗" in m for m in h.logs))

    def test_narrow_gap_between_old_45_degree_steps_is_found(self):
        # 2026-12-20 實車角落：只有偏離原方向 15–25° 的停靠點放得下車身；每 45° 試會跳過，每 10° 試到 +20°
        h = self.h
        def offset_deg(g):
            return math.degrees(math.atan2(0.0 - g.y, 4.0 - g.x))   # 停靠點看目標的方向；原方向是 0°
        h.nav.blocked = lambda g: not 15.0 <= offset_deg(g) <= 25.0
        h.to_navigate()
        goal = h.nav.goals[-1]
        self.assertAlmostEqual(offset_deg(goal), 20.0)
        self.assertAlmostEqual(math.hypot(goal.x - 4.0, goal.y), 0.4)
        self.assertAlmostEqual(goal.yaw, math.radians(20.0))
        self.assertFalse(any("到不了" in m for m in h.logs))

    def test_gap_narrower_than_step_is_not_found(self):
        # 負對照：可行範圍 12–18° 落在兩個 10° 點之間，找不到 → 記成到不了，改夾目標 8
        h = self.h
        h.nav.blocked = lambda g: not (12.0 <= math.degrees(math.atan2(0.0 - g.y, 4.0 - g.x)) <= 18.0
                                       or math.hypot(g.x - 4.0, g.y) > 1.0)
        h.to_navigate()
        self.assertTrue(any("目標 7" in m and "到不了" in m for m in h.logs))
        self.assertAlmostEqual(math.hypot(h.nav.goals[-1].x - 3.0, h.nav.goals[-1].y - 3.0), 0.4)

    def test_all_blocked_switches_target_without_counting(self):
        # 目標 7 周圍 1 m 內都規劃不到：記成到不了，改夾目標 8，不算 GRASP_TARGET 失敗
        h = self.h
        h.nav.blocked = lambda g: math.hypot(g.x - 4.0, g.y) < 1.0
        h.to_navigate()
        goal = h.nav.goals[-1]
        self.assertAlmostEqual(math.hypot(goal.x - 3.0, goal.y - 3.0), 0.4)
        self.assertTrue(any("目標 7" in m and "到不了" in m for m in h.logs))
        self.assertFalse(any("失敗" in m for m in h.logs))
        self.assertIs(h.runner._find_target(7).status, TargetStatus.SEEN)   # 記憶裡的狀態不動

    def test_all_targets_blocked_goes_searching(self):
        # 兩個目標都到不了：不卡在 SELECT_TASK，去搜尋視點
        h = self.h
        h.nav.blocked = lambda g: math.hypot(g.x - 4.0, g.y) < 1.0 or math.hypot(g.x - 3.0, g.y - 3.0) < 1.0
        h.to_navigate()
        self.assertEqual(h.nav.goals, [VIEWPOINTS[0]])

    def test_new_target_at_unreachable_spot_is_skipped(self):
        # TargetMemory 在同一處重新建立的目標（新 id、偏 0.2 m）也不再去
        h = self.h
        h.nav.blocked = lambda g: math.hypot(g.x - 4.0, g.y) < 1.0
        h.to_navigate()
        del self.memory._targets[8]
        self.memory._targets[9] = target(9, 4.2, 0.0)
        h.nav.result = BehaviorStatus.FAILED   # 去目標 8 的導航失敗，回 SELECT_TASK
        h.run_until(S.SELECT_TASK)
        h.tick()
        h.tick()
        self.assertEqual(h.nav.goals[-1], VIEWPOINTS[0])

    def test_nav_failed_switches_target_without_counting(self):
        # 停靠點規劃得到但導航失敗：記成到不了、下一次改去另一個目標，不算 GRASP_TARGET 失敗（2026-12-19）
        h = self.h
        h.to_navigate()
        self.assertEqual(h.nav.goals[-1], Pose2D(3.6, 0.0, 0.0))
        h.nav.result = BehaviorStatus.FAILED
        self.assertIs(h.tick(), S.RECOVERY)
        self.assertFalse(any("GRASP_TARGET 失敗" in m for m in h.logs))
        self.assertTrue(any("目標 7" in m and "先跳過" in m for m in h.logs))
        self.assertFalse(any("目標 7" in m and "記成到不了（" in m for m in h.logs))
        h.run_until(S.NAVIGATE)
        h.tick()
        goal = h.nav.goals[-1]
        self.assertAlmostEqual(math.hypot(goal.x - 3.0, goal.y - 3.0), 0.4)


    def test_approach_timeout_switches_target(self):
        # 到了停靠點但 APPROACH_TARGET 逾時：記成到不了、下一次改去另一個目標（不再回同一處），不算失敗
        h = Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=FakeBehavior(BehaviorStatus.RUNNING),
                    timeouts={S.APPROACH_TARGET: 1.0})
        h.to_navigate()
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.APPROACH_TARGET)
        h.run_until(S.RECOVERY)
        self.assertFalse(any("GRASP_TARGET 失敗" in m for m in h.logs))
        h.run_until(S.NAVIGATE)
        h.tick()
        goal = h.nav.goals[-1]
        self.assertAlmostEqual(math.hypot(goal.x - 3.0, goal.y - 3.0), 0.4)

    def _nav_fail_once(self, h):
        """在 NAVIGATE 讓導航失敗一次，回到 SELECT_TASK 後的下一個 NAVIGATE 目標。"""
        h.nav.result = BehaviorStatus.FAILED
        self.assertIs(h.tick(), S.RECOVERY)
        h.nav.result = BehaviorStatus.RUNNING
        h.run_until(S.NAVIGATE)
        h.tick()
        return h.nav.goals[-1]

    def test_nav_failed_only_target_is_chosen_again(self):
        # 負對照（#62 A 的審查）：只剩一個目標，導航失敗一次後仍要再去（實車可能只有一個罐子），也不算失敗
        memory = FakeMemory([target(7, 4.0, 0.0)])
        h = Harness(MissionProfile.SIM_TASK1, memory=memory, approach=FakeBehavior(BehaviorStatus.RUNNING))
        h.to_navigate()
        goal = self._nav_fail_once(h)
        self.assertAlmostEqual(math.hypot(goal.x - 4.0, goal.y), 0.4)
        self.assertFalse(any("GRASP_TARGET 失敗" in m for m in h.logs))

    def test_nav_failed_twice_same_spot_is_unreachable(self):
        # 同一位置導航失敗第 2 次才永久記成到不了：只剩它也不再去，改去搜尋；兩次都不算 GRASP_TARGET 失敗
        memory = FakeMemory([target(7, 4.0, 0.0)])
        h = Harness(MissionProfile.SIM_TASK1, memory=memory, approach=FakeBehavior(BehaviorStatus.RUNNING))
        h.to_navigate()
        self._nav_fail_once(h)
        goal = self._nav_fail_once(h)
        self.assertEqual(goal, VIEWPOINTS[0])
        self.assertTrue(any("目標 7" in m and "記成到不了（" in m for m in h.logs))
        self.assertFalse(any("GRASP_TARGET 失敗" in m for m in h.logs))

    def _lose_target_7(self, memory, **kw):
        """去目標 7、到停靠點後 TargetApproach 失敗（TARGET_LOST），停在 RECOVERY 的 Harness。"""
        h = Harness(MissionProfile.SIM_TASK1, memory=memory, approach=FakeBehavior(BehaviorStatus.FAILED), **kw)
        h.to_navigate()
        self.assertEqual(h.nav.goals[-1], Pose2D(3.6, 0.0, 0.0))
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.tick()
        self.assertIs(h.tick(), S.RECOVERY)
        self.assertIs(memory.status_of(7), TargetStatus.GONE)
        return h

    def test_target_lost_skipped_while_other_target(self):
        # TARGET_LOST（不算失敗、目標標成 GONE）：同處重建的新目標暫時跳過，先去另一個目標
        h = self._lose_target_7(self.memory)
        self.memory._targets[9] = target(9, 4.1, 0.0)
        h.run_until(S.NAVIGATE)
        h.tick()
        goal = h.nav.goals[-1]
        self.assertAlmostEqual(math.hypot(goal.x - 3.0, goal.y - 3.0), 0.4)
        self.assertFalse(any("失敗" in m and "次" in m for m in h.logs))
        self.assertFalse(any("到不了" in m for m in h.logs))

    def test_target_lost_only_target_is_chosen_again(self):
        # 負對照（#62 A 的審查）：只剩一個目標而且跟丟過一次，同處重建後仍要再去夾（實車可能只有一個罐子）
        memory = FakeMemory([target(7, 4.0, 0.0)])
        h = self._lose_target_7(memory)
        memory._targets[9] = target(9, 4.1, 0.0)
        h.run_until(S.NAVIGATE)
        h.tick()
        goal = h.nav.goals[-1]
        self.assertAlmostEqual(math.hypot(goal.x - 4.1, goal.y), 0.4)
        self.assertNotEqual(goal, VIEWPOINTS[0])

    def test_target_lost_skip_expires(self):
        # 跳過有期限：SKIP_LOST_S 之後，就算還有別的目標，也重新允許選回原處（車在 FAR，原處較近）
        # SELECT_TASK 的逾時放寬，時間跳過去時才不會先 STEP_TIMEOUT
        h = self._lose_target_7(self.memory, timeouts={S.SELECT_TASK: 1000.0})
        self.memory._targets[9] = target(9, 4.1, 0.0)
        h.run_until(S.SELECT_TASK)
        h.t += SKIP_LOST_S + 1.0
        h.tick()
        h.tick()
        goal = h.nav.goals[-1]
        self.assertAlmostEqual(math.hypot(goal.x - 4.1, goal.y), 0.4)


class BridgeDoorTest(unittest.TestCase):
    def test_bridge_done_relocalizes_at_exit_then_returns_home(self):
        bridge = FakeBehavior(BehaviorStatus.RUNNING, BehaviorStatus.SUCCEEDED)
        h = Harness(MissionProfile.SIM_TASK2, bridge=bridge)
        h.to_navigate()
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.CROSS_BRIDGE)
        h.run_until(S.LOCALIZE)
        self.assertEqual(bridge.resets, [(BRIDGE_ENTRY, BRIDGE_EXIT)])
        h.tick()
        self.assertEqual(h.nav.initial, [HOME, BRIDGE_EXIT])
        h.run_until(S.NAVIGATE)
        h.tick()
        self.assertEqual(h.nav.goals[-1], HOME)  # 過完橋不再選 BRIDGE

    def test_bridge_arm_lifted_before_and_restored_after(self):
        bridge = FakeBehavior(BehaviorStatus.RUNNING, BehaviorStatus.SUCCEEDED)
        h = Harness(MissionProfile.SIM_TASK2, bridge=bridge, bridge_arm_pose="BRIDGE")
        h.to_navigate()
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.tick()
        h.run_until(S.LOCALIZE)
        calls = h.arm.calls
        self.assertEqual(calls[calls.index("move_to:BRIDGE") + 1:], ["move_to:HOME"])
        self.assertEqual(calls.count("move_to:BRIDGE"), 1)

    def test_bridge_arm_failure_refuses_to_cross(self):
        bridge = FakeBehavior(BehaviorStatus.RUNNING, BehaviorStatus.SUCCEEDED)
        h = Harness(MissionProfile.SIM_TASK2, bridge=bridge, bridge_arm_pose="BRIDGE")
        h.to_navigate()
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.tick()
        h.arm.move_ok = False
        h.run_until(S.RECOVERY)
        self.assertEqual(bridge.resets, [])
        self.assertNotIn("move_to:HOME", h.arm.calls[h.arm.calls.index("move_to:BRIDGE"):])

    def test_no_bridge_arm_pose_leaves_arm_alone(self):
        bridge = FakeBehavior(BehaviorStatus.SUCCEEDED)
        h = Harness(MissionProfile.SIM_TASK2, bridge=bridge)
        h.to_navigate()
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.tick()
        h.run_until(S.LOCALIZE)
        self.assertNotIn("move_to:BRIDGE", h.arm.calls)

    def test_return_home_is_position_only_but_bridge_end_keeps_heading(self):
        bridge = FakeBehavior(BehaviorStatus.SUCCEEDED)
        h = Harness(MissionProfile.SIM_TASK2, bridge=bridge)
        h.to_navigate()
        self.assertEqual(h.nav.position_only, [False])            # 橋端點：位置＋朝向
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.tick()
        h.run_until(S.LOCALIZE)
        h.tick()
        h.run_until(S.NAVIGATE)
        h.tick()
        self.assertEqual(h.nav.goals[-1], HOME)
        self.assertEqual(h.nav.position_only[-1], True)           # 回起始區：只看位置，不為朝向原地轉

    def test_only_bridge_entry_uses_precise_goal_checker(self):
        """2026-12-21：橋入口要用嚴格的 xy 容差（bridge_goal_checker），回起始區不用。"""
        bridge = FakeBehavior(BehaviorStatus.SUCCEEDED)
        h = Harness(MissionProfile.SIM_TASK2, bridge=bridge)
        h.to_navigate()
        self.assertEqual(h.nav.precise, [True])
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.tick()
        h.run_until(S.LOCALIZE)
        h.tick()
        h.run_until(S.NAVIGATE)
        h.tick()
        self.assertEqual(h.nav.goals[-1], HOME)
        self.assertEqual(h.nav.precise[-1], False)

    def test_only_bridge_entry_uses_precise_goal_checker_without_home_check(self):
        h = Harness(MissionProfile.SIM_TASK2, bridge=FakeBehavior(BehaviorStatus.SUCCEEDED))
        self.to_return_home(h)
        self.assertEqual(h.nav.precise, [True, False])     # 模擬（不核對）：回起始區仍用 explore

    # ---- 回起始區到達核對（2026-12-21：起點墊子讓 AMCL 錯約 8 cm，explore 0.20 判到達，實際離起點約 28 cm）
    CHECK = (3.0, 0.10, 2)

    @staticmethod
    def to_return_home(h):
        h.to_navigate()
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.tick()
        h.run_until(S.LOCALIZE)
        h.tick()
        h.run_until(S.NAVIGATE)
        h.tick()
        assert h.nav.goals[-1] == HOME

    def test_home_check_uses_precise_checker_and_nomotion_window(self):
        h = Harness(MissionProfile.SIM_TASK2, bridge=FakeBehavior(BehaviorStatus.SUCCEEDED), home_check=self.CHECK)
        self.to_return_home(h)
        self.assertEqual((h.nav.position_only[-1], h.nav.precise[-1]), (True, True))
        h.io.pose = Pose2D(0.05, 0.0, 0.0)
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.NAVIGATE)                # 不立刻結束：先核對
        self.assertTrue(h.runner.checking_home)
        for _ in range(25):                                # 3 s 內一直停在 NAVIGATE
            self.assertIs(h.tick(), S.NAVIGATE)
        h.run_until(S.DONE, limit=20)
        self.assertFalse(h.runner.checking_home)
        self.assertEqual(len(h.nav.goals), 2)              # 沒有重新導航

    def test_home_check_renavigates_when_still_far_then_succeeds(self):
        h = Harness(MissionProfile.SIM_TASK2, bridge=FakeBehavior(BehaviorStatus.SUCCEEDED), home_check=self.CHECK)
        self.to_return_home(h)
        h.io.pose = Pose2D(0.10, 0.25, 0.0)                # 原地更新後其實還差 27 cm
        h.nav.result = BehaviorStatus.SUCCEEDED
        for _ in range(40):
            h.tick()
            if len(h.nav.goals) == 3:
                break
        self.assertEqual(h.nav.goals[-1], HOME)            # 重新導航回 home
        self.assertTrue(any("重新導航第 1 次" in m for m in h.logs))
        h.io.pose = Pose2D(0.02, 0.03, 0.0)
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.run_until(S.DONE, limit=60)
        self.assertEqual(len(h.nav.goals), 3)

    def test_home_check_gives_up_after_max_retries(self):
        h = Harness(MissionProfile.SIM_TASK2, bridge=FakeBehavior(BehaviorStatus.SUCCEEDED), home_check=self.CHECK)
        self.to_return_home(h)
        h.io.pose = Pose2D(0.0, 0.30, 0.0)
        for _ in range(200):
            h.nav.result = BehaviorStatus.SUCCEEDED
            if h.tick() is S.DONE:
                break
        self.assertEqual(len(h.nav.goals), 2 + 2)          # 原本 1 次＋重試 2 次（goals[0] 是橋入口）
        self.assertTrue(any("重試 2 次用完" in m for m in h.logs), h.logs[-3:])

    def test_home_check_stops_the_robot_while_waiting(self):
        h = Harness(MissionProfile.SIM_TASK2, bridge=FakeBehavior(BehaviorStatus.SUCCEEDED), home_check=self.CHECK)
        self.to_return_home(h)
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.io.pose = HOME
        before = h.io.stops
        h.tick()
        h.tick()
        self.assertGreater(h.io.stops, before)

    def test_missing_bridge_behavior_fails(self):
        h = Harness(MissionProfile.SIM_TASK2)
        h.to_navigate()
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.tick()
        self.assertIs(h.tick(), S.RECOVERY)
        self.assertTrue(any("BRIDGE 失敗 1 次（BEHAVIOR_FAILED）" in m for m in h.logs))

    def test_door_success_sends_final_arm_pose_then_all_done(self):
        door = FakeBehavior(BehaviorStatus.RUNNING, BehaviorStatus.SUCCEEDED,
                            cmd=Command(v_mps=0.2, arm_pose="HOME", contact_mode=True))
        h = Harness(MissionProfile.SIM_TASK3, door=door)
        h.to_navigate()
        self.assertEqual(h.nav.goals, [DOOR])
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.tick()
        h.run_until(S.SELECT_TASK)
        self.assertEqual(h.io.sent[-1], Command(arm_pose="HOME"))  # 最後只送手臂、不送速度
        self.assertIs(h.tick(), S.DONE)  # 任務三沒有 RETURN_HOME → ALL_DONE

    def test_localization_lost_ignored_while_opening_door(self):
        # S09 2026-12-16 Unity：推門時雷射看到地圖上沒有的開門，AMCL 發散；DoorOpening 不用地圖位姿，不能中斷
        door = FakeBehavior(BehaviorStatus.RUNNING, BehaviorStatus.RUNNING, BehaviorStatus.SUCCEEDED)
        h = Harness(MissionProfile.SIM_TASK3, door=door)
        h.to_navigate()
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.OPEN_DOOR)
        self.assertIs(h.tick(lost=True, localized=False), S.OPEN_DOOR)
        h.run_until(S.SELECT_TASK, lost=True, localized=False)
        self.assertFalse(any("RECOVERY" in m for m in h.logs))

    def test_localization_lost_while_navigating_to_door_still_recovers(self):
        # 對照：同一任務在 NAVIGATE 時失去定位仍要進 RECOVERY
        h = Harness(MissionProfile.SIM_TASK3, door=FakeBehavior(BehaviorStatus.RUNNING))
        h.to_navigate()
        self.assertIs(h.tick(lost=True, localized=False), S.RECOVERY)


class LostAfterDoneTest(unittest.TestCase):
    """SELECT_TASK 已沒有下一步時 ALL_DONE 優先於 LOCALIZATION_LOST（S09 2026-12-17：推完門車停在門口失去定位）。"""

    def test_task3_lost_after_door_done_ends_without_recovery(self):
        h = Harness(MissionProfile.SIM_TASK3, door=FakeBehavior(BehaviorStatus.SUCCEEDED))
        h.to_navigate()
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.OPEN_DOOR)
        h.run_until(S.SELECT_TASK, lost=True, localized=False)
        sent_before = len(h.io.sent)
        self.assertIs(h.tick(lost=True, localized=False), S.DONE)
        self.assertTrue(any("ALL_DONE" in m for m in h.logs))
        self.assertFalse(any("RECOVERY" in m for m in h.logs))
        for _ in range(10):
            self.assertIs(h.tick(lost=True, localized=False), S.DONE)
        self.assertTrue(all(c.v_mps == 0 and c.w_radps == 0 for c in h.io.sent[sent_before:]), "收尾後不可轉圈")

    def test_task3_lost_before_door_still_recovers(self):
        # 對照：門還沒開（下一步是 DOOR）時失去定位照舊進 RECOVERY
        h = Harness(MissionProfile.SIM_TASK3, door=FakeBehavior(BehaviorStatus.RUNNING))
        h.run_until(S.SELECT_TASK)
        self.assertIs(h.tick(lost=True, localized=False), S.RECOVERY)

    def test_task1_with_search_lost_still_recovers(self):
        # 對照：任務一注入覆蓋搜尋時，不問搜尋的 None 不代表看完了，照舊進 RECOVERY
        h = Harness(MissionProfile.SIM_TASK1, memory=FakeMemory(), approach=FakeBehavior(BehaviorStatus.RUNNING),
                    search=FakeSearch(Pose2D(1.0, 1.0, 0.5)), viewpoints=[], pose=HOME)
        h.run_until(S.SELECT_TASK)
        self.assertIs(h.tick(lost=True, localized=False), S.RECOVERY)


class BridgeEndChoiceTest(unittest.TestCase):
    def test_current_pose_near_second_end_goes_there_and_exits_at_first(self):
        bridge = FakeBehavior(BehaviorStatus.SUCCEEDED)
        h = Harness(MissionProfile.SIM_TASK2, bridge=bridge, pose=Pose2D(1.0, 9.0, 0.0))
        h.to_navigate()
        h.tick()
        self.assertEqual((h.nav.goals[0].x, h.nav.goals[0].y), (BRIDGE_EXIT.x, BRIDGE_EXIT.y))
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.run_until(S.LOCALIZE)
        h.tick()
        self.assertEqual((h.nav.initial[-1].x, h.nav.initial[-1].y), (BRIDGE_ENTRY.x, BRIDGE_ENTRY.y))


class StartForwardTest(unittest.TestCase):
    """開場先往前 start_forward_m（組員 A 2026-12-21：起點正前方 1.75 m 的罐子偵測器看不到）。"""

    def test_first_search_goes_forward_then_normal_search(self):
        h = Harness(MissionProfile.SIM_TASK1, memory=FakeMemory(), approach=FakeBehavior(BehaviorStatus.RUNNING),
                    start_forward_m=0.4)
        h.to_navigate()
        self.assertEqual(h.nav.goals[-1], Pose2D(3.4, 0.0, 0.0))     # FAR 往車頭方向 0.4 m
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.SELECT_TASK)
        h.tick()
        h.tick()
        self.assertEqual(h.nav.goals[-1], VIEWPOINTS[0])   # 往前那一段不算視點，第一個視點還要去

    def test_start_forward_failure_not_counted(self):
        h = Harness(MissionProfile.SIM_TASK1, memory=FakeMemory(), approach=FakeBehavior(BehaviorStatus.RUNNING),
                    start_forward_m=0.4)
        h.to_navigate()
        h.nav.result = BehaviorStatus.FAILED
        h.run_until(S.SELECT_TASK)
        self.assertFalse(any("失敗" in m for m in h.logs), h.logs)

    def test_only_once_and_not_when_target_known(self):
        # 負對照：一開始就有確認過的目標 → 直接去夾，不先往前
        memory = FakeMemory([target(7, 4.0, 0.0)])
        h = Harness(MissionProfile.SIM_TASK1, memory=memory, approach=FakeBehavior(BehaviorStatus.RUNNING),
                    start_forward_m=0.4)
        h.to_navigate()
        self.assertAlmostEqual(h.nav.goals[-1].x, 3.6)
        self.assertFalse(any("往前" in m for m in h.logs))


class StagedDeliveryTest(unittest.TestCase):
    """送回：Nav2 到 home 外 deliver_staging_m 的集合點，再盲走進起始區（組員 A 2026-12-21）。"""

    def setUp(self):
        self.memory = FakeMemory([target(7, 4.0, 0.0)])
        self.approach = FakeBehavior(BehaviorStatus.RUNNING, BehaviorStatus.SUCCEEDED, cmd=Command(v_mps=0.1))
        self.h = Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=self.approach, held_offset=0.36,
                         release_radius=0.2, deliver_staging_m=0.7, deliver_blind_mps=0.1)

    def to_delivery(self):
        h = self.h
        h.to_navigate()
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.run_until(S.GRASP)
        h.run_until(S.NAVIGATE)
        h.tick()
        self.assertTrue(any("DELIVER_TARGET" in m for m in h.logs))

    def test_goes_to_staging_then_blind_into_home(self):
        h = self.h
        self.to_delivery()
        self.assertEqual(h.nav.goals[-1], Pose2D(0.7, 0.0, math.pi))   # home 往車那一側 0.7 m、車頭朝 home
        h.io.pose = Pose2D(0.7, 0.0, 0.0)                        # 到了集合點，但車頭朝 +x（背對 home）
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.io.sent.clear()
        self.assertIs(h.tick(), S.NAVIGATE)                     # 先原地轉、不前進
        self.assertEqual(h.io.sent[-1].v_mps, 0.0)
        self.assertNotEqual(h.io.sent[-1].w_radps, 0.0)
        h.io.pose = Pose2D(0.7, 0.0, math.pi)                    # 轉好了：0.1 m/s 直走
        self.assertIs(h.tick(), S.NAVIGATE)
        self.assertAlmostEqual(h.io.sent[-1].v_mps, 0.1)
        self.assertAlmostEqual(h.io.sent[-1].w_radps, 0.0)
        h.io.pose = Pose2D(0.55, 0.0, math.pi)                   # 罐子在 (0.19, 0)：進 0.2 但還沒到 home，繼續走
        self.assertIs(h.tick(), S.NAVIGATE)
        h.io.pose = Pose2D(0.40, 0.0, math.pi)                   # 罐子在 (0.04, 0)：到 home → 放下
        stops = h.io.stops
        self.assertIs(h.tick(), S.RELEASE)
        self.assertGreater(h.io.stops, stops)
        self.assertEqual(len(h.nav.goals), 2)                    # 盲走沒有再叫 Nav2

    def test_blind_releases_after_passing_home(self):
        # 車頭偏 0.14 rad（在對正門檻 0.15 內），罐子從 home 旁約 5 cm 擦過、沒進 0.05：走過最近點就放
        h = self.h
        self.to_delivery()
        yaw = math.pi + 0.14
        h.io.pose = Pose2D(0.7, 0.0, yaw)
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.io.pose = Pose2D(0.40, 0.0, yaw)                       # 罐子離 home 約 0.066 m
        self.assertIs(h.tick(), S.NAVIGATE)
        h.io.pose = Pose2D(0.25, 0.0, yaw)                       # 罐子已走過 home，離 0.118 m → 放下
        self.assertIs(h.tick(), S.RELEASE)
        self.assertTrue(any("到 home" in m for m in h.logs))

    def test_no_early_release_on_way_to_staging(self):
        # 走集合點時，Nav2 途中罐子進 0.2 m 也不放（落點固定在 home）
        h = self.h
        self.to_delivery()
        h.io.pose = Pose2D(0.5, 0.0, math.pi)                    # 罐子在 (0.14, 0)
        self.assertIs(h.tick(), S.NAVIGATE)
        self.assertEqual(h.nav.cancels, 0)

    def test_blocked_staging_tries_other_angle(self):
        h = self.h
        h.nav.blocked = lambda g: abs(g.y) < 1e-6 and abs(g.x - 0.7) < 1e-6
        self.to_delivery()
        goal = h.nav.goals[-1]
        self.assertAlmostEqual(math.hypot(goal.x, goal.y), 0.7)
        self.assertAlmostEqual(abs(math.degrees(math.atan2(goal.y, goal.x))), 10.0)

    def test_blind_past_limit_releases_anyway(self):
        h = Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=self.approach, held_offset=0.36,
                    release_radius=0.01, deliver_staging_m=0.7, deliver_blind_mps=0.1)
        self.h = h
        self.to_delivery()
        h.io.pose = Pose2D(0.7, 0.05, math.pi)
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.NAVIGATE)
        h.io.pose = Pose2D(-0.25, 0.6, math.pi)                  # 走了 1.1 m（> 0.7 + 0.2），罐子一直離 home 0.6 m 以上
        h.io.pose = Pose2D(-0.25, 0.6, 2.6)                      # 車頭偏離 home 方向（沒對正），不做「到 home」判斷
        self.assertIs(h.tick(), S.RELEASE)
        self.assertTrue(any("照樣放下" in m for m in h.logs))

    def test_blind_blocked_times_out_as_nav_failed(self):
        h = self.h
        self.to_delivery()
        h.io.pose = Pose2D(0.7, 0.0, math.pi)
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.run_until(S.RECOVERY, limit=400)                       # 車不動（被擋）：(0.7/0.1)×2＋10 = 24 s
        self.assertTrue(any("盲走超過" in m for m in h.logs))
        self.assertTrue(any("DELIVER_TARGET 失敗 1 次" in m for m in h.logs))

    def test_disabled_without_staging(self):
        # 負對照：deliver_staging_m 0 時照舊開往 home
        h = Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=self.approach, held_offset=0.36,
                    release_radius=0.2)
        self.h = h
        self.to_delivery()
        self.assertEqual(h.nav.goals[-1], HOME)


class StandoffClearanceTest(unittest.TestCase):
    """停靠點離地圖障礙物 ≥ standoff_clearance_m、去停靠點逾時（組員 A 2026-12-21，bag field_task1_20261221_140904）。"""

    def harness(self, wall_x=None, **kw):
        # 牆：x = wall_x 的一條直線；clearance(goal) = |goal.x − wall_x|
        memory = FakeMemory([target(7, 4.0, 0.0)])
        clearance = (lambda g: abs(g.x - wall_x)) if wall_x is not None else (lambda g: None)
        return Harness(MissionProfile.SIM_TASK1, memory=memory, approach=FakeBehavior(BehaviorStatus.RUNNING),
                       clearance=clearance, standoff_clearance_m=0.25, **kw)

    def test_standoff_too_close_to_wall_tries_other_angle(self):
        h = self.harness(wall_x=3.45)        # 原停靠點 (3.6, 0)：離牆 0.15 < 0.25
        h.to_navigate()
        goal = h.nav.goals[-1]
        self.assertGreaterEqual(abs(goal.x - 3.45), 0.25)
        self.assertAlmostEqual(math.hypot(goal.x - 4.0, goal.y), 0.4)
        self.assertTrue(any("太靠近障礙物" in m for m in h.logs))

    def test_far_enough_keeps_original(self):
        # 負對照：離牆 0.3 ≥ 0.25 → 照原停靠點
        h = self.harness(wall_x=3.3)
        h.to_navigate()
        self.assertAlmostEqual(h.nav.goals[-1].x, 3.6)

    def test_no_map_yet_no_check(self):
        h = self.harness(wall_x=None)
        h.to_navigate()
        self.assertAlmostEqual(h.nav.goals[-1].x, 3.6)

    def test_grasp_nav_timeout(self):
        h = self.harness(wall_x=None, grasp_nav_timeout_s=30.0)
        h.to_navigate()
        for _ in range(290):
            self.assertIs(h.tick(), S.NAVIGATE)
        h.run_until(S.RECOVERY, limit=30)
        self.assertTrue(any("去停靠點超過 30 s" in m for m in h.logs))
        self.assertFalse(any("GRASP_TARGET 失敗" in m for m in h.logs))   # 照規則：先跳過，不算抓取失敗


class WidestStandoffTest(unittest.TestCase):
    """夾取方向比較整段路的餘裕（M02，2026-12-22）。車在 (3, 0)，目標 7 在 (4, 0)，停靠距離 0.4。"""

    def harness(self, margins, pose=FAR, behavior=BehaviorStatus.RUNNING, targets=None, **kw):
        self.memory = FakeMemory(targets or [target(7, 4.0, 0.0)])
        self.asked = []

        def fn(t, yaw, start):
            self.asked.append(start)
            return margins(math.degrees(math.atan2(math.sin(yaw), math.cos(yaw))))
        return Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=FakeBehavior(behavior),
                       pose=pose, approach_margins=fn, approach_margin_m=0.08, **kw)

    @staticmethod
    def yaw(goal):
        return math.degrees(goal.yaw)

    def test_goes_around_to_the_open_side(self):
        # 只有朝西（180° 附近）夠寬，其他方向車身會壓到：繞到目標東側
        h = self.harness(lambda a: (0.2, 0.2) if abs(a) > 150 else (0.0, 0.0))
        h.to_navigate()
        self.assertGreater(abs(self.yaw(h.nav.goals[-1])), 150)
        self.assertGreater(h.nav.goals[-1].x, 4.35)

    def test_wide_enough_keeps_original_direction(self):
        # 負對照：原方向已超過 0.08，別的方向更寬也不繞
        h = self.harness(lambda a: (0.3, 0.3) if abs(a) > 90 else (0.1, 0.1))
        h.to_navigate()
        self.assertAlmostEqual(h.nav.goals[-1].x, 3.6)

    def test_narrow_original_loses_to_wider(self):
        h = self.harness(lambda a: (0.2, 0.2) if a > 60 else (0.03, 0.03))
        h.to_navigate()
        self.assertGreater(self.yaw(h.nav.goals[-1]), 60)

    def test_gripper_touching_everywhere_is_still_tried(self):
        h = self.harness(lambda a: (0.05, 0.0))
        h.to_navigate()
        self.assertAlmostEqual(h.nav.goals[-1].x, 3.6)

    def test_body_blocked_everywhere_is_unreachable(self):
        h = self.harness(lambda a: (0.0, 0.0))
        h.to_navigate()
        self.assertEqual(h.nav.goals, [VIEWPOINTS[0]])
        self.assertEqual(getattr(h.nav, "path_queries", []), [])

    def test_unplannable_widest_falls_to_next(self):
        h = self.harness(lambda a: (0.2, 0.2) if abs(a) > 150 else (0.05, 0.05))
        h.nav.blocked = lambda g: g.x > 4.0
        h.to_navigate()
        self.assertLessEqual(h.nav.goals[-1].x, 4.0)

    def test_car_already_beside_target_moves_to_better_side(self):
        # 車已在停靠距離內（0.3 m）、這個方向會壓到：退回停靠距離、換到寬的一側，不原地照夾
        h = self.harness(lambda a: (0.2, 0.2) if abs(a) > 150 else (0.0, 0.0), pose=Pose2D(3.7, 0.0, 0.0))
        h.to_navigate()
        self.assertGreater(h.nav.goals[-1].x, 4.35)
        self.assertAlmostEqual(min(self.asked), 0.3)

    def test_failed_direction_is_not_repeated(self):
        h = self.harness(lambda a: (0.2, 0.2))
        h.to_navigate()
        first = self.yaw(h.nav.goals[-1])
        h.nav.result = BehaviorStatus.FAILED
        h.run_until(S.RECOVERY)
        h.to_navigate()
        grasps = [g for g in h.nav.goals if abs(math.hypot(g.x - 4.0, g.y) - 0.4) < 1e-6]
        self.assertEqual(len(grasps), 2)
        self.assertGreater(abs(self.yaw(grasps[-1]) - first), 30)

    def test_no_map_yet_uses_old_rule(self):
        self.memory = FakeMemory([target(7, 4.0, 0.0)])
        h = Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=FakeBehavior(BehaviorStatus.RUNNING),
                    approach_margins=lambda t, yaw, start: None, approach_margin_m=0.08)
        h.to_navigate()
        self.assertEqual(h.nav.path_queries, [Pose2D(3.6, 0.0, 0.0)])


class BlindSafetyTest(unittest.TestCase):
    """送回盲走：路線離地圖障礙物、雷射前方停車（組員 A 2026-12-21：注意盲走會不會卡到車身）。"""

    def harness(self, clearance=None, **kw):
        memory = FakeMemory([target(7, 4.0, 0.0)])
        return Harness(MissionProfile.SIM_TASK1, memory=memory,
                       approach=FakeBehavior(BehaviorStatus.RUNNING, BehaviorStatus.SUCCEEDED, cmd=Command(v_mps=0.1)),
                       held_offset=0.36, release_radius=0.2, deliver_staging_m=0.7, deliver_blind_mps=0.1,
                       clearance=clearance, standoff_clearance_m=0.25 if clearance else 0.0, **kw)

    def to_delivery(self, h):
        h.to_navigate()
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.run_until(S.GRASP)
        h.run_until(S.NAVIGATE)
        h.tick()

    def test_corridor_near_wall_tries_other_angle(self):
        # 牆：y = −0.2 的直線、x 在 0.3–0.6 之間（擋在原方向的盲走路線旁 0.2 m）
        def clearance(g):
            dx = 0.0 if 0.3 <= g.x <= 0.6 else min(abs(g.x - 0.3), abs(g.x - 0.6))
            return math.hypot(dx, g.y + 0.2)
        h = self.harness(clearance)
        self.to_delivery(h)
        goal = h.nav.goals[-1]
        self.assertAlmostEqual(math.hypot(goal.x, goal.y), 0.7)
        self.assertGreater(goal.y, 0.05)                          # 換到遠離牆的一側
        self.assertTrue(any("盲走路線太靠近障礙物" in m for m in h.logs))

    def test_corridor_clear_keeps_original(self):
        # 負對照：牆在 y = −0.3（離路線 0.3 ≥ 0.25）
        h = self.harness(lambda g: abs(g.y + 0.3))
        self.to_delivery(h)
        self.assertEqual(h.nav.goals[-1], Pose2D(0.7, 0.0, math.pi))

    def test_blind_stops_for_front_obstacle(self):
        h = self.harness(deliver_blind_stop_m=0.4)
        self.to_delivery(h)
        h.io.pose = Pose2D(0.7, 0.0, math.pi)
        h.nav.result = BehaviorStatus.SUCCEEDED
        h.io.observe = lambda: Observation(stamp_s=0.0, pose=h.io.pose, front_min_m=0.35, rear_min_m=5.0)
        self.assertIs(h.tick(), S.NAVIGATE)
        self.assertEqual(h.io.sent[-1].v_mps, 0.0)
        self.assertTrue(any("停住" in m for m in h.logs))
        h.io.observe = lambda: Observation(stamp_s=0.0, pose=h.io.pose, front_min_m=0.8, rear_min_m=5.0)
        self.assertIs(h.tick(), S.NAVIGATE)                     # 負對照：前方 0.8 m → 照常 0.1 m/s
        self.assertAlmostEqual(h.io.sent[-1].v_mps, 0.1)


class InitialScanTest(unittest.TestCase):
    """M02：任務一開場第一次 SELECT_TASK 先停著等偵測，看到 min_hits 次就去夾，等滿才搜尋。"""

    G1, G2 = Pose2D(1.0, 1.0, 0.5), Pose2D(-1.0, 2.0, 1.0)

    def harness(self, initial_scan=3.0, profile=MissionProfile.SIM_TASK1, memory=None):
        self.memory = memory if memory is not None else FakeMemory()
        self.search = FakeSearch(self.G1, self.G2)
        return Harness(profile, memory=self.memory, approach=FakeBehavior(BehaviorStatus.RUNNING),
                       search=self.search, initial_scan=initial_scan)

    def wait_in_select(self, h, seconds):
        """在 SELECT_TASK 停 seconds 秒：狀態不變、沒送導航、沒問覆蓋搜尋。"""
        for _ in range(round(seconds / 0.1)):
            self.assertIs(h.tick(), S.SELECT_TASK)
        self.assertEqual(h.nav.goals, [])
        self.assertEqual(self.search.queries, [])

    def test_confirmed_target_during_wait_goes_to_grasp(self):
        h = self.harness()
        h.run_until(S.SELECT_TASK)
        self.wait_in_select(h, 1.0)
        self.memory._targets[7] = target(7, 4.0, 0.0)          # hits 3 ＝ min_hits
        self.assertIs(h.tick(), S.NAVIGATE)
        h.tick()
        self.assertEqual(self.search.queries, [])             # 沒先去搜尋
        self.assertEqual(len(h.nav.goals), 1)
        self.assertNotIn(h.nav.goals[0], (self.G1, self.G2))
        self.assertTrue(any("GRASP_TARGET" in m for m in h.logs))
        self.assertTrue(any("開場等偵測結束" in m and "看到目標" in m for m in h.logs))

    def test_unconfirmed_target_does_not_end_wait(self):
        h = self.harness()
        h.run_until(S.SELECT_TASK)
        t = target(7, 4.0, 0.0)
        t.hits = 2                                            # 少於 min_hits：可能是單幀誤判
        self.memory._targets[7] = t
        self.wait_in_select(h, 2.5)

    def test_no_target_searches_after_wait(self):
        h = self.harness()
        h.run_until(S.SELECT_TASK)
        self.wait_in_select(h, 2.9)
        h.run_until(S.NAVIGATE, limit=5)
        h.tick()
        self.assertEqual(h.nav.goals, [self.G1])
        self.assertTrue(any("開場等偵測結束" in m and "沒看到目標" in m for m in h.logs))
        self.assertTrue(h.io.stops)                           # 等的時候送過停車

    def test_zero_does_not_wait(self):
        # 負對照：initial_scan_s 0（模擬預設）第一次 SELECT_TASK 就去搜尋
        h = self.harness(initial_scan=0.0)
        h.run_until(S.SELECT_TASK)
        self.assertIs(h.tick(), S.NAVIGATE)
        h.tick()
        self.assertEqual(h.nav.goals, [self.G1])

    def test_only_first_select_task_waits(self):
        h = self.harness()
        h.run_until(S.NAVIGATE, limit=300)
        h.tick()
        h.nav.result = BehaviorStatus.SUCCEEDED
        self.assertIs(h.tick(), S.SELECT_TASK)
        h.tick()
        self.assertIs(h.tick(), S.NAVIGATE)                   # 第二次 SELECT_TASK 不再等
        h.tick()
        self.assertEqual(h.nav.goals, [self.G1, self.G2])

    def test_task_without_grasp_does_not_wait(self):
        h = Harness(MissionProfile.SIM_TASK2, initial_scan=3.0)
        h.run_until(S.SELECT_TASK)
        self.assertIs(h.tick(), S.NAVIGATE)

    def test_must_be_shorter_than_select_task_timeout(self):
        with self.assertRaises(ValueError):
            self.harness(initial_scan=5.0)
        with self.assertRaises(ValueError):
            self.harness(initial_scan=-1.0)

    def test_wait_then_start_forward_then_search(self):
        # 與 start_forward_m 並用（實車設定）：等滿沒看到 → 先往前，再去搜尋點
        self.memory, self.search = FakeMemory(), FakeSearch(self.G1, self.G2)
        h = Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=FakeBehavior(BehaviorStatus.RUNNING),
                    search=self.search, initial_scan=3.0, start_forward_m=1.0)
        h.run_until(S.SELECT_TASK)
        self.wait_in_select(h, 2.9)
        h.run_until(S.NAVIGATE, limit=5)
        h.tick()
        self.assertEqual(h.nav.goals, [Pose2D(FAR.x + 1.0, FAR.y, FAR.yaw)])

    def test_target_seen_while_waiting_skips_start_forward(self):
        self.memory, self.search = FakeMemory(), FakeSearch(self.G1, self.G2)
        h = Harness(MissionProfile.SIM_TASK1, memory=self.memory, approach=FakeBehavior(BehaviorStatus.RUNNING),
                    search=self.search, initial_scan=3.0, start_forward_m=1.0)
        h.run_until(S.SELECT_TASK)
        self.wait_in_select(h, 1.0)
        self.memory._targets[7] = target(7, 4.0, 0.0)
        self.assertIs(h.tick(), S.NAVIGATE)
        h.tick()
        self.assertAlmostEqual(h.nav.goals[0].x, 3.6)         # 停靠點，不是往前 1 m 的點
        self.assertFalse(any("往前" in m for m in h.logs))


if __name__ == "__main__":
    unittest.main()
