"""任務執行迴圈（C，M05）：對應 diagrams/class_mission.puml 的 MissionRunner。

MissionNode 每 0.1 s 呼叫一次 tick()；這裡把 MissionMachine（狀態機）、TaskPlanner（下一步規則）、
TargetMemory、行為與 SafetyGate 串起來，決定每個狀態要做什麼、什麼時候送哪個事件。
純 Python，不讀時鐘、不碰 ROS：時間、感測器是否到齊、定位是否收斂、是否急停都由 MissionNode 傳入，
RobotIO、Navigator、手臂由 MissionNode 注入，所以可以用假物件做單元測試。

各狀態做的事（docs/01_系統運作流程.md 階段 1–8、state_mission_fsm.puml）：
- INIT：等 sensors_ready；到齊後手臂回 HOME（夾爪全開）→ SENSORS_READY。逾時或手臂回不去 → SENSORS_MISSING。
- LOCALIZE：進入時 navigator.set_initial_pose()（開場用 start_pose，過橋後用該次的出口 task.exit_pose，D11），
  至少等 localize_settle_s 而且 localized → LOCALIZED。
- SELECT_TASK：TaskPlanner.choose()；None → ALL_DONE，否則 TASK_SELECTED。
  開場等偵測（initial_scan_s > 0，任務一，M02 2026-12-21）：第一次 SELECT_TASK 原地停著，等到有 SEEN 目標
  被看到 min_hits 次（就選 GRASP_TARGET）或等滿 initial_scan_s 才問 TaskPlanner；只等這一次，之後照舊。
  理由：12/20 run3 開場罐子就在畫面裡，但第一次選下一步時還不到 min_hits 次，先選了 SEARCH 往別處開，
  1.8 s 後才 TARGET_FOUND。等待期間不問 TaskPlanner（覆蓋搜尋每問一次要查 Nav2 路徑長度）。
  失去定位時若已沒有下一步（沒有注入覆蓋搜尋），ALL_DONE 優先於 LOCALIZATION_LOST（S09，見 tick()）。
  選到 GRASP_TARGET 時由 StandoffSelector 挑停靠點（餘裕與地圖障礙物的規則見 common/mission/standoff.py）：
  先用 navigator.path_length() 確認停靠點規劃得到：TaskPlanner 給的停靠點（車到目標連線上）
  規劃不到就繞目標每 10° 試一個同距離、車頭朝目標的停靠點，取第一個規劃得到的；全部規劃不到就把這個目標的位置
  記成「到不了」（不算 GRASP_TARGET 失敗），重選下一步。到不了的位置附近（SAME_SPOT_RADIUS_M 內；TargetHistory）的目標
  之後不再交給 TaskPlanner；去停靠點導航失敗（NAV_FAILED／STEP_TIMEOUT）或 APPROACH_TARGET 逾時
  不算 GRASP_TARGET 失敗（只有 GRASP_FAILED 等真正的抓取失敗才計數）：同一位置第 1 次暫時跳過（同 TARGET_LOST），
  第 2 次才記成到不了、之後不再選（2026-12-17 Unity 任務一：
  兩次停靠點都在膨脹區；改後 5 次有 2 次對西北角同一目標 APPROACH 逾時兩次，GRASP_TARGET 被停用後只剩搜尋）。
  TARGET_LOST（多半是偵測暫時掉幀）只把該位置「暫時跳過」：還有其他可選的 SEEN 目標時先不選它，
  其他都不能選或過了 SKIP_LOST_S 就重新允許（實車可能只有一個罐子，不能永久排除；#62 A 的審查意見）。
- NAVIGATE：進入時 navigator.go_to(task.goal)；SUCCEEDED 依任務種類送對應的 ARRIVED_*，FAILED → NAV_FAILED；
  RETURN_HOME 時車離 TaskPlanner.home ≤ return_radius_m → 取消導航、ARRIVED_HOME，不必等 Nav2 轉到 home 的朝向
  （2026-12-19 任務二錄影：起始區靠牆角，實車外框轉不到 180°，車已在區內卻一直不到）。return_radius_m = 0 時停用。
  送回途中手臂不再夾著目標 → 取消導航、TARGET_DROPPED。
  送回途中夾爪上目標的位置（held_target_position()）離 TaskPlanner.home ≤ release_radius_m
  → 取消導航、ARRIVED_HOME_WITH_TARGET，不必等 Nav2 到 home 的位置與朝向（組員 A 2026-12-20：放在起點區域內就好，
  朝向不重要；實車同日送回時車離 home 0.25 m 仍規劃失敗、多繞一輪）。held_target_offset_m = 0 時停用。
  release_radius_m 與 home_radius_m 分開：一跨進半徑就放，罐子總落在邊上（實車用 0.5 時兩次都在 0.49 m），
  所以放下用較小的值（組員 A：起點寬 0.3 m 就用 0.3）；home_radius_m 仍是 TargetMemory 與 RETURN_HOME 的起始區。
  deliver_staging_m > 0 時送回改成兩段：Nav2 開到集合點，再由 BlindDelivery 盲走到 home（common/mission/delivery.py）。
  開場往前（start_forward_m > 0）：定位後第一次 SELECT_TASK 若要去 SEARCH，先往車頭方向開 start_forward_m
  （實車起點 b 正前方 1.75 m 的罐子偵測器看不到、1.4 m 才看到；組員 A 決定先往前一小段）。途中看到目標照樣 TARGET_FOUND；
  抵達或失敗都不算 SEARCH 的視點或失敗次數。
  去 GRASP_TARGET 停靠點超過 grasp_nav_timeout_s（> 0 時）還沒到 → NAV_FAILED（照上面的規則先跳過該目標），
  不等 NAVIGATE 的狀態逾時。組員 A 2026-12-21 決定兩個都做、餘裕 0.25 m。
  SEARCH 途中 TaskPlanner 選得出 GRASP_TARGET（看到 min_hits 次以上的目標）→ 取消導航、TARGET_FOUND（S23）；
  不算失敗、這個視點不記成去過。
- APPROACH_TARGET、CROSS_BRIDGE、OPEN_DOOR：每次 tick 呼叫行為 step(obs)，速度經 SafetyGate 由 RobotIO 送出
  （cmd.arm_pose 由 RobotIO.send 交給手臂）。沒有注入行為時直接失敗並記錄原因。
- GRASP：arm.grasp()（會卡住到手臂做完，底盤已停）→ GRASP_OK／GRASP_FAILED。
- RELEASE：arm.release()，再以 release_backup_mps 後退 release_backup_s → RELEASED。
- RECOVERY：停車；失去定位時原地以 recovery_turn_radps 慢轉直到 localized，其他原因後退
  recovery_backup_s。夾取失敗而且沒夾著東西時手臂先回 HOME（張開）。
  最後（recovery_clear_wait_s > 0 時）停車清除 costmap，等 recovery_clear_wait_s 讓它重新標好 → RECOVERED：
  深度層只標不清（nav2_params.yaml），誤標與定位跑掉時標錯位置的格不會自己消失。一定要等：清完到下一次更新前
  costmap 是空的，馬上問 path_length() 可能逾時，把到得了的目標記成到不了。
- ESTOP：停車保持，estop 解除 → SAFETY_CLEAR。DONE：停車、取消導航。

失敗計數（max_failures，M05 決定）：NAV_FAILED、GRASP_FAILED、BEHAVIOR_FAILED、TARGET_DROPPED 與行為中的
STEP_TIMEOUT 算在「當時這一步的 TaskType」；TARGET_LOST 不算（目標標成 GONE）；LOCALIZATION_LOST 不算。
GRASP_TARGET 去停靠點或對位時的 NAV_FAILED／STEP_TIMEOUT 不算（第 1 次暫時跳過、第 2 次記成到不了，S23 2026-12-19）。
SEARCH 視點導航失敗也算去過，避免一直回同一個去不了的視點。

覆蓋搜尋（S23，注入 search＝CoverageSearch 時）：SELECT_TASK 輪到 SEARCH 才呼叫
search.next_goal(pose, navigator.path_length)；回 None（看完了）就退回還沒去過的 viewpoints。
丟例外（地圖或相機還沒到、候選都規劃不到路）是「暫時給不出」，不是看完了：有 viewpoints 或要回頭確認的目標就先做，
否則留在 SELECT_TASK 下一次 tick 再問（不送 ALL_DONE、不選 RETURN_HOME）；一直給不出就由 SELECT_TASK 逾時進 RECOVERY。
抵達 → search.done(goal)；NAV_FAILED／STEP_TIMEOUT → search.fail(goal, False, 0)（這個點不再給），
覆蓋點的失敗不算 SEARCH 失敗次數（點很多，NavFn 不看車身，兩次失敗就停掉整個搜尋太早）；視點失敗照舊計數。
TARGET_FOUND 兩者都不呼叫。看過哪裡由 MissionNode 的 CoverageFeed 每次迴圈記下。

對 Navigator（B 的 Nav2Navigator）的要求：go_to() 回傳後 status() 立刻是 RUNNING（不能還是上一個目標的
SUCCEEDED，否則會誤判抵達）；cancel() 送出後到 Nav2 真的停之前 status() 仍是 RUNNING。
D05：Nav2 還在 RUNNING 時，行為與 RECOVERY 不送速度，只送零速，等 Nav2 停下。
急停解除（SAFETY_CLEAR）進 RECOVERY 時不後退：旁邊可能有人，直接 RECOVERED。
"""
from __future__ import annotations

import math
from typing import Callable, Protocol

from common.mission.delivery import BlindDelivery
from common.mission.planner import MissionTask, TaskPlanner, TaskType
from common.mission.standoff import StandoffSelector
from common.mission.states import TRANSITIONS, MissionEvent, MissionMachine, MissionState
from common.mission.target_history import SKIP_LOST_S, TargetHistory
from common.safety import SafetyGate
from common.types import BehaviorStatus, Command, Navigator, Pose2D, RobotIO
from common.world import TargetStatus

_S = MissionState
_E = MissionEvent

_ACTIVE = (
    _S.SELECT_TASK, _S.NAVIGATE, _S.APPROACH_TARGET, _S.GRASP, _S.RELEASE, _S.CROSS_BRIDGE, _S.OPEN_DOOR,
)
_ESTOP_TO_DONE = (_S.INIT, _S.LOCALIZE)
# 這些狀態裡發生的失敗算在目前這一步的 TaskType
_TASK_STATES = (_S.NAVIGATE, _S.APPROACH_TARGET, _S.GRASP, _S.RELEASE, _S.CROSS_BRIDGE, _S.OPEN_DOOR)
_COUNTED_FAILURES = (
    _E.NAV_FAILED, _E.GRASP_FAILED, _E.BEHAVIOR_FAILED, _E.TARGET_DROPPED, _E.STEP_TIMEOUT,
)
# RECOVERY 逾時前至少留這麼久給清除服務的等待（Nav2Navigator 最多等 1 s）
_CLEAR_CALL_MARGIN_S = 2.0
_ARRIVAL_EVENT = {
    TaskType.GRASP_TARGET: _E.ARRIVED_TARGET,
    TaskType.DELIVER_TARGET: _E.ARRIVED_HOME_WITH_TARGET,
    TaskType.BRIDGE: _E.ARRIVED_BRIDGE,
    TaskType.DOOR: _E.ARRIVED_DOOR,
    TaskType.SEARCH: _E.ARRIVED_VIEWPOINT,
    TaskType.RETURN_HOME: _E.ARRIVED_HOME,
}


class _Arm(Protocol):
    """ArmSkills（ros2/wildbot_team_ros/arm_skills.py）需要提供的方法；common 不 import ros2。"""

    def move_to(self, pose: str) -> bool: ...

    def grasp(self) -> bool: ...

    def release(self) -> bool: ...

    def holding(self) -> bool: ...


class MissionRunner:
    def __init__(
        self,
        *,
        machine: MissionMachine,
        planner: TaskPlanner,
        io: RobotIO,
        navigator: Navigator,
        arm: _Arm,
        gate: SafetyGate,
        start_pose: Pose2D,
        memory=None,
        approach=None,
        bridge=None,
        door=None,
        search=None,
        localize_settle_s: float,
        recovery_backup_mps: float,
        recovery_backup_s: float,
        recovery_turn_radps: float,
        release_backup_mps: float,
        release_backup_s: float,
        held_target_offset_m: float = 0.0,
        release_radius_m: float = 0.0,
        return_radius_m: float = 0.0,
        start_forward_m: float = 0.0,
        deliver_staging_m: float = 0.0,
        deliver_blind_mps: float = 0.0,
        clearance: Callable[[Pose2D], float | None] | None = None,
        standoff_clearance_m: float = 0.0,
        approach_margins: Callable[[Pose2D, float, float], tuple[float, float] | None] | None = None,
        approach_margin_m: float = 0.0,
        grasp_nav_timeout_s: float = 0.0,
        deliver_blind_stop_m: float = 0.0,
        bridge_arm_pose: str = "",
        home_check_s: float = 0.0,
        home_check_radius_m: float = 0.0,
        home_check_max_retries: int = 0,
        initial_scan_s: float = 0.0,
        recovery_clear_wait_s: float = 0.0,
        log: Callable[[str], None] | None = None,
    ) -> None:
        allowed = planner.profile.allowed()
        if TaskType.GRASP_TARGET in allowed and memory is None:
            raise ValueError(f"{planner.profile.value} 需要 TargetMemory（A，S12）")
        if TaskType.GRASP_TARGET in allowed and approach is None:
            raise ValueError(f"{planner.profile.value} 需要 TargetApproach（A，S13）")
        for name, value in (
            ("localize_settle_s", localize_settle_s), ("recovery_backup_mps", recovery_backup_mps),
            ("recovery_backup_s", recovery_backup_s), ("recovery_turn_radps", recovery_turn_radps),
            ("release_backup_mps", release_backup_mps), ("release_backup_s", release_backup_s),
            ("held_target_offset_m", held_target_offset_m), ("release_radius_m", release_radius_m),
            ("return_radius_m", return_radius_m),
            ("start_forward_m", start_forward_m), ("deliver_staging_m", deliver_staging_m),
            ("deliver_blind_mps", deliver_blind_mps), ("standoff_clearance_m", standoff_clearance_m),
            ("approach_margin_m", approach_margin_m), ("grasp_nav_timeout_s", grasp_nav_timeout_s),
            ("deliver_blind_stop_m", deliver_blind_stop_m),
            ("initial_scan_s", initial_scan_s), ("recovery_clear_wait_s", recovery_clear_wait_s),
        ):
            if not (math.isfinite(value) and value >= 0):
                raise ValueError(f"{name} 必須是 ≥ 0 的有限值，收到 {value}")
        if recovery_backup_s + recovery_clear_wait_s >= machine.timeout_s(MissionState.RECOVERY):
            raise ValueError(f"recovery_backup_s＋recovery_clear_wait_s（{recovery_backup_s + recovery_clear_wait_s}）"
                             f"要小於 RECOVERY 逾時 {machine.timeout_s(MissionState.RECOVERY)}")
        if initial_scan_s >= machine.timeout_s(MissionState.SELECT_TASK):
            raise ValueError(f"initial_scan_s（{initial_scan_s}）要小於 SELECT_TASK 逾時 "
                             f"{machine.timeout_s(MissionState.SELECT_TASK)} s，否則等完就 STEP_TIMEOUT")
        self._machine = machine
        self._planner = planner
        self._io = io
        self._nav = navigator
        self._arm = arm
        self._gate = gate
        self._memory = memory
        self._approach = approach
        self._bridge = bridge
        self._door = door
        self._search = search
        self._search_goal: Pose2D | None = None   # 最近一次覆蓋搜尋給的點，用來分辨 SEARCH 目標是哪一種
        self._search_pending = False              # 這次 SELECT_TASK 覆蓋搜尋暫時給不出（丟例外）
        self._localize_pose = start_pose
        self._localize_settle_s = localize_settle_s
        self._recovery_backup_mps = recovery_backup_mps
        self._recovery_backup_s = recovery_backup_s
        self._recovery_clear_wait_s = recovery_clear_wait_s   # RECOVERY 清除 costmap 後停多久；0＝不清
        self._costmaps_cleared = False                        # 這次 RECOVERY 清過了
        self._clear_wait_since: float | None = None
        self._recovery_turn_radps = recovery_turn_radps
        self._release_backup_mps = release_backup_mps
        self._release_backup_s = release_backup_s
        self._held_offset_m = held_target_offset_m   # 夾著時目標在 base_link 前方的距離；0＝不推算
        self._release_radius_m = release_radius_m    # 送回時目標離 home 這麼近就放下
        self._diag_s = -math.inf                  # 上一次記過橋診斷 log 的時間
        self._bridge_arm_pose = bridge_arm_pose   # 空字串＝過橋不動手臂（模擬）；實車填 BRIDGE
        # 回起始區到達核對（2026-12-21 組員 A）：Nav2 說到了以後停車、請 AMCL 原地更新 home_check_s 秒，
        # 再量離 home 的距離；> home_check_radius_m 就重新導航（最多 home_check_max_retries 次）。0＝不核對（模擬）。
        # 起點墊子讓開迴路 odom 多算，12/21 teleop1 第 2 趟 AMCL 以為離 home 19.5 cm（< 0.20 判到達），實際約 28 cm。
        # 開啟時 RETURN_HOME 也改用嚴格的 home_goal_checker（precise）。
        self._home_check_s = home_check_s
        self._home_check_radius_m = home_check_radius_m
        self._home_check_max_retries = home_check_max_retries
        self._home_check_since: float | None = None   # 正在核對：開始的時間；None＝沒在核對
        self._home_retries = 0
        self._initial_scan_s = initial_scan_s
        # 開場等偵測只在會夾目標的任務、而且只等第一次 SELECT_TASK
        self._initial_scan_pending = (initial_scan_s > 0 and memory is not None
                                      and TaskType.GRASP_TARGET in allowed)
        self._return_radius_m = return_radius_m      # RETURN_HOME 時車離 home 這麼近就算到；0＝等 Nav2
        self._log = log or (lambda _msg: None)
        self._start_forward_m = start_forward_m
        self._standoff = StandoffSelector(
            io=io, navigator=navigator, standoff_m=planner.standoff_m, clearance=clearance,
            standoff_clearance_m=standoff_clearance_m, approach_margins=approach_margins,
            approach_margin_m=approach_margin_m, log=self._log,
        )
        self._grasp_nav_timeout_s = grasp_nav_timeout_s
        self._start_forward_pending = start_forward_m > 0
        self._start_forward_goal: Pose2D | None = None
        # 送回兩段：要有罐子位置（offset）、盲走速度，而且航點檔沒指定固定放置點
        two_stage = (deliver_staging_m > 0 and deliver_blind_mps > 0 and held_target_offset_m > 0
                     and planner.deliver is None)
        self._delivery = BlindDelivery(
            io=io, navigator=navigator, home=planner.home, staging_m=deliver_staging_m, speed_mps=deliver_blind_mps,
            stop_m=deliver_blind_stop_m, held_offset_m=held_target_offset_m, clearance=clearance,
            standoff_clearance_m=standoff_clearance_m, log=self._log,
        ) if two_stage else None
        self._staged = False                       # 這次 DELIVER_TARGET 的目標是集合點

        self._task: MissionTask | None = None
        self._held_id: int | None = None
        self._completed: set[TaskType] = set()
        self._visited: set[int] = set()
        self._failures: dict[TaskType, int] = {}
        self._history = TargetHistory()        # 到不了與暫時跳過的目標位置
        self._now_s = 0.0                      # 最近一次 tick 的時間，給沒有 now_s 參數的私有方法用
        self._entered_s: float | None = None
        self._fresh = True
        self._phase_s: float | None = None     # RELEASE、RECOVERY 內部階段的起點
        self._recovery_cause: MissionEvent | None = None

    # ------------------------------------------------------------------ 公開介面

    def tick(
        self, now_s: float, sensors_ready: bool, localized: bool, localization_lost: bool, estop: bool
    ) -> MissionState:
        if self._entered_s is None:
            self._entered_s = now_s
        self._now_s = now_s
        state = self._machine.state

        if state is _S.DONE:
            if self._fresh:
                self._fresh = False
                self._halt()
            return state

        if estop and (state in _ESTOP_TO_DONE or state in _ACTIVE or state is _S.RECOVERY):
            return self._fire(_E.SAFETY_STOP, now_s, "人工急停 /team/estop")
        if state is _S.ESTOP:
            if self._fresh:
                self._fresh = False
                self._halt()
            self._io.stop()
            if not estop:
                return self._fire(_E.SAFETY_CLEAR, now_s, "急停解除")
            return state

        if now_s - self._entered_s > self._machine.timeout_s(state):
            # INIT 圖上沒有 STEP_TIMEOUT：逾時代表感測器沒到齊
            event = _E.SENSORS_MISSING if state is _S.INIT else _E.STEP_TIMEOUT
            return self._fire(event, now_s, f"{state.name} 超過 {self._machine.timeout_s(state)} s")

        if localization_lost and (state, _E.LOCALIZATION_LOST) in TRANSITIONS:
            # 任務都做完了就收尾，不為了定位原地轉圈：S09 2026-12-17 Unity，推完門車停在門口（不後退才擋得住門），
            # 14 次有 4 次一回到 SELECT_TASK 就失去定位 → RECOVERY 轉圈到逾時。
            # 只在沒有注入覆蓋搜尋時判斷：有覆蓋搜尋（任務一）時 with_search=False 問到的 None 不代表看完了。
            if state is _S.SELECT_TASK and self._search is None and self._choose(with_search=False) is None:
                self._task = None
                return self._fire(_E.ALL_DONE, now_s, "沒有下一步（定位遺失但任務已做完）")
            return self._fire(_E.LOCALIZATION_LOST, now_s, "定位共變異數過大")

        handler = getattr(self, "_on_" + state.name.lower())
        event, reason = handler(now_s, sensors_ready, localized)
        if event is not None:
            return self._fire(event, now_s, reason)
        return self._machine.state

    def target_cloud(self) -> list[Pose2D]:
        """/team/target_cloud 的點，只供除錯，不進 costmap（D50）：SEEN 與 DELIVERED，不含目前要去夾的目標。"""
        if self._memory is None:
            return []
        current = self._task.target_id if self._task and self._task.type is TaskType.GRASP_TARGET else None
        targets = self._memory.targets(TargetStatus.SEEN) + self._memory.targets(TargetStatus.DELIVERED)
        return [t.position for t in targets if t.id != current]

    @property
    def checking_home(self) -> bool:
        """回起始區到達後正在核對位置（MissionNode 這段時間要請 AMCL 原地更新）。"""
        return self._home_check_since is not None and self._machine.state is _S.NAVIGATE

    def held_target_position(self) -> Pose2D | None:
        """夾爪上目標的 map 位置（車位姿往前 held_target_offset_m）；沒夾著或停用（offset 0）時回 None。"""
        if self._held_offset_m <= 0 or not self._arm.holding():
            return None
        pose = self._io.observe().pose
        return Pose2D(pose.x + self._held_offset_m * math.cos(pose.yaw),
                      pose.y + self._held_offset_m * math.sin(pose.yaw), pose.yaw)

    # ------------------------------------------------------------------ 轉移

    def _fire(self, event: MissionEvent, now_s: float, reason: str = "") -> MissionState:
        before = self._machine.state
        after = self._machine.fire(event)
        if after is before:
            self._log(f"忽略事件 {event.name}（狀態 {before.name}）")
            return after
        self._on_exit(before, event)
        # 新狀態從下一次 tick 才開始計時：handler 可能卡住很久（grasp()、release() 等手臂），
        # 這次的 now_s 已經過時，拿它當進入時間會讓下一步一進去就 STEP_TIMEOUT（2026-12-14 Unity 任務一實跑）
        self._entered_s = None
        self._fresh = True
        self._phase_s = None
        task = f"，任務 {self._task.type.name}" if self._task and after is _S.NAVIGATE else ""
        self._log(f"{before.name} --{event.name}--> {after.name}{task}" + (f"（{reason}）" if reason else ""))
        return after

    def _on_exit(self, before: MissionState, event: MissionEvent) -> None:
        if (before in (_S.NAVIGATE, _S.APPROACH_TARGET, _S.GRASP) and self._task is not None
                and self._task.type is TaskType.GRASP_TARGET
                and event in (_E.NAV_FAILED, _E.STEP_TIMEOUT, _E.TARGET_LOST, _E.GRASP_FAILED)):
            target = self._find_target(self._task.target_id)    # 要在下面標成 GONE 之前查
            if target is not None:
                self._standoff.record_failure(target.position, self._task.goal.yaw)
        if before is _S.NAVIGATE and self._nav.status() is BehaviorStatus.RUNNING:
            self._nav.cancel()
        if before is _S.NAVIGATE and self._blind_active():
            self._io.stop()
            self._delivery.cancel()
        if before in (_S.APPROACH_TARGET, _S.CROSS_BRIDGE, _S.OPEN_DOOR, _S.RELEASE, _S.RECOVERY):
            self._io.stop()
        if event in (_E.TARGET_LOST, _E.TARGET_DROPPED):
            self._mark_gone(event)
        if before in _TASK_STATES and self._task is not None:
            self._record_task_failure(before, event)
        if event in (_E.LOCALIZATION_LOST, _E.GRASP_FAILED, _E.NAV_FAILED, _E.TARGET_LOST,
                     _E.TARGET_DROPPED, _E.BEHAVIOR_FAILED, _E.STEP_TIMEOUT, _E.SAFETY_CLEAR):
            self._recovery_cause = event

    def _mark_gone(self, event: MissionEvent) -> None:
        """跟丟或搬運中掉落：目標標成 GONE。"""
        target_id = self._held_id if event is _E.TARGET_DROPPED else (self._task.target_id if self._task else None)
        if target_id is not None and self._memory is not None:
            self._memory.mark(target_id, TargetStatus.GONE)
        if event is _E.TARGET_DROPPED:
            self._held_id = None

    def _record_task_failure(self, before: MissionState, event: MissionEvent) -> None:
        """失敗算在目前這一步的 TaskType；導航類的抓取失敗與跟丟改記在目標位置上。"""
        # 去停靠點或對位時失敗：把位置記成到不了、換目標，不算 GRASP_TARGET 失敗（組員 C 2026-12-19 決定：
        # 只算真正的抓取失敗；12/19 Unity 西北角兩次 NAV_FAILED 用完 max_failures，其他熊貓都不能夾）
        # 同一位置第 1 次只暫時跳過（同 TARGET_LOST），第 2 次才永久記成到不了（#62 A 審查：只有一個罐子時不能卡死）
        unreachable = (before in (_S.NAVIGATE, _S.APPROACH_TARGET) and self._task.type is TaskType.GRASP_TARGET
                       and event in (_E.NAV_FAILED, _E.STEP_TIMEOUT)
                       and self._nav_failed(self._task.target_id, f"{before.name} {event.name}"))
        start_forward = self._task.type is TaskType.SEARCH and self._task.goal == self._start_forward_goal
        if event in _COUNTED_FAILURES and not self._is_search_goal(self._task) and not unreachable \
                and not start_forward:
            kind = self._task.type
            self._failures[kind] = self._failures.get(kind, 0) + 1
            self._log(f"{kind.name} 失敗 {self._failures[kind]} 次（{event.name}）")
        if self._task.type is TaskType.SEARCH and event in (_E.NAV_FAILED, _E.STEP_TIMEOUT):
            self._search_finished(self._task.goal, reached=False)
        if self._task.type is TaskType.GRASP_TARGET and event is _E.TARGET_LOST:
            self._skip_lost(self._task.target_id)

    def _halt(self) -> None:
        if self._nav.status() is BehaviorStatus.RUNNING:
            self._nav.cancel()
        self._io.stop()

    # ------------------------------------------------------------------ 各狀態（回傳 (事件, 原因)）

    def _on_init(self, now_s, sensors_ready, localized):
        if not sensors_ready:
            return None, ""
        if not self._arm.move_to("HOME"):
            return _E.SENSORS_MISSING, "手臂回不到 HOME"
        return _E.SENSORS_READY, ""

    def _on_localize(self, now_s, sensors_ready, localized):
        if self._fresh:
            self._fresh = False
            self._io.stop()
            self._nav.set_initial_pose(self._localize_pose)
            self._log(f"設定初始位姿 {self._localize_pose}")
        if localized and now_s - self._entered_s >= self._localize_settle_s:
            return _E.LOCALIZED, ""
        return None, ""

    def _on_select_task(self, now_s, sensors_ready, localized):
        if self._initial_scan_pending and self._waiting_initial_scan(now_s):
            return None, ""
        self._search_pending = False
        task = self._choose()
        while task is not None and task.type is TaskType.GRASP_TARGET:
            target = self._find_target(task.target_id)
            goal = self._standoff.choose(task.goal, task.target_id, target.position if target else None)
            if goal is not None:
                task = MissionTask(task.type, goal, task.target_id, task.exit_pose)
                break
            if not self._mark_unreachable(task.target_id, "每個停靠點都規劃不到"):
                return _E.STEP_TIMEOUT, f"找不到目標 {task.target_id}"   # 不該發生：防無窮迴圈
            task = self._choose()     # 目標少一個，迴圈會結束
        if self._start_forward_pending and task is not None:
            self._start_forward_pending = False     # 只有開場第一次
            if task.type is TaskType.SEARCH:
                task = self._start_forward_task()
        self._staged = False
        if task is not None and task.type is TaskType.DELIVER_TARGET and self._delivery is not None:
            staging = self._delivery.staging_goal()
            if staging is not None:
                task = MissionTask(task.type, staging, task.target_id, task.exit_pose)
                self._staged = True
        if self._search_pending and (task is None or task.type is TaskType.RETURN_HOME):
            return None, ""     # 覆蓋搜尋暫時給不出，不能當成看完了而收尾；下一次 tick 再問
        if task is None:
            self._task = None
            return _E.ALL_DONE, "沒有下一步"
        self._task = task
        exit_text = f"，過橋出口 {task.exit_pose}" if task.exit_pose else ""
        return _E.TASK_SELECTED, f"目標點 {task.goal}{exit_text}"

    def _waiting_initial_scan(self, now_s: float) -> bool:
        """開場停著等偵測（檔頭 SELECT_TASK）；看到目標或等滿 initial_scan_s 就結束，之後不再等。"""
        waited = now_s - self._entered_s
        if waited < self._initial_scan_s and not self._has_confirmed_target():
            if self._fresh:
                self._fresh = False
                self._io.stop()
                self._log(f"開場先停著等偵測，最多 {self._initial_scan_s:.1f} s")
            return True
        self._initial_scan_pending = False
        found = "看到目標" if self._has_confirmed_target() else "沒看到目標"
        self._log(f"開場等偵測結束（{waited:.1f} s，{found}）")
        return False

    def _start_forward_task(self) -> MissionTask:
        """開場往車頭方向開 start_forward_m（檔頭 NAVIGATE），取代第一個 SEARCH。"""
        pose = self._io.observe().pose
        self._search_goal = None            # 覆蓋搜尋給的點這次不用（沒去也沒失敗，之後會再給）
        self._start_forward_goal = Pose2D(pose.x + self._start_forward_m * math.cos(pose.yaw),
                                          pose.y + self._start_forward_m * math.sin(pose.yaw), pose.yaw)
        self._log(f"開場先往前 {self._start_forward_m} m")
        return MissionTask(TaskType.SEARCH, self._start_forward_goal)

    def _on_navigate(self, now_s, sensors_ready, localized):
        task = self._task
        if self._fresh:
            self._fresh = False
            if self._delivery is not None:
                self._delivery.cancel()
            # 回起始區（RETURN_HOME）只看位置（2026-12-20 組員 C：不需要指定朝向）；橋端點與門前仍要朝向。
            # 橋入口位置要準（2026-12-21 組員 A：xy 容差 0.15 讓車停在偏西 12 cm，上坡貼到護欄）
            self._home_check_since = None
            self._home_retries = 0
            self._go_to(task)
            return None, ""
        if self._home_check_since is not None:
            return self._check_home(now_s, task)
        if task.type is TaskType.DELIVER_TARGET and not self._arm.holding():
            return _E.TARGET_DROPPED, "搬運途中夾爪顯示目標掉落"
        if task.type is TaskType.DELIVER_TARGET:
            held = self.held_target_position()
            home, radius = self._planner.home, self._release_radius_m
            if held is not None and not self._staged and math.hypot(held.x - home.x, held.y - home.y) <= radius:
                return (_ARRIVAL_EVENT[task.type],
                        f"目標 ({held.x:.2f}, {held.y:.2f}) 已在起始區內（離 home ≤ {radius} m）")
        if task.type is TaskType.RETURN_HOME and self._return_radius_m > 0:
            pose, home = self._io.observe().pose, self._planner.home
            d = math.hypot(pose.x - home.x, pose.y - home.y)
            if d <= self._return_radius_m:
                return _ARRIVAL_EVENT[task.type], f"車已在起始區內（離 home {d:.2f} m ≤ {self._return_radius_m} m）"
        if self._blind_active():
            return self._blind_step(now_s)
        if (task.type is TaskType.GRASP_TARGET and self._grasp_nav_timeout_s > 0
                and now_s - self._entered_s > self._grasp_nav_timeout_s):
            return _E.NAV_FAILED, f"去停靠點超過 {self._grasp_nav_timeout_s:.0f} s 還沒到"
        status = self._nav.status()
        if status is BehaviorStatus.FAILED:
            return _E.NAV_FAILED, ""
        if status is BehaviorStatus.SUCCEEDED and task.type is TaskType.DELIVER_TARGET and self._staged:
            self._delivery.start(now_s)
            self._log(f"到集合點 {task.goal}，盲走往 home")
            return self._blind_step(now_s)
        if status is BehaviorStatus.SUCCEEDED:
            if task.type is TaskType.SEARCH:
                self._search_finished(task.goal, reached=True)
            if task.type is TaskType.RETURN_HOME and self._home_check_s > 0:
                self._io.stop()
                self._home_check_since = now_s
                return None, ""
            return _ARRIVAL_EVENT[task.type], ""
        if task.type is TaskType.SEARCH and self._target_found():
            return _E.TARGET_FOUND, "搜尋途中看到目標"
        return None, ""

    def _go_to(self, task: MissionTask) -> None:
        home = task.type is TaskType.RETURN_HOME
        self._nav.go_to(task.goal, position_only=home,
                        precise=task.type is TaskType.BRIDGE or (home and self._home_check_s > 0))

    def _check_home(self, now_s: float, task: MissionTask):
        """回起始區到達後：停車等 AMCL 原地更新，再量離 home 多遠。"""
        self._io.stop()
        if now_s - self._home_check_since < self._home_check_s:
            return None, ""
        self._home_check_since = None
        pose, home = self._io.observe().pose, task.goal
        dist_m = math.hypot(pose.x - home.x, pose.y - home.y)
        if dist_m <= self._home_check_radius_m:
            return _E.ARRIVED_HOME, f"原地更新後離 home {dist_m * 100:.0f} cm"
        if self._home_retries >= self._home_check_max_retries:
            return _E.ARRIVED_HOME, (f"原地更新後離 home {dist_m * 100:.0f} cm（> {self._home_check_radius_m * 100:.0f} cm），"
                                     f"重試 {self._home_retries} 次用完，照樣結束")
        self._home_retries += 1
        self._log(f"原地更新後離 home {dist_m * 100:.0f} cm（> {self._home_check_radius_m * 100:.0f} cm），"
                  f"重新導航第 {self._home_retries} 次")
        self._go_to(task)
        return None, ""

    def _on_approach_target(self, now_s, sensors_ready, localized):
        if self._fresh:
            self._fresh = False
            target = self._find_target(self._task.target_id)
            if target is None:
                return _E.TARGET_LOST, f"TargetMemory 裡沒有目標 {self._task.target_id}"
            self._approach.reset(target.position)
        status = self._step_behavior(self._approach)
        if status is BehaviorStatus.SUCCEEDED:
            return _E.ALIGNED, ""
        if status is BehaviorStatus.FAILED:
            return _E.TARGET_LOST, "TargetApproach 失敗"
        return None, ""

    def _on_grasp(self, now_s, sensors_ready, localized):
        self._io.stop()
        if not self._arm.grasp():
            return _E.GRASP_FAILED, "夾爪幾乎全合或手臂沒到位"
        self._held_id = self._task.target_id
        if self._memory is not None and self._held_id is not None:
            self._memory.mark(self._held_id, TargetStatus.TAKEN)
        return _E.GRASP_OK, ""

    def _on_release(self, now_s, sensors_ready, localized):
        if self._fresh:
            self._fresh = False
            self._io.stop()
            if not self._arm.release():
                # 圖上沒有 RELEASE 的失敗事件，用 ACTIVE 的 STEP_TIMEOUT 立刻進 RECOVERY（算 DELIVER_TARGET 失敗）；
                # _held_id 保留：之後重選 DELIVER_TARGET，若夾爪已經是空的就會 TARGET_DROPPED
                return _E.STEP_TIMEOUT, "release() 失敗"
            if self._memory is not None and self._held_id is not None:
                self._memory.mark(self._held_id, TargetStatus.DELIVERED)
            self._held_id = None
            self._phase_s = now_s
        if self._phase_s is None:
            return None, ""
        if now_s - self._phase_s < self._release_backup_s:
            self._send(Command(v_mps=-self._release_backup_mps))
            return None, ""
        self._io.stop()
        return _E.RELEASED, ""

    def _on_cross_bridge(self, now_s, sensors_ready, localized):
        if self._bridge is None:
            return _E.BEHAVIOR_FAILED, "沒有 BridgeCrossing（B，S04）"
        if self._fresh:
            self._fresh = False
            if self._bridge_arm_pose and not self._arm.move_to(self._bridge_arm_pose):
                return _E.BEHAVIOR_FAILED, f"手臂到不了 {self._bridge_arm_pose}，不上橋"
            self._bridge.reset(self._task.goal, self._task.exit_pose)
        status = self._step_behavior(self._bridge)
        if status is BehaviorStatus.SUCCEEDED:
            self._completed.add(TaskType.BRIDGE)
            self._io.stop()
            if self._bridge_arm_pose and not self._arm.move_to("HOME"):
                self._log("下橋後手臂回不到 HOME，之後的任務會再試一次")
            self._localize_pose = self._task.exit_pose
            return _E.BEHAVIOR_DONE, "過橋完成，在橋出口重設 AMCL（D11）"
        if status is BehaviorStatus.FAILED:
            return _E.BEHAVIOR_FAILED, "BridgeCrossing 失敗"
        return None, ""

    def _on_open_door(self, now_s, sensors_ready, localized):
        if self._door is None:
            return _E.BEHAVIOR_FAILED, "沒有 DoorOpening（C，S09）"
        if self._fresh:
            self._fresh = False
            self._door.reset()
        status = self._step_behavior(self._door)
        if status is BehaviorStatus.SUCCEEDED:
            self._completed.add(TaskType.DOOR)
            return _E.BEHAVIOR_DONE, ""
        if status is BehaviorStatus.FAILED:
            return _E.BEHAVIOR_FAILED, "DoorOpening 失敗"
        return None, ""

    def _on_recovery(self, now_s, sensors_ready, localized):
        cause = self._recovery_cause
        if self._fresh:
            self._fresh = False
            self._io.stop()
            self._costmaps_cleared = False
            self._clear_wait_since = None
            if cause is _E.GRASP_FAILED and self._held_id is None:
                self._arm.move_to("HOME")
            self._phase_s = now_s
            if cause is _E.SAFETY_CLEAR:
                return _E.RECOVERED, "急停解除，不自動後退"
        if self._costmaps_cleared:
            return self._wait_costmaps(now_s)
        if cause is _E.LOCALIZATION_LOST:
            if localized:
                return self._finish_recovery(now_s, "定位收斂")
            self._send(Command(w_radps=self._recovery_turn_radps))
            return None, ""
        if now_s - self._phase_s < self._recovery_backup_s:
            self._send(Command(v_mps=-self._recovery_backup_mps))
            return None, ""
        return self._finish_recovery(now_s, "")

    def _finish_recovery(self, now_s: float, reason: str):
        """停車、清除 costmap（檔頭 RECOVERY）；不用清或剩下的時間不夠等時直接 RECOVERED。"""
        self._io.stop()
        left = self._entered_s + self._machine.timeout_s(_S.RECOVERY) - now_s
        if not 0 < self._recovery_clear_wait_s < left - _CLEAR_CALL_MARGIN_S:
            return _E.RECOVERED, reason
        self._costmaps_cleared = True
        if self._nav.clear_costmaps():
            self._log(f"已清除 costmap，停車等 {self._recovery_clear_wait_s:.1f} s 重新標記")
        else:
            self._log("costmap 沒有清除（Nav2 服務沒回應），照原本的 costmap 繼續")
        return None, ""

    def _wait_costmaps(self, now_s: float):
        # 從清除後的第一次 tick 起算：清除會等服務回應，那次 tick 的 now_s 已經過時
        if self._clear_wait_since is None:
            self._clear_wait_since = now_s
        if now_s - self._clear_wait_since < self._recovery_clear_wait_s:
            return None, ""
        return _E.RECOVERED, "costmap 已清除"

    # ------------------------------------------------------------------ 工具

    def _choose(self, with_search: bool = True) -> MissionTask | None:
        """SELECT_TASK 與搜尋途中都用同一組參數問 TaskPlanner，兩邊的判斷才會一致。

        with_search=False（搜尋途中只問會不會改去夾）：不問覆蓋搜尋，免得每次都查一輪路徑長度。
        """
        targets = []
        if self._memory is not None:
            targets = (self._history.selectable(self._memory.targets(TargetStatus.SEEN), self._now_s)
                       + self._memory.targets(TargetStatus.DELIVERED))
        pose = self._io.observe().pose
        search_goal = None
        if with_search and self._search is not None:
            search_goal = lambda: self._next_search_goal(pose)  # noqa: E731
        return self._planner.choose(
            pose, self._held_id is not None, targets,
            set(self._completed), set(self._visited), dict(self._failures), search_goal,
        )

    def _next_search_goal(self, pose: Pose2D) -> Pose2D | None:
        self._search_goal = None
        try:
            goal = self._search.next_goal(pose, self._nav.path_length)
        except RuntimeError as error:   # 含 NoPathError：地圖或相機還沒到、候選都規劃不到路
            self._search_pending = True
            self._log(f"覆蓋搜尋暫時給不出目標：{error}")
            return None
        if goal is None:
            self._log("覆蓋搜尋：沒有值得再看的地方")
        self._search_goal = goal
        return goal

    def _is_search_goal(self, task: MissionTask) -> bool:
        """這個 SEARCH 任務是覆蓋搜尋給的點（不是視點）。"""
        return (task.type is TaskType.SEARCH and self._search is not None
                and self._search_goal is not None and task.goal == self._search_goal)

    def _blind_active(self) -> bool:
        return self._delivery is not None and self._delivery.active()

    def _blind_step(self, now_s: float):
        cmd, event, reason = self._delivery.step(now_s, self.held_target_position())
        if cmd is not None:
            self._send(cmd)
        return event, reason

    def _search_finished(self, goal: Pose2D, reached: bool) -> None:
        """SEARCH 結束（抵達或失敗）：覆蓋搜尋的點告訴 CoverageSearch，視點記成去過。"""
        if goal == self._start_forward_goal:
            return      # 開場往前：不是視點也不是覆蓋點
        if self._search is not None and goal == self._search_goal:
            if reached:
                self._search.done(goal)
            else:
                self._search.fail(goal, False, 0)
            self._search_goal = None
            return
        self._visited.add(self._planner.viewpoints.index(goal))

    def _has_confirmed_target(self) -> bool:
        """記憶裡有沒有看到 min_hits 次以上、沒被記成到不了的 SEEN 目標（不問 TaskPlanner，便宜）。"""
        return any(t.hits >= self._planner.min_hits and not self._history.is_unreachable(t.position)
                   for t in self._memory.targets(TargetStatus.SEEN))

    def _target_found(self) -> bool:
        """搜尋途中 TaskPlanner 會不會改選 GRASP_TARGET。

        先用便宜的條件篩（有 hits ≥ min_hits 的 SEEN 目標、GRASP_TARGET 沒停用），篩過才問 TaskPlanner：
        choose() 之後可能要查 Nav2 的路徑長度（S23），不能每 0.1 s 都問。
        """
        if self._memory is None or TaskType.GRASP_TARGET not in self._planner.profile.allowed():
            return False
        if self._failures.get(TaskType.GRASP_TARGET, 0) >= self._planner.max_failures:
            return False
        if not any(t.hits >= self._planner.min_hits for t in self._memory.targets(TargetStatus.SEEN)):
            return False
        task = self._choose(with_search=False)
        return task is not None and task.type is TaskType.GRASP_TARGET

    def _nav_busy(self) -> bool:
        """D05：Nav2 還在動（例如剛 cancel）時行為不送速度。"""
        if self._nav.status() is BehaviorStatus.RUNNING:
            self._io.stop()
            return True
        return False

    def _step_behavior(self, behavior) -> BehaviorStatus:
        if self._nav_busy():
            return BehaviorStatus.RUNNING
        obs = self._io.observe()
        cmd, status = behavior.step(obs)
        if behavior is self._bridge and obs.stamp_s - self._diag_s >= 1.0:
            # N04：過橋控制器的輸入與輸出每秒一行（2026-12-20 實跑錄到的指令和離線重播對不上，要直接看它當時看到什麼）
            self._diag_s = obs.stamp_s
            odom = "無" if obs.odom_yaw_rad is None else f"{math.degrees(obs.odom_yaw_rad):+.1f}°"
            self._log(f"過橋 pose=({obs.pose.x:.2f}, {obs.pose.y:.2f}, {math.degrees(obs.pose.yaw):+.1f}°) odom_yaw={odom} "
                      f"→ v={cmd.v_mps:.2f} w={cmd.w_radps:+.2f} {status.name}")
        if status is BehaviorStatus.RUNNING:
            self._io.send(self._gate.filter(cmd, obs))
            return status
        # 結束時不再移動底盤，但最後一步的手臂姿態（例如開門完成回 HOME）仍要送
        if cmd.arm_pose is not None:
            self._io.send(Command(arm_pose=cmd.arm_pose))
        self._io.stop()
        return status

    def _send(self, cmd: Command) -> None:
        if self._nav_busy():
            return
        self._io.send(self._gate.filter(cmd, self._io.observe()))

    def _mark_unreachable(self, target_id: int | None, reason: str) -> bool:
        target = self._find_target(target_id)
        if target is None:
            return False
        self._history.mark_unreachable(target.position)
        self._log(f"目標 {target_id} {target.position} 記成到不了（{reason}），改選其他目標")
        return True

    def _nav_failed(self, target_id: int | None, reason: str) -> bool:
        """去停靠點或對位失敗：同一位置第 1 次暫時跳過，第 2 次記成到不了。找不到目標回 False（照舊計數）。"""
        target = self._find_target(target_id)
        if target is None:
            return False
        pos = target.position
        if self._history.nav_failed(pos, self._now_s):
            self._log(f"目標 {target_id} {pos} 記成到不了（{reason}，同一位置第 2 次），改選其他目標")
            return True
        self._log(f"目標 {target_id} {pos} {reason}，{SKIP_LOST_S:.0f} s 內有別的目標時先跳過（再失敗一次就記成到不了）")
        return True

    def _skip_lost(self, target_id: int | None) -> None:
        target = self._find_target(target_id)
        if target is None and self._memory is not None:   # TARGET_LOST 時已先標成 GONE
            target = next((t for t in self._memory.targets(TargetStatus.GONE) if t.id == target_id), None)
        if target is None:
            return
        self._history.skip(target.position, self._now_s)
        self._log(f"目標 {target_id} {target.position} 跟丟，{SKIP_LOST_S:.0f} s 內有別的目標時先跳過")

    def _find_target(self, target_id: int | None):
        if self._memory is None or target_id is None:
            return None
        for status in (TargetStatus.SEEN, TargetStatus.TAKEN):
            for target in self._memory.targets(status):
                if target.id == target_id:
                    return target
        return None
