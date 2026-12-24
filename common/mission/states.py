"""任務狀態機（C）：對應 diagrams/state_mission_fsm.puml。

MissionState、MissionEvent、TRANSITIONS 必須與圖逐字一致（tests/test_mission_states.py 直接解析
.puml 比對；P02 完成後再由 tools/check_diagrams.py 檢查）。改狀態機的順序：先改圖、產生 PNG，再改這裡。

MissionMachine 只管「哪個事件把哪個狀態帶到哪個狀態」，不讀時鐘、不碰 ROS：
MissionNode 記下進入狀態的時間，超過 timeout_s(state) 就 fire(STEP_TIMEOUT)。
"""
from __future__ import annotations

import math
from enum import Enum


class MissionState(Enum):
    INIT = "INIT"
    LOCALIZE = "LOCALIZE"
    SELECT_TASK = "SELECT_TASK"
    NAVIGATE = "NAVIGATE"
    APPROACH_TARGET = "APPROACH_TARGET"
    GRASP = "GRASP"
    RELEASE = "RELEASE"
    CROSS_BRIDGE = "CROSS_BRIDGE"
    OPEN_DOOR = "OPEN_DOOR"
    RECOVERY = "RECOVERY"
    ESTOP = "ESTOP"
    DONE = "DONE"


class MissionEvent(Enum):
    SENSORS_READY = "SENSORS_READY"
    SENSORS_MISSING = "SENSORS_MISSING"
    LOCALIZED = "LOCALIZED"
    TASK_SELECTED = "TASK_SELECTED"
    ALL_DONE = "ALL_DONE"
    ARRIVED_TARGET = "ARRIVED_TARGET"
    ARRIVED_HOME_WITH_TARGET = "ARRIVED_HOME_WITH_TARGET"
    ARRIVED_BRIDGE = "ARRIVED_BRIDGE"
    ARRIVED_DOOR = "ARRIVED_DOOR"
    ARRIVED_VIEWPOINT = "ARRIVED_VIEWPOINT"
    TARGET_FOUND = "TARGET_FOUND"
    ARRIVED_HOME = "ARRIVED_HOME"
    ALIGNED = "ALIGNED"
    GRASP_OK = "GRASP_OK"
    RELEASED = "RELEASED"
    BEHAVIOR_DONE = "BEHAVIOR_DONE"
    NAV_FAILED = "NAV_FAILED"
    TARGET_DROPPED = "TARGET_DROPPED"
    TARGET_LOST = "TARGET_LOST"
    GRASP_FAILED = "GRASP_FAILED"
    BEHAVIOR_FAILED = "BEHAVIOR_FAILED"
    STEP_TIMEOUT = "STEP_TIMEOUT"
    LOCALIZATION_LOST = "LOCALIZATION_LOST"
    SAFETY_STOP = "SAFETY_STOP"
    SAFETY_CLEAR = "SAFETY_CLEAR"
    RECOVERED = "RECOVERED"


_S = MissionState
_E = MissionEvent

# 圖中的 ACTIVE 群組；群組本身不是 MissionState 成員
_ACTIVE = (
    _S.SELECT_TASK,
    _S.NAVIGATE,
    _S.APPROACH_TARGET,
    _S.GRASP,
    _S.RELEASE,
    _S.CROSS_BRIDGE,
    _S.OPEN_DOOR,
)

# (目前狀態, 事件) → 下一個狀態；順序與 state_mission_fsm.puml 相同
TRANSITIONS: dict[tuple[MissionState, MissionEvent], MissionState] = {
    (_S.INIT, _E.SENSORS_READY): _S.LOCALIZE,
    # ACTIVE 內部
    (_S.SELECT_TASK, _E.TASK_SELECTED): _S.NAVIGATE,
    (_S.NAVIGATE, _E.ARRIVED_TARGET): _S.APPROACH_TARGET,
    (_S.NAVIGATE, _E.ARRIVED_HOME_WITH_TARGET): _S.RELEASE,
    (_S.NAVIGATE, _E.ARRIVED_BRIDGE): _S.CROSS_BRIDGE,
    (_S.NAVIGATE, _E.ARRIVED_DOOR): _S.OPEN_DOOR,
    (_S.NAVIGATE, _E.ARRIVED_VIEWPOINT): _S.SELECT_TASK,
    (_S.NAVIGATE, _E.TARGET_FOUND): _S.SELECT_TASK,
    (_S.APPROACH_TARGET, _E.ALIGNED): _S.GRASP,
    (_S.GRASP, _E.GRASP_OK): _S.SELECT_TASK,
    (_S.RELEASE, _E.RELEASED): _S.SELECT_TASK,
    (_S.OPEN_DOOR, _E.BEHAVIOR_DONE): _S.SELECT_TASK,
    # ACTIVE 外部
    (_S.LOCALIZE, _E.LOCALIZED): _S.SELECT_TASK,
    (_S.LOCALIZE, _E.STEP_TIMEOUT): _S.DONE,
    (_S.CROSS_BRIDGE, _E.BEHAVIOR_DONE): _S.LOCALIZE,
    (_S.INIT, _E.SENSORS_MISSING): _S.DONE,
    # 還沒定位就急停：解除後不能跳過 LOCALIZE，直接結束等人重新啟動
    (_S.INIT, _E.SAFETY_STOP): _S.DONE,
    (_S.LOCALIZE, _E.SAFETY_STOP): _S.DONE,
    (_S.SELECT_TASK, _E.ALL_DONE): _S.DONE,
    (_S.NAVIGATE, _E.ARRIVED_HOME): _S.DONE,
    (_S.NAVIGATE, _E.NAV_FAILED): _S.RECOVERY,
    (_S.NAVIGATE, _E.TARGET_DROPPED): _S.RECOVERY,
    (_S.APPROACH_TARGET, _E.TARGET_LOST): _S.RECOVERY,
    (_S.GRASP, _E.GRASP_FAILED): _S.RECOVERY,
    (_S.CROSS_BRIDGE, _E.BEHAVIOR_FAILED): _S.RECOVERY,
    (_S.OPEN_DOOR, _E.BEHAVIOR_FAILED): _S.RECOVERY,
    # ACTIVE --> RECOVERY : STEP_TIMEOUT；ACTIVE --> ESTOP : SAFETY_STOP
    **{(state, _E.STEP_TIMEOUT): _S.RECOVERY for state in _ACTIVE},
    # LOCALIZATION_LOST：OPEN_DOOR 除外（推門時 AMCL 必然發散，DoorOpening 不用地圖位姿）
    **{(state, _E.LOCALIZATION_LOST): _S.RECOVERY for state in _ACTIVE if state is not _S.OPEN_DOOR},
    **{(state, _E.SAFETY_STOP): _S.ESTOP for state in _ACTIVE},
    (_S.RECOVERY, _E.RECOVERED): _S.SELECT_TASK,
    (_S.RECOVERY, _E.STEP_TIMEOUT): _S.DONE,
    (_S.RECOVERY, _E.SAFETY_STOP): _S.ESTOP,
    (_S.ESTOP, _E.SAFETY_CLEAR): _S.RECOVERY,
}

# 每個狀態的逾時（s）。初值，尚未實測：由 M05、S09、S13、N0x 的試跑調整。
# CROSS_BRIDGE、OPEN_DOOR 的行為另有 BridgeParams.timeout_s、DoorParams.timeout_s（逾時回 BEHAVIOR_FAILED），
# 這裡只是行為卡住時的後備，要比行為本身的逾時長。
# INIT 圖上沒有 STEP_TIMEOUT 轉移：INIT 逾時代表感測器沒到齊，MissionNode 改送 SENSORS_MISSING。
# ESTOP 等人解除、DONE 是終點，兩者不逾時（math.inf）。
DEFAULT_TIMEOUTS_S: dict[MissionState, float] = {
    _S.INIT: 30.0,
    _S.LOCALIZE: 30.0,
    _S.SELECT_TASK: 5.0,
    _S.NAVIGATE: 120.0,
    _S.APPROACH_TARGET: 45.0,
    _S.GRASP: 30.0,
    _S.RELEASE: 30.0,
    _S.CROSS_BRIDGE: 120.0,
    _S.OPEN_DOOR: 120.0,
    _S.RECOVERY: 30.0,
    _S.ESTOP: math.inf,
    _S.DONE: math.inf,
}


class MissionMachine:
    """任務狀態機。不合法的事件（例如狀態已變後才到的導航結果）不改狀態，fire() 回傳原狀態。"""

    def __init__(
        self,
        timeouts_s: dict[MissionState, float] | None = None,
        state: MissionState = MissionState.INIT,
    ) -> None:
        merged = dict(DEFAULT_TIMEOUTS_S)
        if timeouts_s:
            merged.update(timeouts_s)
        for st, value in merged.items():
            if not value > 0:
                raise ValueError(f"{st.name} 的逾時必須 > 0，收到 {value}")
        self._timeouts_s = merged
        self.state = state

    def fire(self, event: MissionEvent) -> MissionState:
        self.state = TRANSITIONS.get((self.state, event), self.state)
        return self.state

    def timeout_s(self, state: MissionState) -> float:
        return self._timeouts_s[state]
