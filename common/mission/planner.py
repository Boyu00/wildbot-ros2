"""下一步規則（C）：對應 diagrams/class_mission.puml 的 MissionProfile、MissionTask、TaskPlanner，
規則見 docs/01_系統運作流程.md 階段 4。

一次只跑一個任務；TaskPlanner 只依固定規則決定同一任務內的下一步，不評估效用或剩餘時間。
choose() 回傳 None 代表沒有下一步，MissionNode 送 ALL_DONE。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable

from common.behaviors.bridge import BridgeCrossing
from common.types import Pose2D
from common.world import TargetStatus, TrackedTarget


class TaskType(Enum):
    GRASP_TARGET = "GRASP_TARGET"
    DELIVER_TARGET = "DELIVER_TARGET"
    BRIDGE = "BRIDGE"
    DOOR = "DOOR"
    SEARCH = "SEARCH"
    RETURN_HOME = "RETURN_HOME"


_TASK1 = frozenset(
    {TaskType.SEARCH, TaskType.GRASP_TARGET, TaskType.DELIVER_TARGET, TaskType.RETURN_HOME}
)
_TASK2 = frozenset({TaskType.BRIDGE, TaskType.RETURN_HOME})
_TASK3 = frozenset({TaskType.DOOR})


class MissionProfile(Enum):
    """launch 參數 mission_profile 的值，例如 MissionProfile("sim_task1")。"""

    SIM_TASK1 = "sim_task1"
    SIM_TASK2 = "sim_task2"
    SIM_TASK3 = "sim_task3"
    FIELD_TASK1 = "field_task1"
    FIELD_TASK2 = "field_task2"
    FIELD_TASK3 = "field_task3"

    def allowed(self) -> set[TaskType]:
        if self in (MissionProfile.SIM_TASK1, MissionProfile.FIELD_TASK1):
            return set(_TASK1)
        if self in (MissionProfile.SIM_TASK2, MissionProfile.FIELD_TASK2):
            return set(_TASK2)
        return set(_TASK3)


@dataclass(frozen=True)
class MissionTask:
    """下一步：Nav2 的目標點 goal；GRASP_TARGET 時 target_id 是 TrackedTarget.id，其他為 None。

    SEARCH 的 goal 就是 TaskPlanner.viewpoints 中的一個元素；MissionNode 以
    viewpoints.index(goal) 取得視點編號，抵達後加進 visited_viewpoints。
    """

    type: TaskType
    goal: Pose2D
    target_id: int | None = None
    exit_pose: Pose2D | None = None      # BRIDGE：過橋要抵達的另一端


def parse_start_pose(text: str) -> Pose2D | None:
    """開機寫死的初始位姿 "x,y,yaw_deg"（map 座標）；空字串＝沒指定，LOCALIZE 用 home。起點不只一個時由人輸入（N04）。"""
    if not text.strip():
        return None
    parts = [p.strip() for p in text.split(",")]
    if len(parts) != 3:
        raise ValueError(f"start_pose 要寫成 \"x,y,yaw_deg\"，收到 {text!r}")
    x, y, yaw_deg = (float(p) for p in parts)
    if not all(math.isfinite(v) for v in (x, y, yaw_deg)):
        raise ValueError(f"start_pose 必須是有限數字，收到 {text!r}")
    return Pose2D(x, y, math.radians(yaw_deg))


def _distance(a: Pose2D, b: Pose2D) -> float:
    return math.hypot(a.x - b.x, a.y - b.y)


@dataclass(kw_only=True)
class TaskPlanner:
    """下一步規則。

    - profile：限制可選的 TaskType（MissionProfile.allowed()）。
    - target_count：任務一要送回幾個目標（sim_task1＝1、field_task1＝5，見 docs/01 階段 4）。
    - max_failures：同一類失敗幾次後停用該類（docs/01 寫 2）；TARGET_LOST 不算，由 MissionNode 決定不累加。
    - min_hits：SEEN 目標至少被看到幾次才會優先被選去夾，減少誤判（例如背景誤判、只出現一兩幀的框）；
      次數不夠的目標等搜尋視點都去過（或 SEARCH 停用）後才回頭確認。
    - home、home_radius_m：起始區中心與半徑；DELIVER_TARGET、RETURN_HOME 的目標點。
    - deliver：DELIVER_TARGET 的停車點（車停在起始區外、車頭朝內，手臂往前放下時目標落在區內）；None＝用 home。
    - viewpoints：任務一的搜尋視點，依清單順序去。
    - bridge_ends：任務二的兩個橋端，不分入口出口；選任務時離目前位姿近的一端當入口。
    - door_front：任務三的門前點。
    - standoff_m：GRASP_TARGET 的停靠點與目標的距離；停靠點在車到目標的連線上、車頭朝向目標。

    數值一律由呼叫端（MissionNode 讀設定檔）給，這裡不放預設值，避免同一數值寫兩處。
    """

    profile: MissionProfile
    target_count: int
    max_failures: int
    min_hits: int
    home: Pose2D
    home_radius_m: float
    viewpoints: list[Pose2D] = field(default_factory=list)
    bridge_ends: tuple[Pose2D, Pose2D] | None = None
    door_front: Pose2D | None = None
    standoff_m: float = field(default=math.nan)
    deliver: Pose2D | None = None

    def __post_init__(self) -> None:
        allowed = self.profile.allowed()
        if TaskType.BRIDGE in allowed and self.bridge_ends is None:
            raise ValueError(f"{self.profile.value} 需要 bridge_ends")
        if TaskType.DOOR in allowed and self.door_front is None:
            raise ValueError(f"{self.profile.value} 需要 door_front")
        if self.target_count < 1:
            raise ValueError("target_count 必須 ≥ 1")
        if not self.home_radius_m >= 0:
            raise ValueError("home_radius_m 必須 ≥ 0")
        if len(set(self.viewpoints)) != len(self.viewpoints):
            raise ValueError("viewpoints 不可重複（MissionNode 以 viewpoints.index(goal) 取編號）")
        if self.min_hits < 1:
            raise ValueError("min_hits 必須 ≥ 1")
        if self.max_failures < 1:
            raise ValueError("max_failures 必須 ≥ 1")
        if TaskType.GRASP_TARGET in allowed and not self.standoff_m >= 0:
            raise ValueError(f"{self.profile.value} 需要 standoff_m ≥ 0")

    def choose(
        self,
        pose: Pose2D,
        holding: bool,
        targets: list[TrackedTarget],
        completed: set[TaskType],
        visited_viewpoints: set[int],
        failures: dict[TaskType, int],
        search_goal: Callable[[], Pose2D | None] | None = None,
    ) -> MissionTask | None:
        """targets 要含 SEEN 與 DELIVERED（用來數已送回幾個）；其他狀態的目標不會被選。

        search_goal（S23）：輪到 SEARCH 時才呼叫，回傳覆蓋搜尋的下一個點；回 None（看完了或暫時給不出）
        就改用還沒去過的 viewpoints（備案，5 次試跑通過前保留）。可能要查路徑長度，所以只在需要時呼叫。
        """
        allowed = self.profile.allowed()

        def usable(task_type: TaskType) -> bool:
            return task_type in allowed and failures.get(task_type, 0) < self.max_failures

        # 任務一：夾著 → 送回；已送夠 → 收尾；最近的 SEEN 目標（hits ≥ min_hits）；覆蓋搜尋的點或沒去過的搜尋視點；
        # 視點用完後才選次數不夠的 SEEN 目標
        if holding and usable(TaskType.DELIVER_TARGET):
            return MissionTask(TaskType.DELIVER_TARGET, self.deliver if self.deliver is not None else self.home)
        delivered = sum(1 for t in targets if t.status is TargetStatus.DELIVERED)
        if TaskType.GRASP_TARGET in allowed and not holding and delivered < self.target_count:
            # 起始區裡的是已送回的：TargetMemory 不在區內建目標，但建好的目標位置更新後可能移進來
            seen = [t for t in targets if t.status is TargetStatus.SEEN
                    and _distance(t.position, self.home) > self.home_radius_m]
            confirmed = [t for t in seen if t.hits >= self.min_hits]
            unconfirmed = [t for t in seen if t.hits < self.min_hits]
            if confirmed and usable(TaskType.GRASP_TARGET):
                return self._grasp(pose, confirmed)
            if usable(TaskType.SEARCH):
                goal = search_goal() if search_goal is not None else None
                if goal is not None:
                    return MissionTask(TaskType.SEARCH, goal)
                for index, viewpoint in enumerate(self.viewpoints):
                    if index not in visited_viewpoints:
                        return MissionTask(TaskType.SEARCH, viewpoint)
            # 沒有視點可去了：回頭確認次數不夠的目標；誤判的話到了看不到 → TARGET_LOST → GONE
            if unconfirmed and usable(TaskType.GRASP_TARGET):
                return self._grasp(pose, unconfirmed)

        # 任務二、三：做完（在 completed 裡）就不重選
        if usable(TaskType.BRIDGE) and TaskType.BRIDGE not in completed:
            entry, exit_pose = BridgeCrossing.nearest_ends(pose, *self.bridge_ends)
            return MissionTask(TaskType.BRIDGE, entry, exit_pose=exit_pose)
        if usable(TaskType.DOOR) and TaskType.DOOR not in completed:
            return MissionTask(TaskType.DOOR, self.door_front)

        # 收尾：含 RETURN_HOME 而且不在起始區 → 回起始區；否則沒有下一步（ALL_DONE）
        if usable(TaskType.RETURN_HOME) and _distance(pose, self.home) > self.home_radius_m:
            return MissionTask(TaskType.RETURN_HOME, self.home)
        return None

    def _grasp(self, pose: Pose2D, candidates: list[TrackedTarget]) -> MissionTask:
        nearest = min(candidates, key=lambda t: (_distance(pose, t.position), t.id))
        return MissionTask(
            TaskType.GRASP_TARGET, self._standoff(pose, nearest.position), nearest.id
        )

    def _standoff(self, pose: Pose2D, target: Pose2D) -> Pose2D:
        dx, dy = target.x - pose.x, target.y - pose.y
        dist = math.hypot(dx, dy)
        if dist <= self.standoff_m:
            # 已經在停靠距離內：原地轉向目標（距離為 0 時保持原朝向）
            yaw = math.atan2(dy, dx) if dist > 0 else pose.yaw
            return Pose2D(pose.x, pose.y, yaw)
        yaw = math.atan2(dy, dx)
        return Pose2D(
            target.x - self.standoff_m * math.cos(yaw),
            target.y - self.standoff_m * math.sin(yaw),
            yaw,
        )
