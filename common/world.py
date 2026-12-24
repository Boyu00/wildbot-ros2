"""目標記憶：記住在 map 上看過的目標，對應 class_mission.puml 的 common.world 套件（負責人：A）。

決策 D50：由 MissionNode 持有、合併半徑 0.15 m；相距 0.2 m 的兩個目標不可合併。
已送回起始區的目標標成 DELIVERED：不再選為目標，但仍保留，也放進除錯用的 /team/target_cloud。
"""
from __future__ import annotations

import enum
import math
from dataclasses import dataclass

from common.types import Pose2D

# 位置以加權平均更新；權重上限讓目標被推動後仍能在幾次觀測內跟上新位置
_MAX_AVERAGE_WEIGHT = 10


class TargetStatus(enum.Enum):
    SEEN = "SEEN"
    TAKEN = "TAKEN"
    DELIVERED = "DELIVERED"
    GONE = "GONE"


@dataclass
class TrackedTarget:
    id: int
    label: str
    position: Pose2D
    hits: int
    last_seen_s: float
    status: TargetStatus


class TargetMemory:
    """在 map 座標記住目標。

    update() 的規則：
    - 每個新點找同一類別、狀態不是 GONE、距離 ≤ merge_radius_m 的最近目標，找到就更新位置；
      同一次 update 裡一個目標最多配到一個點（同一幀的兩個點是兩個不同的物體）。
    - 配不到時建立新的 SEEN 目標；但點落在起始區（home 半徑 home_radius_m 內）時不建立，
      因為起始區裡的目標是已送回的，不能再被選去夾。
    """

    def __init__(self, merge_radius_m: float, home: Pose2D, home_radius_m: float) -> None:
        if merge_radius_m <= 0:
            raise ValueError("merge_radius_m 必須大於 0")
        if home_radius_m < 0:
            raise ValueError("home_radius_m 不可為負")
        self.merge_radius_m = merge_radius_m
        self.home = home
        self.home_radius_m = home_radius_m
        self._targets: dict[int, TrackedTarget] = {}
        self._next_id = 0

    def update(self, label: str, points: list[Pose2D], stamp_s: float, ignore_near: Pose2D | None = None) -> None:
        """ignore_near：夾爪上目標的位置（夾著東西時由 MissionNode 給）；離它 merge_radius_m 內的點丟掉，
        不合併也不建新目標。2026-12-20 實車：夾著的罐子全程被偵測到，建成跟著車走的 SEEN 目標，放下後又被選去夾。"""
        if ignore_near is not None:
            points = [p for p in points if _distance(p, ignore_near) > self.merge_radius_m]
        candidates = [t for t in self._targets.values()
                      if t.label == label and t.status is not TargetStatus.GONE]
        # 所有（點, 目標）配對依距離由近到遠貪婪配對，避免點的順序影響結果
        pairs = []
        for i, p in enumerate(points):
            for t in candidates:
                d = _distance(p, t.position)
                if d <= self.merge_radius_m:
                    pairs.append((d, i, t.id))
        pairs.sort()
        used_points: set[int] = set()
        used_targets: set[int] = set()
        for _, i, tid in pairs:
            if i in used_points or tid in used_targets:
                continue
            used_points.add(i)
            used_targets.add(tid)
            self._merge(self._targets[tid], points[i], stamp_s)
        for i, p in enumerate(points):
            if i in used_points or self._in_home(p):
                continue
            self._targets[self._next_id] = TrackedTarget(
                id=self._next_id, label=label, position=Pose2D(p.x, p.y, 0.0),
                hits=1, last_seen_s=stamp_s, status=TargetStatus.SEEN)
            self._next_id += 1

    def targets(self, status: TargetStatus) -> list[TrackedTarget]:
        return [t for _, t in sorted(self._targets.items()) if t.status is status]

    def mark(self, target_id: int, status: TargetStatus) -> None:
        if target_id not in self._targets:
            raise KeyError(f"沒有編號 {target_id} 的目標")
        self._targets[target_id].status = status

    def _in_home(self, p: Pose2D) -> bool:
        return _distance(p, self.home) <= self.home_radius_m

    @staticmethod
    def _merge(t: TrackedTarget, p: Pose2D, stamp_s: float) -> None:
        w = min(t.hits, _MAX_AVERAGE_WEIGHT)
        t.position = Pose2D(t.position.x + (p.x - t.position.x) / (w + 1),
                            t.position.y + (p.y - t.position.y) / (w + 1), 0.0)
        t.hits += 1
        t.last_seen_s = max(t.last_seen_s, stamp_s)


def _distance(a: Pose2D, b: Pose2D) -> float:
    return math.hypot(a.x - b.x, a.y - b.y)
