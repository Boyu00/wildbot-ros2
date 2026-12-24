"""目標的失敗紀錄（C，M05）：對應 diagrams/class_mission.puml 的 TargetHistory。

MissionRunner 用它決定哪些 SEEN 目標先不選。只記位置，不記目標編號：同一個物體重新建立的目標編號會變。
規則（組員 C 2026-12-19、#62 A 的審查意見）：
- 停靠點全部規劃不到 → 到不了，之後不再選。
- 去停靠點或對位失敗：同一位置第 1 次暫時跳過，第 2 次才記成到不了（只有一個罐子時不能卡死）。
- 跟丟（TARGET_LOST）→ 暫時跳過。暫時跳過的只在還有別的可選時才讓開，過了 SKIP_LOST_S 就重新允許。
"""
from __future__ import annotations

import math

from common.types import Pose2D
from common.world import TrackedTarget

# 這個半徑內當成同一個位置（大於 TargetMemory 的 merge_radius_m，同一個物體重新建立的目標也會被濾掉）
SAME_SPOT_RADIUS_M = 0.3
# 暫時跳過多久（s）
SKIP_LOST_S = 60.0


def same_spot(a: Pose2D, b: Pose2D) -> bool:
    return math.hypot(a.x - b.x, a.y - b.y) <= SAME_SPOT_RADIUS_M


class TargetHistory:
    def __init__(self) -> None:
        self._unreachable: list[Pose2D] = []             # 停靠點規劃不到，或第 2 次導航失敗
        self._nav_failed: list[Pose2D] = []              # 去停靠點／對位失敗過一次
        self._skipped: list[tuple[Pose2D, float]] = []   # 暫時跳過的位置與記下的時間

    def mark_unreachable(self, position: Pose2D) -> None:
        self._unreachable.append(position)

    def is_unreachable(self, position: Pose2D) -> bool:
        return any(same_spot(position, p) for p in self._unreachable)

    def skip(self, position: Pose2D, now_s: float) -> None:
        self._skipped.append((position, now_s))

    def nav_failed(self, position: Pose2D, now_s: float) -> bool:
        """去停靠點或對位失敗。同一位置第 2 次回 True（已記成到不了）；第 1 次回 False（暫時跳過）。"""
        if any(same_spot(position, p) for p in self._nav_failed):
            self.mark_unreachable(position)
            return True
        self._nav_failed.append(position)
        self.skip(position, now_s)
        return False

    def selectable(self, targets: list[TrackedTarget], now_s: float) -> list[TrackedTarget]:
        """可以交給 TaskPlanner 的目標：去掉到不了的；暫時跳過的也去掉，除非這樣就一個都不剩。"""
        reachable = [t for t in targets if not self.is_unreachable(t.position)]
        self._skipped = [(p, t) for p, t in self._skipped if now_s - t < SKIP_LOST_S]
        fresh = [t for t in reachable if not any(same_spot(t.position, p) for p, _ in self._skipped)]
        return fresh or reachable
