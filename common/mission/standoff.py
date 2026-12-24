"""夾取停靠點的選擇（C，M02／M05）：對應 diagrams/class_mission.puml 的 StandoffSelector。

TaskPlanner 給的停靠點在車到目標的連線上；這裡確認它規劃得到、車身放得下，不行就繞目標換方向。
GRASP_TARGET 停靠點還要離地圖障礙物 ≥ standoff_clearance_m（注入 clearance(goal) 時；地圖還沒到回 None＝不檢查；
停靠點就是車目前位置時不檢查）：path_length() 用的規劃器把車當一點，貼著橋角的停靠點也算規劃得到
（實車 bag field_task1_20261221_140904：罐子離橋 0.08 m，選到離橋角 0.13 m 的停靠點，車卡 98 s）。
approach_margin_m > 0 時（組員 A 2026-12-22：貼橋的罐子一直從橋兩端方向夾、撞橋）：不用「離原方向最近」的停靠點，
改成比每個角度「停靠點 → 夾取位置」整段的車身與夾爪餘裕，先試最寬的；夾失敗過的方向排到最後（_widest）。
"""
from __future__ import annotations

import math
from typing import Callable

from common.mission.target_history import same_spot
from common.types import Navigator, Pose2D, RobotIO, wrap_angle

# 停靠點規劃不到時，繞目標改試的角度（相對車到目標的方向，rad），由近到遠：±10°、±20°…±170°、180°。
# 原為每 45°：2026-12-20 實車角落罐子（離牆 0.20 m）車身放得下的只有 15–25° 與 270–290° 兩段，
# 45° 間隔跳過了 15–25°（docs/data/2026-12-20_M02_field_task1第四趟角落罐子/）。
# 每個點一次 path_length()：實車 NavFn 規劃不到約 5 ms 回覆，最壞（每次都等到 _PATH_TIMEOUT_S）35 次。
_STANDOFF_STEP_DEG = 10
STANDOFF_OFFSETS_RAD = tuple(
    math.radians(s * d) for d in range(_STANDOFF_STEP_DEG, 180, _STANDOFF_STEP_DEG) for s in (1, -1)
) + (math.pi,)
_HERE_M = 0.05                # 停靠點離車這麼近＝就是車目前的位置
_APPROACH_YAW_SLACK_RAD = math.asin(0.15 / 0.6)   # 停車誤差 0.15 m（Nav2 到達容差）在 0.6 m 停靠距離造成的方向偏差
_FAILED_YAW_RAD = math.radians(30)                # 離夾失敗的方向這麼近算同一個方向


class StandoffSelector:
    def __init__(
        self,
        *,
        io: RobotIO,
        navigator: Navigator,
        standoff_m: float,
        clearance: Callable[[Pose2D], float | None] | None,
        standoff_clearance_m: float,
        approach_margins: Callable[[Pose2D, float, float], tuple[float, float] | None] | None,
        approach_margin_m: float,
        log: Callable[[str], None],
    ) -> None:
        self._io = io
        self._nav = navigator
        self._standoff_m = standoff_m
        self._clearance = clearance
        self._standoff_clearance_m = standoff_clearance_m
        self._approach_margins = approach_margins
        self._approach_margin_m = approach_margin_m
        self._log = log
        self._failed_yaws: list[tuple[Pose2D, float]] = []   # 夾失敗過的（目標位置, 夾取方向），下次排到最後

    def record_failure(self, target: Pose2D, yaw: float) -> None:
        """從 yaw 方向夾 target 失敗（去停靠點、對位或夾取）。"""
        self._failed_yaws.append((target, yaw))

    def choose(self, goal: Pose2D, target_id: int | None, target: Pose2D | None) -> Pose2D | None:
        """GRASP_TARGET 的停靠點（全部規劃不到回 None）。target：目標位置，記憶裡已經沒有這個目標時是 None。
        先試 TaskPlanner 給的 goal，規劃不到（或離障礙物太近）再繞目標換角度。
        有 approach_margin_m 時改成先比每個角度整段路的餘裕（_widest）。"""
        if self._approach_margins is not None and self._approach_margin_m > 0:
            if target is not None and self._approach_margins(target, 0.0, self._standoff_m) is not None:
                return self._widest(target_id, target)
        if self._ok(goal):
            return goal
        if target is None:
            return None
        t = target
        r = math.hypot(goal.x - t.x, goal.y - t.y)
        if r < 1e-3:
            return None   # 已經在目標旁（停靠點就是車的位置）卻規劃不到：換角度也沒用
        base = math.atan2(t.y - goal.y, t.x - goal.x)   # 停靠點朝向目標的方向
        for offset in STANDOFF_OFFSETS_RAD:
            yaw = base + offset
            candidate = Pose2D(t.x - r * math.cos(yaw), t.y - r * math.sin(yaw), wrap_angle(yaw))
            if self._ok(candidate):
                self._log(f"目標 {target_id} 原停靠點規劃不到或太靠近障礙物，改用 {math.degrees(offset):+.0f}° 的 {candidate}")
                return candidate
        return None

    def _widest(self, target_id: int | None, t: Pose2D) -> Pose2D | None:
        """繞目標一圈，依「停靠點 → 夾取位置」整段的餘裕由寬到窄試，回第一個規劃得到的；都不行回 None。

        排序：沒在這個方向夾失敗過 → 車身與夾爪的餘裕 → 只看車身的餘裕 → 離原方向近。
        餘裕取偏 ±_APPROACH_YAW_SLACK_RAD 的最小值（Nav2 停車有誤差），超過 approach_margin_m 就算一樣寬。
        車身正對著走就會壓到障礙物的角度不試；夾爪壓到仍可試（罐子靠牆時夾爪本來就貼著牆）。
        """
        here = self._io.observe().pose
        r = self._standoff_m
        dist = math.hypot(t.x - here.x, t.y - here.y)
        base = math.atan2(t.y - here.y, t.x - here.x) if dist > 1e-3 else here.yaw
        ranked = []
        for order, offset in enumerate((0.0, *STANDOFF_OFFSETS_RAD)):
            yaw = wrap_angle(base + offset)
            start = r
            goal = Pose2D(t.x - r * math.cos(yaw), t.y - r * math.sin(yaw), yaw)
            if order == 0 and dist <= r:          # 已經在停靠距離內：原方向就是原地轉向目標
                start, goal = dist, Pose2D(here.x, here.y, yaw)
            margins = [self._approach_margins(t, yaw + slack, start)
                       for slack in (0.0, -_APPROACH_YAW_SLACK_RAD, _APPROACH_YAW_SLACK_RAD)]
            if margins[0][0] <= 0.0:
                continue
            failed = any(same_spot(t, p) and abs(wrap_angle(yaw - y)) <= _FAILED_YAW_RAD for p, y in self._failed_yaws)
            body = min(m[0] for m in margins)
            # 取到公分：差幾毫米不值得多繞
            width, body_width = (round(min(v, self._approach_margin_m), 2)
                                 for v in (min(body, min(m[1] for m in margins)), body))
            ranked.append(((failed, -width, -body_width, order), goal, offset, margins[0]))
        for _, goal, offset, (body, gripper) in sorted(ranked, key=lambda item: item[0]):
            if self._ok(goal):
                self._log(f"目標 {target_id} 夾取方向 {math.degrees(goal.yaw):.0f}°（離原方向 {math.degrees(offset):+.0f}°），"
                          f"車身餘裕 {body:.2f} m、夾爪 {gripper:.2f} m")
                return goal
        return None

    def _ok(self, goal: Pose2D) -> bool:
        """規劃得到，而且車身放得下（離地圖障礙物 ≥ standoff_clearance_m；就是車目前位置時不檢查）。"""
        if self._clearance is not None and self._standoff_clearance_m > 0:
            pose = self._io.observe().pose
            if math.hypot(goal.x - pose.x, goal.y - pose.y) > _HERE_M:
                c = self._clearance(goal)
                if c is not None and c < self._standoff_clearance_m:
                    return False
        return self._nav.path_length(goal) is not None
