"""卡住時的脫困：直線倒退、沿軌跡倒退（S22）與先轉再退（N01；負責：B）：對應 diagrams/class_explore.puml 的 common.escape。

點一律是 base 座標（x 向前、y 向左，單位 m）。只給雷射點時看不到掃描面以下的障礙；
TurnEscape 的呼叫端要把局部 costmap 的致命格（含深度層）一起放進來。
"""
from __future__ import annotations

import math

import numpy as np

from common.types import Command

_STEP_M = 0.01
_REAR_MARGIN_M = 0.09      # 倒退終點之後再保留的車尾空間（延遲下約衝過 6 cm）
_SIDE_MARGIN_M = 0.04      # 車尾走道比車身每側寬這麼多（harsh 雷射雜訊 σ 1.5 cm）
_MIN_GAIN_M = 0.02         # 倒完最小間隙至少要多這麼多，否則不值得動
_TIMEOUT_FACTOR = 2.0      # 超過「距離／速度」的幾倍就放棄
_STALL_S = 1.5             # 這麼久沒多退 _PROGRESS_M 就當作頂到東西（含指令延遲）
_PROGRESS_M = 0.01
_MAX_START_CLEARANCE_M = 0.03   # 最近的點比這遠就不是貼著東西動不了
_DRIFT_TOLERANCE_M = 0.03       # 倒車中間隙比起步時少這麼多就停（單幀雜訊在這之內）
_MAX_YAW_DRIFT_RAD = math.radians(10)
_SPACING_M = 0.05               # 軌跡點間距
_SAME_HEADING_RAD = math.radians(30)
_LOOKAHEAD_M = 0.15
_REACHED_M = 0.02
_MAX_W_RADPS = 0.5
_TRAIL_REAR_M = 0.06            # 沿軌跡倒退時車尾後要空的距離（窄處不能留太多）
_SKIN_M = 0.02                  # 先轉再退：車框外至少留這麼多；現在就比這近時，不得比現在更近
_NOISE_M = 0.01                 # 上一項的容許誤差（雷射雜訊、格子邊緣）
_TURN_STEP_RAD = math.radians(5)
_TURN_AHEAD_RAD = math.radians(10)   # 轉到底之後再多查這麼多（指令延遲約 0.3 s × 0.5 rad/s）
_TURN_DONE_RAD = 0.05
_TURN_COST_M_PER_RAD = 0.15     # 挑動作時，轉 1 rad 當作多走這麼多
_DRIVE_STEP_M = 0.02
_ON_TRAIL_M = 0.12              # 一段的終點離軌跡這麼近，才算有沿軌跡往回走
_MIN_TRAIL_GAIN_M = 0.15        # 一段至少要往回走這麼多，否則不值得動


class ReverseEscape:
    def __init__(self, front_m: float, rear_m: float, half_width_m: float, speed_mps: float = 0.10,
                 max_m: float = 0.30, min_m: float = 0.10, tolerance_m: float = 0.01) -> None:
        self.front_m = front_m
        self.rear_m = rear_m
        self.half_width_m = half_width_m
        self.speed_mps = speed_mps
        self.max_m = max_m
        self.min_m = min_m
        self.tolerance_m = tolerance_m
        self._distance_m = 0.0
        self._start = (0.0, 0.0)
        self._deadline_s = 0.0
        self._start_yaw = 0.0
        self._floor = -math.inf
        self._progress = (0.0, 0.0)      # (已退距離, 時間)

    def plan(self, points: np.ndarray) -> float:
        """可以直線倒退的距離；0.0 代表不要倒。"""
        if len(points) == 0:       # 沒有資料不等於沒有障礙
            return 0.0
        now = self._clearance(points, 0.0)
        if now > _MAX_START_CLEARANCE_M:
            return 0.0
        floor = min(now, 0.0) - self.tolerance_m    # 雜訊會讓牆點落進車框：只要求不比現在差
        best = 0.0
        for i in range(1, round(self.max_m / _STEP_M) + 1):
            d = i * _STEP_M
            clearance = self._clearance(points, d)
            if clearance < floor or self._rear_blocked(points, d):
                break
            if d >= self.min_m - 1e-9 and clearance - now >= _MIN_GAIN_M:
                best = d
        return best

    def start(self, distance_m: float, x: float, y: float, now_s: float, yaw: float = 0.0,
              points: np.ndarray | None = None) -> None:
        self._distance_m = distance_m
        self._start = (x, y)
        self._deadline_s = now_s + _TIMEOUT_FACTOR * distance_m / self.speed_mps
        self._start_yaw = yaw
        self._floor = -math.inf if points is None else self._clearance(points, 0.0) - _DRIFT_TOLERANCE_M
        self._progress = (0.0, now_s)

    def step(self, points: np.ndarray, x: float, y: float, now_s: float, yaw: float = 0.0) -> Command | None:
        """倒退中的下一個速度指令；None 代表結束（到距離、逾時、停滯、轉偏、側邊變近或車尾有東西），
        呼叫端要送零速。"""
        travelled = math.hypot(x - self._start[0], y - self._start[1])
        if travelled >= self._progress[0] + _PROGRESS_M:
            self._progress = (travelled, now_s)
        remaining = self._distance_m - travelled
        if (remaining <= 0 or now_s > self._deadline_s or now_s - self._progress[1] > _STALL_S
                or abs(math.remainder(yaw - self._start_yaw, math.tau)) > _MAX_YAW_DRIFT_RAD
                or self._clearance(points, 0.0) < self._floor or self._rear_blocked(points, remaining)):
            return None
        return Command(v_mps=-self.speed_mps)

    def _clearance(self, points: np.ndarray, back_m: float) -> float:
        """車退 back_m 後，車框到最近雷射點的有號距離（負值＝點在車框內）。"""
        rel = np.asarray(points, dtype=float) + (back_m, 0.0)
        center = np.array([(self.front_m - self.rear_m) / 2.0, 0.0])
        half = np.array([(self.front_m + self.rear_m) / 2.0, self.half_width_m])
        out = np.abs(rel - center) - half
        signed = np.hypot(*np.maximum(out, 0.0).T) + np.minimum(out.max(axis=1), 0.0)
        return float(signed.min())

    def _rear_blocked(self, points: np.ndarray, distance_m: float) -> bool:
        x, y = np.asarray(points, dtype=float).T
        corridor = ((x < -self.rear_m) & (x >= -self.rear_m - distance_m - _REAR_MARGIN_M)
                    & (np.abs(y) <= self.half_width_m + _SIDE_MARGIN_M))
        return bool(corridor.any())


class TrailRetreat:
    """停在轉不開的地方時，沿開進來的軌跡倒退到轉得開的地方。record() 的姿態要用同一個連續座標（里程）。

    雷射掃描面以下的障礙看不到，所以倒退目標在外接半徑外再留 margin_m。
    """

    def __init__(self, front_m: float, rear_m: float, half_width_m: float, speed_mps: float = 0.10,
                 max_m: float = 1.5, margin_m: float = 0.10) -> None:
        self.front_m = front_m
        self.rear_m = rear_m
        self.half_width_m = half_width_m
        self.speed_mps = speed_mps
        self.max_m = max_m
        self.margin_m = margin_m
        self._radius_m = math.hypot(max(front_m, rear_m), half_width_m)
        self._trail: list[tuple[float, float, float]] = []
        self._goal = 0                   # 倒退目標在軌跡中的索引
        self._deadline_s = 0.0
        self._progress = (0.0, 0.0, 0.0)  # (x, y, 時間)
        self.end_reason = ""             # step() 回傳 None 時的原因：arrived、timeout、stalled、rear_blocked；倒退中是空字串

    def record(self, x: float, y: float, yaw: float) -> None:
        for i, (px, py, pyaw) in enumerate(self._trail):
            if (math.hypot(x - px, y - py) < _SPACING_M
                    and abs(math.remainder(yaw - pyaw, math.tau)) < _SAME_HEADING_RAD):
                del self._trail[i + 1:]  # 回到走過的地方：剪掉來回的那一段
                return
        self._trail.append((x, y, yaw))
        del self._trail[:-round(2 * self.max_m / _SPACING_M)]

    def path(self, x: float, y: float, yaw: float) -> np.ndarray:
        """開進來的軌跡位置（N×2，base 座標，由新到舊）；(x, y, yaw) 是車現在在 record() 同一座標的姿態。"""
        if not self._trail:
            return np.empty((0, 2))
        c, s = math.cos(yaw), math.sin(yaw)
        return (np.array(self._trail)[::-1, :2] - (x, y)) @ np.array([[c, -s], [s, c]])

    def can_rotate(self, points: np.ndarray) -> bool:
        """以 base 原點原地轉一圈掃不到任何雷射點；沒有資料一律當作不行。"""
        return len(points) > 0 and float(np.hypot(*np.asarray(points, dtype=float).T).min()) >= self._radius_m

    def plan(self, points: np.ndarray, x: float, y: float, yaw: float) -> float:
        """要沿軌跡倒退的距離；0.0 代表不要倒（沒被夾住、沒有雷射或沒有軌跡）。

        倒到第一個周圍夠寬的軌跡點；max_m 內找不到就倒到最遠的點。
        """
        if not self._trail or not self._trapped(points):
            return 0.0
        c, s = math.cos(yaw), math.sin(yaw)
        world = np.asarray(points, dtype=float) @ np.array([[c, s], [-s, c]]) + (x, y)
        travelled, distance, last = 0.0, 0.0, (x, y)
        for i in range(len(self._trail) - 1, -1, -1):
            px, py, _ = self._trail[i]
            travelled += math.hypot(px - last[0], py - last[1])
            if travelled > self.max_m:
                break
            last, self._goal, distance = (px, py), i, travelled
            if float(np.hypot(*(world - (px, py)).T).min()) >= self._radius_m + self.margin_m:
                break
        return distance if distance >= _LOOKAHEAD_M else 0.0

    def _trapped(self, points: np.ndarray) -> bool:
        """轉一圈的範圍內左右兩邊都有東西才算夾住；只貼著一面牆還開得走。"""
        if len(points) == 0:
            return False
        points = np.asarray(points, dtype=float)
        near = points[np.hypot(*points.T) < self._radius_m, 1]
        return bool((near > 0).any() and (near < 0).any())

    def start(self, x: float, y: float, yaw: float, now_s: float) -> None:
        left = math.hypot(x - self._trail[self._goal][0], y - self._trail[self._goal][1])
        self._deadline_s = now_s + _TIMEOUT_FACTOR * max(left, self.max_m) / self.speed_mps
        self._progress = (x, y, now_s)
        self.end_reason = ""

    def step(self, points: np.ndarray, x: float, y: float, yaw: float, now_s: float) -> Command | None:
        """倒退中的下一個速度指令；None 代表結束（原因在 end_reason），呼叫端要送零速。"""
        if math.hypot(x - self._progress[0], y - self._progress[1]) >= _PROGRESS_M:
            self._progress = (x, y, now_s)
        if now_s > self._deadline_s:
            self.end_reason = "timeout"
            return None
        if now_s - self._progress[2] > _STALL_S:
            self.end_reason = "stalled"
            return None
        if self._rear_blocked(points):
            self.end_reason = "rear_blocked"
            return None
        c, s = math.cos(yaw), math.sin(yaw)
        while len(self._trail) > self._goal:
            dx, dy = self._trail[-1][0] - x, self._trail[-1][1] - y
            ahead, left = c * dx + s * dy, -s * dx + c * dy
            if ahead < 0 and math.hypot(ahead, left) >= _LOOKAHEAD_M:
                break
            if len(self._trail) - 1 == self._goal and ahead < -_REACHED_M:
                break
            self._trail.pop()
        else:
            self.end_reason = "arrived"
            return None
        curvature = 2.0 * left / (ahead * ahead + left * left)
        w = max(-_MAX_W_RADPS, min(_MAX_W_RADPS, -self.speed_mps * curvature))
        return Command(v_mps=-self.speed_mps, w_radps=w)

    def _rear_blocked(self, points: np.ndarray) -> bool:
        x, y = np.asarray(points, dtype=float).T
        return bool(((x < -self.rear_m) & (x >= -self.rear_m - _TRAIL_REAR_M)
                     & (np.abs(y) <= self.half_width_m)).any())


class TurnEscape:
    """轉不開（外接圓內有東西）時離開的動作：一段是「先原地轉、再直線前進或後退」，走完由呼叫端重新規劃下一段。

    障礙不分左右：只有一側有東西也會擋住 Nav2 選的轉向（RPP 只走最短的那一側）。
    """

    def __init__(self, front_m: float, rear_m: float, half_width_m: float, speed_mps: float = 0.10,
                 turn_radps: float = 0.5, max_m: float = 1.0, margin_m: float = 0.05) -> None:
        self.front_m = front_m
        self.rear_m = rear_m
        self.half_width_m = half_width_m
        self.speed_mps = speed_mps
        self.turn_radps = turn_radps
        self.max_m = max_m
        self.margin_m = margin_m
        self.end_reason = ""             # step() 回傳 None 時的原因：arrived、timeout、stalled、blocked；進行中是空字串
        self._radius_m = math.hypot(max(front_m, rear_m), half_width_m)
        self._turn_rad = 0.0
        self._drive_m = 0.0
        self._turned_rad = 0.0
        self._last_yaw = 0.0
        self._drive_from: tuple[float, float] | None = None   # 開始直走的位置；None＝還在轉
        self._deadline_s = 0.0
        self._progress = (0.0, 0.0)      # (已轉的 rad 或已走的 m, 時間)

    def can_rotate(self, points: np.ndarray) -> bool:
        """以 base 原點原地轉一圈掃不到任何點；沒有資料一律當作不行。"""
        return len(points) > 0 and float(np.hypot(*np.asarray(points, dtype=float).T).min()) >= self._radius_m

    def free_turn(self, points: np.ndarray, turn_rad: float) -> float | None:
        """轉到同一個朝向的可行轉法：原方向掃得過就用原方向，否則繞另一側；兩側都不行（或沒資料）回 None。"""
        if len(points) == 0:
            return None
        floor = self._floor(points)
        for turn in (turn_rad, turn_rad - math.copysign(math.tau, turn_rad)):
            if self._sweep_free(points, turn, floor):
                return turn
        return None

    def plan(self, points: np.ndarray, trail: np.ndarray | None = None) -> tuple[float, float] | None:
        """下一段 (先轉的角度, 再直走的距離，負＝後退)；None＝不需要（轉得開）、沒資料、或沒有出路。

        先找能走到轉得開的地方的最短一段；沒有的話，選沿 trail（base 座標、由新到舊）往回走最多的一段。
        """
        if len(points) == 0 or self.can_rotate(points):
            return None
        points = np.asarray(points, dtype=float)
        points = points[np.hypot(*points.T) <= self.max_m + self._radius_m + self.margin_m + _TRAIL_REAR_M]
        if trail is not None and len(trail):
            trail = np.asarray(trail, dtype=float)
            along = np.r_[0.0, np.cumsum(np.hypot(*np.diff(trail, axis=0).T))]
            here = max(self._along(trail, along, np.zeros((1, 2)))[0], 0.0)     # 車不在軌跡上就從頭算
        else:
            trail = None
        floor = self._floor(points)
        steps = np.arange(1, round((self.max_m + _TRAIL_REAR_M) / _DRIVE_STEP_M) + 1) * _DRIVE_STEP_M
        ahead = round(_TRAIL_REAR_M / _DRIVE_STEP_M)      # 終點之後再留的空間
        out, out_cost = None, math.inf
        back, back_gain = None, 0.0
        for sign in (1.0, -1.0):
            for i in range(round(math.tau / _TURN_STEP_RAD)):
                turn = sign * i * _TURN_STEP_RAD
                if i and self._clearance(points, turn, 0.0) < floor:
                    break                                  # 再轉下去都過不了這裡
                if i and not self._sweep_free(points, turn, floor, start_rad=turn):
                    continue                               # 停在這裡沒有衝過頭的餘地
                turn_cost = _TURN_COST_M_PER_RAD * abs(turn)
                for way in (-1.0, 1.0):
                    blocked = self._clearances(points, turn, way * steps) < floor
                    free = (int(np.argmax(blocked)) if blocked.any() else len(steps)) - ahead
                    if free <= 0:
                        continue
                    ends = way * steps[:free, None] * (math.cos(turn), math.sin(turn))
                    room = np.hypot(points[:, 0] - ends[:, :1], points[:, 1] - ends[:, 1:]).min(axis=1)
                    reach = np.nonzero(room >= self._radius_m + self.margin_m)[0]
                    if len(reach) and steps[reach[0]] + turn_cost < out_cost:
                        out, out_cost = (turn, way * float(steps[reach[0]])), steps[reach[0]] + turn_cost
                    if trail is not None:
                        gain = self._along(trail, along, ends) - here
                        k = int(np.argmax(gain))
                        if gain[k] >= _MIN_TRAIL_GAIN_M and gain[k] - turn_cost > back_gain:
                            back, back_gain = (turn, way * float(steps[k])), gain[k] - turn_cost
        return out or back

    def start(self, turn_rad: float, drive_m: float, x: float, y: float, yaw: float, now_s: float) -> None:
        self._turn_rad, self._drive_m = turn_rad, drive_m
        self._turned_rad, self._last_yaw = 0.0, yaw
        self._drive_from = (x, y) if abs(turn_rad) <= _TURN_DONE_RAD else None
        self._deadline_s = now_s + 2.0 + _TIMEOUT_FACTOR * (abs(turn_rad) / self.turn_radps
                                                            + abs(drive_m) / self.speed_mps)
        self._progress = (0.0, now_s)
        self.end_reason = ""

    def step(self, points: np.ndarray, x: float, y: float, yaw: float, now_s: float) -> Command | None:
        """下一個速度指令；None 代表這一段結束（原因在 end_reason），呼叫端要送零速。"""
        self._turned_rad += math.remainder(yaw - self._last_yaw, math.tau)
        self._last_yaw = yaw
        if now_s > self._deadline_s:
            return self._end("timeout")
        if len(points) == 0:                               # 沒有資料不等於沒有障礙
            return self._end("blocked")
        floor = self._floor(points)
        if self._drive_from is None:
            left = self._turn_rad - self._turned_rad
            if left * self._turn_rad > 0.0 and abs(left) > _TURN_DONE_RAD:
                if self._stalled(abs(self._turned_rad), now_s):
                    return self._end("stalled")
                ahead = math.copysign(min(abs(left), _TURN_AHEAD_RAD), left)
                if not self._sweep_free(points, ahead, floor, extra_rad=0.0):
                    return self._end("blocked")
                return Command(w_radps=math.copysign(self.turn_radps, left))
            self._drive_from = (x, y)
            self._progress = (0.0, now_s)
        travelled = math.hypot(x - self._drive_from[0], y - self._drive_from[1])
        if travelled >= abs(self._drive_m):
            return self._end("arrived")
        if self._stalled(travelled, now_s):
            return self._end("stalled")
        way = math.copysign(1.0, self._drive_m)
        if (self._clearances(points, 0.0, way * np.array([_TRAIL_REAR_M / 2, _TRAIL_REAR_M])) < floor).any():
            return self._end("blocked")
        return Command(v_mps=way * self.speed_mps)

    def _end(self, reason: str) -> None:
        self.end_reason = reason

    def _stalled(self, progress: float, now_s: float) -> bool:
        if progress >= self._progress[0] + _PROGRESS_M:
            self._progress = (progress, now_s)
        return now_s - self._progress[1] > _STALL_S

    @staticmethod
    def _along(trail: np.ndarray, along: np.ndarray, places: np.ndarray) -> np.ndarray:
        """places 各點在軌跡上往回走了多遠（離軌跡超過 _ON_TRAIL_M 的回 -inf）。"""
        near = np.hypot(places[:, :1] - trail[:, 0], places[:, 1:] - trail[:, 1]) <= _ON_TRAIL_M
        return np.where(near, along, -math.inf).max(axis=1)

    def _floor(self, points: np.ndarray) -> float:
        """動作途中車框到最近點的下限：平常 _SKIN_M；現在就更近時，不比現在更近。"""
        return min(self._clearance(points, 0.0, 0.0), _SKIN_M) - _NOISE_M

    def _sweep_free(self, points: np.ndarray, turn_rad: float, floor: float, start_rad: float = 0.0,
                    extra_rad: float = _TURN_AHEAD_RAD) -> bool:
        """從 start_rad 轉到 turn_rad、再多 extra_rad，沿途車框都不會比 floor 更靠近任何點。"""
        end = turn_rad + math.copysign(extra_rad, turn_rad)
        count = max(1, math.ceil(abs(end - start_rad) / _TURN_STEP_RAD))
        return all(self._clearance(points, a, 0.0) >= floor
                   for a in np.linspace(start_rad, end, count + 1)[1:])

    def _clearance(self, points: np.ndarray, turn_rad: float, drive_m: float) -> float:
        return float(self._clearances(points, turn_rad, np.array([drive_m]))[0])

    def _clearances(self, points: np.ndarray, turn_rad: float, drives_m: np.ndarray) -> np.ndarray:
        """車原地轉 turn_rad、再直走各個 drives_m 後，車框到最近點的有號距離（負值＝點在車框內）。"""
        px, py = np.asarray(points, dtype=float).T
        c, s = math.cos(turn_rad), math.sin(turn_rad)
        ahead = (c * px + s * py)[None, :] - np.asarray(drives_m, dtype=float)[:, None]
        out_x = np.abs(ahead - (self.front_m - self.rear_m) / 2.0) - (self.front_m + self.rear_m) / 2.0
        out_y = np.abs(-s * px + c * py)[None, :] - self.half_width_m
        signed = np.hypot(np.maximum(out_x, 0.0), np.maximum(out_y, 0.0)) + np.minimum(np.maximum(out_x, out_y), 0.0)
        return signed.min(axis=1)
