"""BridgeCrossing：Nav2 停在橋入口之後，對正橋的方向直行通過（負責人：B）。

對應 class_core.puml 的 BridgeCrossing、BridgeParams，與 sequence_bridge.puml 的 CROSS_BRIDGE 迴圈。
模擬任務二（S04）與實車過橋（N04）共用；只有 BridgeParams 不同。過橋後重設 AMCL（D11）由呼叫端做。

1. 橋的方向＝入口點指向出口點（不看兩點的 yaw）。
2. 雷射看得到兩側護欄時（模擬實測只有上坡前），用護欄量出橋軸方向與中線，取代第 1 步的方向
   （抵銷定位的航向偏差）；看不到時沿用量到的方向，左右偏移改用「前進距離 × sin(航向 − 橋軸)」推算
   （航向和橋軸用同一個定位航向，偏差會抵銷，也不怕位置的方向和航向對不起來）。
3. 目標航向＝橋軸方向 − atan(離中線的距離 / lookahead_m)；沒量到護欄就不修左右。
4. 原地轉到目標航向（誤差 ≤ align_tolerance_rad），角速度不低於 min_turn_radps。
5. 以 cross_speed_mps 直行，w = heading_kp × 航向誤差。
6. 位置在入口→出口方向上的投影超過出口點 → SUCCEEDED。下橋後沿橋方向的位置估計會落後（模擬實測
   0.12–0.19 m），所以出口前 0.5 m 內若雷射前方距離 ≤ stop_front_m（前面有牆）也算通過。
7. 實車（N04）：imu_heading 直行中用里程計（IMU）朝向保持方向；雷射看不到護欄時，min_track_radps 補償死區、pose_offset_weight 用定位位姿修橫向偏移（預設關）。
8. 入口橫向修正（2026-12-21 組員 A 決定，預設關）：對正之前，定位位姿離「入口→出口」線超過 entry_offset_tolerance_m，
   先在平地修：朝偏移那側轉 entry_shift_angle_rad，倒車 |偏移| / sin(角度)，橫向就回到線上（同時往後退一點，
   離坡更遠）；倒完重量，最多 entry_shift_max_tries 次，之後照常對正上橋。倒車距離用 odom 位姿（不受定位跳動），
   後方雷射 ≤ _REAR_CLEAR_M 就停止倒車。12/21 teleop1 第 1 趟：Nav2 停在入口偏西 12 cm（xy 容差 0.15），
   橋兩側各只剩 12.75 cm，上坡貼到西側護欄失敗。修正完成後 timeout_s 重新計時。
直行中與橋軸的夾角 > max_heading_error_rad，或從第一次 step 起超過 timeout_s → FAILED。

雷射視為在車子中心、朝正前方（模擬在前方 0.084 m，對中線的影響 < 1 cm）。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from common.types import BehaviorStatus, Command, Observation, Pose2D

# 護欄擬合的門檻（車座標，m）；只看前方，車後的場地邊牆不算
_AHEAD_M = (0.2, 1.6)
_SIDE_M = 0.7
_INLIER_M = 0.025
_MAX_SLOPE = math.tan(math.radians(30.0))
_MIN_PAIR_DX_M = 0.05
_MIN_SPAN_M = 0.15             # 決定斜率的那一側至少要有這麼長、
_MIN_POINTS = 3                # 這麼多點；另一側有 1 點落在護欄間距上即可
_IMU_BLEND = 0.03             # 互補濾波：每步把「定位朝向 − 里程計朝向」往最新量測拉這麼多（10 Hz 約 3 s 時間常數）
_WALL_WINDOW_M = 0.5           # 離出口這麼近才看前方距離；橋中段的回波（護欄、雜物）不算
_REAR_CLEAR_M = 0.35           # 入口修正倒車時，後方雷射（從雷射中心算）≤ 這個就停：車尾約在中心後 0.2 m，留約 15 cm


@dataclass
class BridgeParams:
    align_tolerance_rad: float     # 對正到誤差多少以內才開始前進
    cross_speed_mps: float
    heading_kp: float              # rad/s／rad
    max_heading_error_rad: float   # 直行中超過就放棄
    timeout_s: float
    min_turn_radps: float          # 原地對正的最小角速度（輪子靜摩擦、死區）
    rail_width_m: float            # 兩側護欄內面的間距
    rail_width_tolerance_m: float
    lookahead_m: float             # 越小越急著回中線
    stop_front_m: float            # 出口前雷射讀到這麼近就停（要含煞車滑行距離）
    # 以下兩個預設 0＝關閉（模擬與舊設定不變）。N04：實車雷射高 30 cm、護欄 25 cm，橋上擬合不到護欄（2026-12-20 實測）
    min_track_radps: float = 0.0   # 直行中航向誤差超過 track_deadband_rad 時，角速度至少這麼大（馬達死區：指令 0.25 實際只有 0.10）
    pose_offset_weight: float = 0.0  # 沒擬合到護欄時，用定位位姿離「入口→出口」線的橫向距離 × 這個權重當偏移
    imu_heading: float = 0.0       # 1＝直行中用里程計（IMU）朝向保持方向；對正完成那刻對齊定位朝向。0＝一直用定位朝向
    rail_fit: float = 1.0          # 0＝不用雷射擬合護欄（實車雷射高 30 cm、護欄 25 cm，看不到；擬合到的一定是誤判，2026-12-20 第三趟）
    max_track_radps: float = 0.0   # 直行中角速度上限；0＝不限。避免誤差大時猛烈修正、來回擺動
    track_deadband_rad: float = 0.05  # 只在 min_track_radps > 0 時用；誤差在這之內不補償，避免定位雜訊造成抖動
    # 入口橫向修正（見模組說明第 8 點）；entry_offset_tolerance_m 0＝關閉（模擬與舊設定不變）
    entry_offset_tolerance_m: float = 0.0
    entry_shift_angle_rad: float = 0.785   # 倒車修正時車頭偏離橋軸的角度（45°）
    entry_shift_speed_mps: float = 0.1
    entry_shift_max_tries: float = 2.0


class BridgeCrossing:
    def __init__(self, params: BridgeParams) -> None:
        for name, value in vars(params).items():
            if name in ("min_track_radps", "pose_offset_weight", "imu_heading", "rail_fit", "max_track_radps",
                        "entry_offset_tolerance_m", "entry_shift_max_tries"):
                if not (math.isfinite(value) and value >= 0):
                    raise ValueError(f"{name} 必須是 ≥ 0 的有限值，收到 {value}")
                continue
            if not (math.isfinite(value) and value > 0):
                raise ValueError(f"{name} 必須是 > 0 的有限值，收到 {value}")
        if params.max_heading_error_rad <= params.align_tolerance_rad:
            raise ValueError("max_heading_error_rad 必須大於 align_tolerance_rad")
        if not params.entry_shift_angle_rad < math.pi / 2:
            raise ValueError("entry_shift_angle_rad 必須 < π/2")
        self._params = params
        self._entry: Pose2D | None = None

    @staticmethod
    def nearest_ends(start: Pose2D, end_a: Pose2D, end_b: Pose2D) -> tuple[Pose2D, Pose2D]:
        """回傳 (入口, 出口)：離 start（選任務時的位姿）直線距離較近的橋端當入口。

        end_a、end_b 是照 a → b 過橋時的入口、出口；改從 b 進時兩點的 yaw 轉 180°。
        """
        def distance_m(end: Pose2D) -> float:
            return math.hypot(end.x - start.x, end.y - start.y)

        def reverse(end: Pose2D) -> Pose2D:
            return Pose2D(end.x, end.y, math.remainder(end.yaw + math.pi, math.tau))

        if distance_m(end_a) <= distance_m(end_b):
            return end_a, end_b
        return reverse(end_b), reverse(end_a)

    def reset(self, entry: Pose2D, exit: Pose2D) -> None:
        dx, dy = exit.x - entry.x, exit.y - entry.y
        length = math.hypot(dx, dy)
        if not length > 0:
            raise ValueError(f"橋的入口與出口是同一點：{entry}")
        self._entry = entry
        self._length_m = length
        self._heading_rad = math.atan2(dy, dx)
        self._aligned = False
        self._yaw_offset: float | None = None         # 定位朝向 − 里程計朝向，對正完成那刻量一次
        self._start_s: float | None = None
        self._axis_sum = [0.0, 0.0]                   # 量到的橋軸方向（cos、sin 累加）
        self._offset_sum_m = 0.0                      # 護欄量到的「車在中線左邊」換回上一次量測基準
        self._fits = 0
        self._driven_left_m = 0.0                     # 依航向推算的左右移動量
        self._last: Pose2D | None = None
        self._shift_tries = 0
        self._shift: dict | None = None               # 進行中的入口修正：yaw、distance、phase、odom、start
        self._shift_done = not self._params.entry_offset_tolerance_m

    @property
    def entry_shifts(self) -> int:
        """這次過橋做了幾次入口橫向修正（給呼叫端記 log）。"""
        return self._shift_tries

    def step(self, obs: Observation) -> tuple[Command, BehaviorStatus]:
        if self._entry is None:
            raise RuntimeError("要先 reset(entry, exit) 才能 step")
        p = self._params
        if self._start_s is None:
            self._start_s = obs.stamp_s
        if obs.stamp_s - self._start_s > p.timeout_s:
            return Command(), BehaviorStatus.FAILED
        if not self._shift_done:
            cmd = self._entry_shift(obs)
            if cmd is not None:
                return cmd, BehaviorStatus.RUNNING
            self._start_s = obs.stamp_s

        travelled_m = ((obs.pose.x - self._entry.x) * math.cos(self._heading_rad)
                       + (obs.pose.y - self._entry.y) * math.sin(self._heading_rad))
        wall_ahead = (travelled_m >= self._length_m - _WALL_WINDOW_M
                      and obs.front_min_m <= p.stop_front_m)
        if travelled_m >= self._length_m or wall_ahead:
            return Command(), BehaviorStatus.SUCCEEDED

        axis_rad, offset_m = self._track(obs)
        steer_limit = p.max_heading_error_rad / 2
        steer_rad = max(-steer_limit, min(steer_limit, math.atan2(offset_m, p.lookahead_m)))
        yaw_rad = self._heading_now(obs)
        error_rad = math.remainder(axis_rad - steer_rad - yaw_rad, math.tau)
        w_radps = p.heading_kp * error_rad
        if not self._aligned:
            if abs(error_rad) > p.align_tolerance_rad:
                if abs(w_radps) < p.min_turn_radps:
                    w_radps = math.copysign(p.min_turn_radps, w_radps)
                return Command(w_radps=w_radps), BehaviorStatus.RUNNING
            self._aligned = True
            if p.imu_heading and obs.odom_yaw_rad is not None:
                self._yaw_offset = math.remainder(obs.pose.yaw - obs.odom_yaw_rad, math.tau)
                yaw_rad = self._heading_now(obs)
                error_rad = math.remainder(axis_rad - steer_rad - yaw_rad, math.tau)
                w_radps = p.heading_kp * error_rad
        elif abs(math.remainder(axis_rad - yaw_rad, math.tau)) > p.max_heading_error_rad:
            return Command(), BehaviorStatus.FAILED
        if self._yaw_offset is not None and obs.odom_yaw_rad is not None:
            # 這一步用的是前一步的差；定位朝向的單次跳動只會被拉進一小部分，長時間的偏差仍會慢慢校正
            measured = math.remainder(obs.pose.yaw - obs.odom_yaw_rad, math.tau)
            self._yaw_offset += _IMU_BLEND * math.remainder(measured - self._yaw_offset, math.tau)
        if p.min_track_radps > 0 and abs(error_rad) > p.track_deadband_rad and abs(w_radps) < p.min_track_radps:
            w_radps = math.copysign(p.min_track_radps, w_radps)   # 小於死區的角速度車轉不動，誤差只會累積
        if p.max_track_radps > 0:
            w_radps = max(-p.max_track_radps, min(p.max_track_radps, w_radps))
        return Command(v_mps=p.cross_speed_mps, w_radps=w_radps), BehaviorStatus.RUNNING

    def _entry_shift(self, obs: Observation) -> Command | None:
        """入口橫向修正的一步；回傳 None＝修正結束（偏移夠小或次數用完），接著照常對正。"""
        p = self._params
        if self._shift is None:
            offset_m = self._pose_offset_m(obs.pose)
            if abs(offset_m) <= p.entry_offset_tolerance_m or self._shift_tries >= p.entry_shift_max_tries:
                self._shift_done = True
                return None
            self._shift_tries += 1
            # 車在線左邊（offset > 0）就往左轉再倒車：倒車位移的左右分量是 −d·sin(角度)，往右回到線上
            self._shift = {"yaw": math.remainder(self._heading_rad + math.copysign(p.entry_shift_angle_rad, offset_m),
                                                 math.tau),
                           "distance": abs(offset_m) / math.sin(p.entry_shift_angle_rad), "phase": "turn", "start": None}
        shift = self._shift
        if shift["phase"] == "turn":
            error_rad = math.remainder(shift["yaw"] - obs.pose.yaw, math.tau)
            if abs(error_rad) > p.align_tolerance_rad:
                w_radps = p.heading_kp * error_rad
                if abs(w_radps) < p.min_turn_radps:
                    w_radps = math.copysign(p.min_turn_radps, w_radps)
                return Command(w_radps=w_radps)
            shift["phase"], shift["odom"] = "back", obs.odom_pose is not None
            shift["start"] = obs.odom_pose if shift["odom"] else obs.pose
        here = obs.odom_pose if shift["odom"] else obs.pose
        if here is None:                              # 起點用 odom、現在查不到：不混用座標系，停下重量
            self._shift = None
            return Command()
        start = shift["start"]
        moved_m = math.hypot(here.x - start.x, here.y - start.y)
        if moved_m >= shift["distance"] or obs.rear_min_m <= _REAR_CLEAR_M:
            self._shift = None                        # 停一步，下一步重量偏移
            return Command()
        return Command(v_mps=-p.entry_shift_speed_mps)

    def _track(self, obs: Observation) -> tuple[float, float]:
        """回傳（橋軸方向, 車在中線左邊多少 m）。沒量到過護欄時是（入口→出口方向, 0）。"""
        last, self._last = self._last, obs.pose
        if self._fits and last is not None:
            ahead_m = ((obs.pose.x - last.x) * math.cos(obs.pose.yaw)
                       + (obs.pose.y - last.y) * math.sin(obs.pose.yaw))
            self._driven_left_m += ahead_m * math.sin(obs.pose.yaw - self._axis())
        fit = self._fit_rails(obs) if self._params.rail_fit else None
        if fit is not None:
            angle_rad, centre_left_m = fit
            axis = obs.pose.yaw + angle_rad
            # 量到的方向和入口→出口差太多，代表看到的不是這座橋
            if abs(math.remainder(axis - self._heading_rad, math.tau)) <= self._params.max_heading_error_rad:
                self._fits += 1
                self._axis_sum[0] += math.cos(axis)
                self._axis_sum[1] += math.sin(axis)
                # 中線在車左邊 c（車座標）＝車在中線左邊 −c·cos(車頭與橋軸夾角)
                self._offset_sum_m += -centre_left_m * math.cos(angle_rad) - self._driven_left_m
        if not self._fits:
            return self._heading_rad, self._params.pose_offset_weight * self._pose_offset_m(obs.pose)
        return self._axis(), self._offset_sum_m / self._fits + self._driven_left_m

    def _heading_now(self, obs: Observation) -> float:
        """目前朝向：開了 imu_heading 且對正完成後用「里程計朝向 + 對正時的差」，否則用定位朝向。"""
        if self._yaw_offset is not None and obs.odom_yaw_rad is not None:
            return math.remainder(obs.odom_yaw_rad + self._yaw_offset, math.tau)
        return obs.pose.yaw

    def _pose_offset_m(self, pose: Pose2D) -> float:
        """車在「入口→出口」線的左邊多少 m（用定位位姿，往橋的方向看）。"""
        dx, dy = pose.x - self._entry.x, pose.y - self._entry.y
        return -dx * math.sin(self._heading_rad) + dy * math.cos(self._heading_rad)

    def _axis(self) -> float:
        return math.atan2(self._axis_sum[1], self._axis_sum[0])

    def _fit_rails(self, obs: Observation) -> tuple[float, float] | None:
        """雷射點 → 兩條平行護欄。回傳（橋軸相對車頭的角度, 中線在車左邊多少 m），看不出來回傳 None。"""
        p = self._params
        points = [(r * math.cos(a), r * math.sin(a)) for r, a in zip(obs.ranges_m, obs.angles_rad)
                  if math.isfinite(r) and r > 0]
        points = [(x, y) for x, y in points if _AHEAD_M[0] <= x <= _AHEAD_M[1] and abs(y) <= _SIDE_M]
        sides = [q for q in points if q[1] > 0], [q for q in points if q[1] < 0]
        best = None
        for side, other in (sides, sides[::-1]):
            for line in _line_candidates(side):
                slope, at_zero = _least_squares(line)
                if abs(slope) > _MAX_SLOPE:
                    continue
                cos = math.cos(math.atan(slope))
                # 另一側：垂直距離最接近護欄間距的點（護欄端面的點間距會偏大）
                errors = [(abs(abs(y - slope * x - at_zero) * cos - p.rail_width_m), x, y) for x, y in other]
                if not errors or min(errors)[0] > p.rail_width_tolerance_m:
                    continue
                _, x0, y0 = min(errors)
                face = [y - slope * x for x, y in other if abs(y - y0 - slope * (x - x0)) <= _INLIER_M]
                other_at_zero = sum(face) / len(face)
                width = abs(other_at_zero - at_zero) * cos
                key = (len(line) + len(face), -abs(width - p.rail_width_m))
                if best is None or key > best[0]:
                    best = key, (math.atan(slope), (at_zero + other_at_zero) / 2)
        return None if best is None else best[1]


def _line_candidates(points: list[tuple[float, float]]) -> list[list[tuple[float, float]]]:
    """一側的點裡，沿前後方向、夠長的直線上的點集合（護欄內面）。"""
    found: dict[tuple, list[tuple[float, float]]] = {}
    for i, (x0, y0) in enumerate(points):
        for x1, y1 in points[i + 1:]:
            if abs(x1 - x0) < _MIN_PAIR_DX_M or abs((y1 - y0) / (x1 - x0)) > _MAX_SLOPE:
                continue
            slope = (y1 - y0) / (x1 - x0)
            inliers = [q for q in points if abs(q[1] - y0 - slope * (q[0] - x0)) <= _INLIER_M]
            xs = [x for x, _ in inliers]
            if len(inliers) >= _MIN_POINTS and max(xs) - min(xs) >= _MIN_SPAN_M:
                found[tuple(inliers)] = inliers
    return list(found.values())


def _least_squares(points: list[tuple[float, float]]) -> tuple[float, float]:
    """回傳（斜率, x=0 的 y）。"""
    mx = sum(x for x, _ in points) / len(points)
    my = sum(y for _, y in points) / len(points)
    slope = sum((x - mx) * (y - my) for x, y in points) / sum((x - mx) ** 2 for x, _ in points)
    return slope, my - slope * mx
