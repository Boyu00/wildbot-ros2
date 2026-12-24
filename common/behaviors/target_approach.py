"""TargetApproach：Nav2 停在目標前之後，用影像對位到可夾取的位置（負責人：A）。

對應 class_core.puml 的 TargetApproach、ApproachParams，與 sequence_target_grasp.puml 的 APPROACH_TARGET 迴圈：
1. 對位：目標置中（|水平誤差| ≤ center_tolerance）且距離 ≤ grasp_distance_m 時進入盲走；
   超過 lost_timeout_s 看不到目標，或看得到但一直沒有距離（深度無效）→ FAILED（MissionNode 發 TARGET_LOST）。
   偶爾沒有距離（模擬約一半的影像配不到深度）時，沿用上一次的距離扣掉之後走的距離繼續前進，
   不會走走停停；估計值已到 grasp_distance_m 時先停下等真的距離，盲走只由量到的距離觸發。
2. 盲走：最後一段目標會被夾爪擋住（Unity 實測：框下緣到影像 y≈380/480 時就看不到），
   所以對位要在擋住前完成，之後不看偵測、直走 blind_forward_m → SUCCEEDED（MissionNode 發 ALIGNED）。
   超過預估時間的 2 倍加 1 s 還沒走完（被擋住或里程不動）→ FAILED。
「走了多遠」一律用 obs.odom_pose（odom 座標，連續）算，沒有才退回 obs.pose：map 位姿會被定位修正推動，
實車 2026-12-20 盲走時 AMCL 一次修正 5.3 cm 被算成前進，實際只走約 0.10 m 就停（M02）。
轉向記憶的目標位置（reset() 給的 map 座標）仍用 obs.pose。
   blind_forward_m = 0 時對位完成就直接 SUCCEEDED。
模擬抓熊貓（S13）與實車抓罐（M02）共用；只有 ApproachParams 不同。

速度方向依 REP-103：w_radps > 0 是左轉。水平誤差 = (框中心 x − 影像中心) / (影像寬 / 2)，
範圍約 −1（最左）到 +1（最右）；目標在右邊時誤差為正、要右轉（w < 0）。
只送底盤速度；手臂姿態與接觸模式不在這個行為裡改（arm_pose=None、contact_mode=False）。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from common.types import BehaviorStatus, Command, Detection, Observation, Pose2D, clamp, wrap_angle

# 控制增益與速度上限：實作細節，S13 在 Unity、M02 在實車調整。
# 需要從設定檔調時，先把欄位加進 class_core.puml 的 ApproachParams 再搬過去。
_TURN_GAIN = 1.0            # rad/s／單位水平誤差
_MAX_TURN_RADPS = 0.6
_FORWARD_GAIN = 0.8         # m/s／m（剩餘距離）
_MAX_FORWARD_MPS = 0.15
_MIN_FORWARD_MPS = 0.03     # 剩餘距離很小時仍要能前進
_FORWARD_ERROR_CUTOFF = 3.0  # 水平誤差達 center_tolerance 的幾倍時停止前進、只轉向
_SEARCH_TURN_GAIN = 1.0     # 看不到目標時，轉向 reset() 給的 map 位置
_SEARCH_BEARING_TOLERANCE_RAD = 0.05  # 看不到目標時，方位差小於這個值就不轉（避免以 min_turn_radps 左右擺動）
_BLIND_SPEED_MPS = 0.05     # 盲走速度：慢，夾爪碰到目標時不會把它推走
_BLIND_TIMEOUT_FACTOR = 2.0
_BLIND_TIMEOUT_MARGIN_S = 1.0


@dataclass
class ApproachParams:
    target_labels: list[str]      # 模擬熊貓：purple_panda_figure（DetectorNode 已把 black_bear 改名）
    grasp_distance_m: float       # 對位完成的距離：要大於目標被夾爪擋住的距離（Unity 實測 0.36–0.38 m，建議 0.45）
    center_tolerance: float
    lost_timeout_s: float
    blind_forward_m: float        # 對位完成後盲走的距離（Unity、實車各自量）
    min_turn_radps: float         # 實車馬達死區：還沒置中時轉速不低於此值（設定檔給；Unity 沒有死區可設 0）


class TargetApproach:
    def __init__(self, params: ApproachParams) -> None:
        if params.grasp_distance_m <= 0 or params.center_tolerance <= 0 or params.lost_timeout_s <= 0:
            raise ValueError("grasp_distance_m、center_tolerance、lost_timeout_s 都必須大於 0")
        if not 0.0 <= params.min_turn_radps <= _MAX_TURN_RADPS:
            raise ValueError(f"min_turn_radps 必須在 0–{_MAX_TURN_RADPS} rad/s 之間")
        if params.blind_forward_m < 0:
            raise ValueError("blind_forward_m 不可為負")
        if not params.target_labels:
            raise ValueError("target_labels 不可為空")
        self._params = params
        self._target: Pose2D | None = None
        self._last_seen_s: float | None = None
        self._last_ranged_s: float | None = None   # 最後一次看到目標而且有距離的時間
        self._last_range: tuple[float, Pose2D] | None = None   # 最後一次量到的距離與當時位姿
        self._blind_start: tuple[Pose2D, float] | None = None   # 盲走開始的位置與時間；None 表示還在對位

    def reset(self, target: Pose2D) -> None:
        """target：目標在 map 的位置（TargetMemory 記的），看不到目標時用來轉向。"""
        self._target = target
        self._last_seen_s = None
        self._last_ranged_s = None
        self._last_range = None
        self._blind_start = None

    def step(self, obs: Observation) -> tuple[Command, BehaviorStatus]:
        if self._target is None:
            raise RuntimeError("先呼叫 reset(target)")
        if obs.image_width <= 0:
            raise ValueError("Observation.image_width 必須大於 0")
        if self._blind_start is not None:
            return self._blind_step(obs)
        if self._last_seen_s is None:
            self._last_seen_s = obs.stamp_s  # 從第一次 step 開始計算看不到的時間
            self._last_ranged_s = obs.stamp_s

        det = self._pick(obs.detections)
        if det is None:
            if obs.stamp_s - self._last_seen_s > self._params.lost_timeout_s:
                return Command(0.0, 0.0), BehaviorStatus.FAILED
            return Command(0.0, self._turn_towards_target(obs.pose)), BehaviorStatus.RUNNING

        self._last_seen_s = obs.stamp_s
        half_w = obs.image_width / 2.0
        error = ((det.box_xyxy[0] + det.box_xyxy[2]) / 2.0 - half_w) / half_w
        centered = abs(error) <= self._params.center_tolerance
        w = 0.0 if centered else self._at_least_min(clamp(-_TURN_GAIN * error, _MAX_TURN_RADPS))

        if det.distance_m is None:
            # 一直沒有距離就和看不到一樣算失敗，不要原地等到狀態逾時
            if obs.stamp_s - self._last_ranged_s > self._params.lost_timeout_s:
                return Command(0.0, 0.0), BehaviorStatus.FAILED
            if self._last_range is None:
                return Command(0.0, w), BehaviorStatus.RUNNING   # 從沒量到距離：只轉向，不盲目前進
            last_m, last_pose = self._last_range
            here = _travel_pose(obs)
            estimate = last_m - math.hypot(here.x - last_pose.x, here.y - last_pose.y)
            remaining = estimate - self._params.grasp_distance_m
            if remaining <= 0:
                return Command(0.0, w), BehaviorStatus.RUNNING   # 估計已到：等量到的距離再決定盲走
            return Command(self._forward(remaining, error), w), BehaviorStatus.RUNNING
        self._last_ranged_s = obs.stamp_s
        self._last_range = (det.distance_m, _travel_pose(obs))
        remaining = det.distance_m - self._params.grasp_distance_m
        if remaining <= 0:
            if centered:
                if self._params.blind_forward_m == 0:
                    return Command(0.0, 0.0), BehaviorStatus.SUCCEEDED
                self._blind_start = (_travel_pose(obs), obs.stamp_s)
                return self._blind_step(obs)
            return Command(0.0, w), BehaviorStatus.RUNNING

        return Command(self._forward(remaining, error), w), BehaviorStatus.RUNNING

    def _forward(self, remaining: float, error: float) -> float:
        """剩餘距離越大越快；水平誤差大時減速，誤差達 center_tolerance 的 _FORWARD_ERROR_CUTOFF 倍時不前進。"""
        v = min(_MAX_FORWARD_MPS, max(_MIN_FORWARD_MPS, _FORWARD_GAIN * remaining))
        return v * max(0.0, 1.0 - abs(error) / (_FORWARD_ERROR_CUTOFF * self._params.center_tolerance))

    def _pick(self, detections: list[Detection]) -> Detection | None:
        """同類別中選最近的（沒有距離的排最後），距離相同時選框最大的。"""
        same = [d for d in detections if d.label in self._params.target_labels]
        if not same:
            return None

        def key(d: Detection) -> tuple[float, float]:
            x1, y1, x2, y2 = d.box_xyxy
            dist = d.distance_m if d.distance_m is not None else math.inf
            return (dist, -(x2 - x1) * (y2 - y1))
        return min(same, key=key)

    def _blind_step(self, obs: Observation) -> tuple[Command, BehaviorStatus]:
        start, start_s = self._blind_start
        here = _travel_pose(obs)
        travelled = math.hypot(here.x - start.x, here.y - start.y)
        if travelled >= self._params.blind_forward_m:
            return Command(0.0, 0.0), BehaviorStatus.SUCCEEDED
        limit_s = (self._params.blind_forward_m / _BLIND_SPEED_MPS) * _BLIND_TIMEOUT_FACTOR + _BLIND_TIMEOUT_MARGIN_S
        if obs.stamp_s - start_s > limit_s:
            return Command(0.0, 0.0), BehaviorStatus.FAILED
        return Command(_BLIND_SPEED_MPS, 0.0), BehaviorStatus.RUNNING

    def _turn_towards_target(self, pose: Pose2D) -> float:
        bearing = math.atan2(self._target.y - pose.y, self._target.x - pose.x) - pose.yaw
        bearing = wrap_angle(bearing)
        if abs(bearing) < _SEARCH_BEARING_TOLERANCE_RAD:
            return 0.0
        return self._at_least_min(clamp(_SEARCH_TURN_GAIN * bearing, _MAX_TURN_RADPS))

    def _at_least_min(self, w: float) -> float:
        """非零轉速至少 min_turn_radps，避免馬達死區讓車子停在差一點置中的地方。"""
        if w == 0.0 or abs(w) >= self._params.min_turn_radps:
            return w
        return math.copysign(self._params.min_turn_radps, w)


def _travel_pose(obs: Observation) -> Pose2D:
    """算位移用的位姿：有 odom_pose 用它（不受定位修正跳動），沒有退回 pose。"""
    return obs.odom_pose if obs.odom_pose is not None else obs.pose
