"""DoorOpening：Nav2 停在門前之後，對位門把、壓下門把球端並推開門（負責人：C）。

對應 class_core.puml 的 DoorOpening、DoorParams，與 sequence_door.puml 的 OPEN_DOOR 迴圈。
模擬任務三（S09）與實車開門（M04）共用；只有 DoorParams 不同。

內部階段：
1. 對位（_ALIGN）：門把框的水平位置對到 aim_x（|誤差| ≤ center_tolerance），
   門把的深度距離（Detection.distance_m，base_link 到門把點的平面距離）落在
   press_distance_m ± distance_tolerance_m。太遠前進、太近後退：模擬門把是物理多點鎖，
   要壓球端才壓得動，車太近時夾爪會正面撞到球（S06 實測），所以兩邊都要擋。
   連續 _SETTLE_TICKS 次都滿足才進下一階段，避免煞車滑過頭。
   超過 lost_timeout_s 看不到門把，或看得到但一直沒有距離 → FAILED。
2. ABOVE_HANDLE，停住等 arm_settle_s。
3. 貼近（_CREEP）：手臂維持 ABOVE_HANDLE、contact_mode=True，以 _CREEP_MPS 慢慢前進，
   直到夾爪碰到門把（front_min_m 連續 _STALL_S 秒沒有再下降 _STALL_EPS_M），再後退 _BACKOFF_S 秒；
   或 front_min_m 已比開始時少 creep_max_m（沒碰到也停）。
   Unity 實測（2026-12-10，docs/test_log.md）：在 press_distance_m 直接放下手臂會被球頂住，
   在稍遠處放下再前進到碰到為止，夾爪才會在球端正上方；用 front_min_m 而不是 odom 判斷，
   因為車被擋住時 odom 會漂。
4. PRESS_HANDLE 壓下門把，停住等 arm_settle_s。
5. 保持 PRESS_HANDLE、contact_mode=True，以 push_speed_mps 前進 push_time_s。
   用時間而不是 odom 量推的距離：實車被門擋住時 odom 仍會增加。
   壓把失敗檢查：前推第 _PUSH_CHECK_FROM_S～_PUSH_CHECK_S 秒之間 obs.pose 的平面位移少於
   _PUSH_MIN_ADVANCE_M，當成門把沒壓下（門還鎖著、車被擋住）：送 ABOVE_HANDLE 抬起、等 arm_settle_s、
   以 _CREEP_MPS 後退 _RETRY_BACKOFF_S 秒（_RELEASE），再從 3 的貼近重來；最多重試 _PRESS_RETRIES 次，
   之後還推不動 → FAILED（手臂回 HOME）。
   Unity 實測（S09，2026-12-17，S22 新相機後 9 次）：壓到位的 7 次這 1 s 前進 0.063–0.066 m；
   沒壓到位的 2 次（arm_1 只到約 80°）為 0.000、0.016 m（前 1 s 還會前進 0.04–0.07 m，所以不從 0 s 起算）。
   只看前 2 s：門推開到底時車也會停（約 4 s 後），那不是壓把失敗。
   實車被擋住時輪子打滑，odom 仍可能增加，這個檢查不一定抓得到；M04 要重新確認門檻或改用別的訊號。
6. 收到 HOME 放開門把，等 arm_settle_s；以 _RETREAT_MPS 後退 retreat_s 秒，讓手臂離開門板。
   Unity 實測（2026-12-11）：抬回 ABOVE_HANDLE 再以 0.05 m/s 後退時，手臂夾在門把與門板間、車退不動（2/2），
   所以改成直接收 HOME、後退加快。
   retreat_s = 0 時不後退：S22 新相機後推門角度變小，車一後退門就自己闔回去（S09 2026-12-17：
   直直推完再後退的 2 次門停在 6–8°），車停在門口才能讓門維持開著。
7. 再送一次 HOME（前一次被門擋住時再試一次），等 arm_settle_s → SUCCEEDED（沒有檢查門是否真的開了，見 S09 工作紀錄）。
從第一次 step 起超過 timeout_s 還沒完成 → FAILED（手臂回 HOME）。

RosIO.send 在 arm_pose 改變時會等手臂做完才回來（M05），所以每個手臂階段從「進入後的第一次 step」才開始計時，
arm_settle_s 是手臂回報到位之後再多等的時間，不含手臂移動時間。
階段 2 起不再看偵測：手臂放下後可能擋住門把。
arm_pose 只在換階段的那一次送，其他時候是 None：RosIO 在手臂沒到位（例如被門擋住）時會在下一次
send 重送並阻塞、不送底盤速度（M05），若每次都帶 arm_pose，壓住或收手臂被擋時車就永遠動不了
（Unity 2026-12-11 第四輪實測）。

速度方向依 REP-103：w_radps > 0 是左轉。水平位置 = (框中心 x − 影像中心) / (影像寬 / 2)，
範圍約 −1（最左）到 +1（最右）；門把在 aim_x 右邊時要右轉（w < 0）。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from common.types import BehaviorStatus, Command, Detection, Observation, clamp

# 手臂姿態名稱：configs/arm_poses_sim.yaml、arm_poses_real.yaml 的鍵（S06、M01）
ABOVE_HANDLE = "ABOVE_HANDLE"
PRESS_HANDLE = "PRESS_HANDLE"
HOME = "HOME"

# 控制增益與速度上限：實作細節，S09 在 Unity、M04 在實車調整。
# 需要從設定檔調時，先把欄位加進 class_core.puml 的 DoorParams 再搬過去。
_TURN_GAIN = 1.0             # rad/s／單位水平誤差
_MAX_TURN_RADPS = 0.5
_DIST_GAIN = 0.8             # m/s／m（距離誤差）
_MAX_DIST_MPS = 0.10         # 門前距離很短，慢慢靠
_MIN_DIST_MPS = 0.02         # 距離誤差很小時仍要能動
_FORWARD_ERROR_CUTOFF = 3.0  # 水平誤差達 center_tolerance 的幾倍時不前後移、只轉向
_SETTLE_TICKS = 3            # 對位條件要連續滿足幾次
_CREEP_MPS = 0.03            # 放下手臂後貼近門把的速度
_STALL_EPS_M = 0.005         # front_min_m 下降少於這個值算沒有進展
_STALL_S = 1.0               # 沒有進展多久算碰到
_BACKOFF_S = 0.8             # 碰到後以 _CREEP_MPS 後退多久（約 0.024 m，Unity C2 實測）
_RETREAT_MPS = 0.10          # 推完放開門把後的後退速度
_PUSH_CHECK_FROM_S = 1.0     # 壓把失敗檢查：從前推第幾秒開始量位移
_PUSH_CHECK_S = 2.0          # 量到第幾秒
_PUSH_MIN_ADVANCE_M = 0.03   # 這段時間至少要前進多少（Unity：失敗 ≤ 0.016、成功 ≥ 0.063）
_PRESS_RETRIES = 2           # 推不動時最多重壓幾次
_RETRY_BACKOFF_S = 2.0       # 重壓前抬起手臂後，以 _CREEP_MPS 後退多久（約 0.06 m）

_ALIGN, _ABOVE, _CREEP, _BACKOFF, _PRESS, _PUSH, _RELEASE, _LIFT, _RETREAT, _RETRACT = (
    "ALIGN", "ABOVE", "CREEP", "BACKOFF", "PRESS", "PUSH", "RELEASE", "LIFT", "RETREAT", "RETRACT")


@dataclass
class DoorParams:
    handle_label: str            # course_best.pt 的門把類別（red_bar）
    press_distance_m: float      # 放下手臂時 base_link 到門把的平面距離（Unity、實車各自量）
    distance_tolerance_m: float  # press_distance_m 的容許誤差；太近夾爪撞球、太遠壓不到球端
    center_tolerance: float      # 水平位置的容許誤差（−1..1 的比例）
    aim_x: float                 # 對位完成時門把框中心的水平位置（−1..1）；球端要在夾爪正下方，不一定是 0
    lost_timeout_s: float
    min_turn_radps: float        # 實車馬達死區；Unity 可設 0
    arm_settle_s: float
    creep_max_m: float           # 放下手臂後最多再靠近多少（front_min_m 的減少量）；0＝不貼近
    push_speed_mps: float
    push_time_s: float
    timeout_s: float
    retreat_s: float = 2.0       # 推完放開門把後後退幾秒；0＝不後退，車留在門口擋著門（模擬 S09）


class DoorOpening:
    def __init__(self, params: DoorParams) -> None:
        positive = ("press_distance_m", "distance_tolerance_m", "center_tolerance", "lost_timeout_s",
                    "push_speed_mps", "push_time_s", "timeout_s")
        bad = [name for name in positive if not getattr(params, name) > 0]
        if bad:
            raise ValueError(f"{'、'.join(bad)} 必須大於 0")
        if params.arm_settle_s < 0 or params.creep_max_m < 0 or params.retreat_s < 0:
            raise ValueError("arm_settle_s、creep_max_m、retreat_s 不可為負")
        if not -1.0 <= params.aim_x <= 1.0:
            raise ValueError("aim_x 必須在 −1..1 之間")
        if not 0.0 <= params.min_turn_radps <= _MAX_TURN_RADPS:
            raise ValueError(f"min_turn_radps 必須在 0–{_MAX_TURN_RADPS} rad/s 之間")
        if params.distance_tolerance_m >= params.press_distance_m:
            raise ValueError("distance_tolerance_m 必須小於 press_distance_m")
        if not params.handle_label:
            raise ValueError("handle_label 不可為空")
        self._params = params
        self.reset()

    def reset(self) -> None:
        self._phase = _ALIGN
        self._start_s: float | None = None
        self._phase_s: float | None = None
        self._last_seen_s: float | None = None
        self._last_ranged_s: float | None = None
        self._settled = 0
        self._creep_start_m: float | None = None   # 開始貼近時的 front_min_m
        self._best_front: tuple[float, float] | None = None   # (最小 front_min_m, 那時的時間)
        self._retries = 0                                     # 已重壓幾次
        self._push_ref: tuple[float, float] | None = None     # 前推第 _PUSH_CHECK_FROM_S 秒的位置
        self._push_checked = False

    def step(self, obs: Observation) -> tuple[Command, BehaviorStatus]:
        if self._start_s is None:
            self._start_s = obs.stamp_s
            self._last_seen_s = obs.stamp_s
            self._last_ranged_s = obs.stamp_s
        if obs.stamp_s - self._start_s > self._params.timeout_s:
            return self._fail()

        if self._phase == _ALIGN:
            return self._align(obs)
        if self._phase_s is None:
            self._phase_s = obs.stamp_s   # 上一次 send 已等手臂做完，從這裡開始算
        elapsed = obs.stamp_s - self._phase_s
        p = self._params
        if self._phase == _ABOVE:
            if elapsed < p.arm_settle_s:
                return Command(), BehaviorStatus.RUNNING
            return self._start_creep(obs)
        if self._phase == _CREEP:
            return self._creep(obs)
        if self._phase == _BACKOFF:
            if elapsed >= _BACKOFF_S:
                return self._enter(_PRESS, Command(arm_pose=PRESS_HANDLE))
            return Command(-_CREEP_MPS, 0.0), BehaviorStatus.RUNNING
        if self._phase == _PRESS:
            if elapsed >= p.arm_settle_s:
                cmd = self._enter(_PUSH, Command(p.push_speed_mps, 0.0, None, True))
                self._phase_s = obs.stamp_s   # 姿態沒變、send 不會阻塞：前推從這一次就開始算
                self._push_ref = None
                self._push_checked = False
                return cmd
            return Command(), BehaviorStatus.RUNNING
        if self._phase == _PUSH:
            return self._push(obs, elapsed)
        if self._phase == _RELEASE:
            if elapsed < p.arm_settle_s:
                return Command(), BehaviorStatus.RUNNING
            if elapsed < p.arm_settle_s + _RETRY_BACKOFF_S:
                return Command(-_CREEP_MPS, 0.0), BehaviorStatus.RUNNING
            return self._start_creep(obs)
        if self._phase == _LIFT:
            if elapsed >= p.arm_settle_s:
                if p.retreat_s == 0:
                    return self._enter(_RETRACT, Command(arm_pose=HOME))
                cmd = self._enter(_RETREAT, Command(-_RETREAT_MPS, 0.0))
                self._phase_s = obs.stamp_s   # 姿態沒變、send 不會阻塞
                return cmd
            return Command(), BehaviorStatus.RUNNING
        if self._phase == _RETREAT:
            if elapsed >= p.retreat_s:
                return self._enter(_RETRACT, Command(arm_pose=HOME))
            return Command(-_RETREAT_MPS, 0.0), BehaviorStatus.RUNNING
        # _RETRACT
        if elapsed >= p.arm_settle_s:
            return Command(), BehaviorStatus.SUCCEEDED
        return Command(), BehaviorStatus.RUNNING

    def _start_creep(self, obs: Observation) -> tuple[Command, BehaviorStatus]:
        """手臂在 ABOVE_HANDLE 停好之後：開始貼近（creep_max_m = 0 時直接壓）。"""
        if self._params.creep_max_m == 0:
            return self._enter(_PRESS, Command(arm_pose=PRESS_HANDLE))
        if not math.isfinite(obs.front_min_m):
            return self._fail()   # 門前沒有雷射讀值：沒辦法判斷碰到沒有
        self._phase = _CREEP
        self._phase_s = obs.stamp_s
        self._creep_start_m = obs.front_min_m
        self._best_front = (obs.front_min_m, obs.stamp_s)
        return Command(_CREEP_MPS, 0.0, None, True), BehaviorStatus.RUNNING

    def _push(self, obs: Observation, elapsed: float) -> tuple[Command, BehaviorStatus]:
        p = self._params
        if elapsed >= p.push_time_s:
            return self._enter(_LIFT, Command(arm_pose=HOME))
        if self._push_ref is None and elapsed >= _PUSH_CHECK_FROM_S:
            self._push_ref = (obs.pose.x, obs.pose.y)
        elif self._push_ref is not None and not self._push_checked and elapsed >= _PUSH_CHECK_S:
            self._push_checked = True
            moved = math.hypot(obs.pose.x - self._push_ref[0], obs.pose.y - self._push_ref[1])
            if moved < _PUSH_MIN_ADVANCE_M:
                # 推不動：門把沒壓下。抬起、後退一點，從貼近重來
                if self._retries >= _PRESS_RETRIES:
                    return self._fail()
                self._retries += 1
                return self._enter(_RELEASE, Command(arm_pose=ABOVE_HANDLE))
        return Command(p.push_speed_mps, 0.0, None, True), BehaviorStatus.RUNNING

    def _creep(self, obs: Observation) -> tuple[Command, BehaviorStatus]:
        if not math.isfinite(obs.front_min_m):
            return self._fail()
        best_m, best_s = self._best_front
        if obs.front_min_m < best_m - _STALL_EPS_M:
            self._best_front = (obs.front_min_m, obs.stamp_s)
        elif obs.stamp_s - best_s >= _STALL_S:
            # 碰到門把：退一點再壓，夾爪才不會卡在球前面
            self._phase = _BACKOFF
            self._phase_s = obs.stamp_s
            return Command(-_CREEP_MPS, 0.0), BehaviorStatus.RUNNING
        if self._creep_start_m - obs.front_min_m >= self._params.creep_max_m:
            return self._enter(_PRESS, Command(arm_pose=PRESS_HANDLE))
        return Command(_CREEP_MPS, 0.0, None, True), BehaviorStatus.RUNNING

    def _align(self, obs: Observation) -> tuple[Command, BehaviorStatus]:
        if obs.image_width <= 0:
            raise ValueError("Observation.image_width 必須大於 0")
        p = self._params
        det = self._pick(obs.detections)
        if det is None:
            self._settled = 0
            if obs.stamp_s - self._last_seen_s > p.lost_timeout_s:
                return Command(), BehaviorStatus.FAILED
            return Command(), BehaviorStatus.RUNNING   # 門前看不到門把：停著等，不亂轉

        self._last_seen_s = obs.stamp_s
        half_w = obs.image_width / 2.0
        error = ((det.box_xyxy[0] + det.box_xyxy[2]) / 2.0 - half_w) / half_w - p.aim_x
        centered = abs(error) <= p.center_tolerance
        w = 0.0 if centered else self._at_least_min(clamp(-_TURN_GAIN * error, _MAX_TURN_RADPS))

        if det.distance_m is None:
            self._settled = 0
            if obs.stamp_s - self._last_ranged_s > p.lost_timeout_s:
                return Command(), BehaviorStatus.FAILED
            return Command(0.0, w), BehaviorStatus.RUNNING   # 沒有距離：只轉向，不前後移
        self._last_ranged_s = obs.stamp_s

        dist_error = det.distance_m - p.press_distance_m
        in_range = abs(dist_error) <= p.distance_tolerance_m
        if centered and in_range:
            self._settled += 1
            if self._settled >= _SETTLE_TICKS:
                return self._enter(_ABOVE, Command(arm_pose=ABOVE_HANDLE))
            return Command(), BehaviorStatus.RUNNING
        self._settled = 0
        v = 0.0 if in_range else self._linear(dist_error, error)
        return Command(v, w), BehaviorStatus.RUNNING

    def _linear(self, dist_error: float, error: float) -> float:
        """距離誤差為正（太遠）前進、為負（太近）後退；水平誤差大時減速，達 cutoff 倍時不動。
        減速後仍不低於 _MIN_DIST_MPS：Unity 底盤 0.014 m/s 動不了，距離超出容差 3 mm 時卡了 34 s（S09 m6b）。"""
        scale = max(0.0, 1.0 - abs(error) / (_FORWARD_ERROR_CUTOFF * self._params.center_tolerance))
        if scale <= 0.0:
            return 0.0
        v = min(_MAX_DIST_MPS, max(_MIN_DIST_MPS, _DIST_GAIN * abs(dist_error) * scale))
        return math.copysign(v, dist_error)

    def _enter(self, phase: str, cmd: Command) -> tuple[Command, BehaviorStatus]:
        self._phase = phase
        self._phase_s = None
        return cmd, BehaviorStatus.RUNNING

    def _fail(self) -> tuple[Command, BehaviorStatus]:
        # 手臂已經放下時收回 HOME，RECOVERY 後退時才不會勾著門把
        arm = None if self._phase == _ALIGN else HOME
        return Command(arm_pose=arm), BehaviorStatus.FAILED

    def _pick(self, detections: list[Detection]) -> Detection | None:
        """同類別中選最近的（沒有距離的排最後），距離相同時選框最大的。"""
        same = [d for d in detections if d.label == self._params.handle_label]
        if not same:
            return None

        def key(d: Detection) -> tuple[float, float]:
            x1, y1, x2, y2 = d.box_xyxy
            dist = d.distance_m if d.distance_m is not None else math.inf
            return (dist, -(x2 - x1) * (y2 - y1))
        return min(same, key=key)

    def _at_least_min(self, w: float) -> float:
        if w == 0.0 or abs(w) >= self._params.min_turn_radps:
            return w
        return math.copysign(self._params.min_turn_radps, w)
