"""送回起始區的集合點與盲走（C，M02）：對應 diagrams/class_mission.puml 的 BlindDelivery。

送回改成兩段（deliver_staging_m > 0、held_target_offset_m > 0、航點檔沒有 deliver 時；組員 A 2026-12-21）：
Nav2 只開到集合點＝home 往車回來那一側 deliver_staging_m、車頭朝 home（規劃不到就繞 home 每 10° 換一個，
都不行才照舊開往 home），到了之後盲走：先原地轉向 home，再以 deliver_blind_mps 直線往 home 開，
罐子（held_target_position()）到 home 才放：離 home ≤ _BLIND_RELEASE_TOL_M，或已走過離 home 最近的位置。
走集合點時不用 release_radius_m 提早放（組員 A 2026-12-21：進 0.2 m 就放，罐子落在起始區外；
起始區是固定的，放的位置也要固定＝航點檔的 home）。盲走不用 Nav2 規劃：已放下的罐子在 home 旁，Nav2 把它們當障礙物，
開往 home 會規劃失敗（實車 bag field_task1_20261221_132918 第四個罐子 NAV_FAILED 兩次）。
雷射看不到地上的罐子，盲走時夾著的罐子可能碰到已放下的。SafetyGate 的前方停車預設關閉（safety.yaml），
所以盲走自己看雷射：前方 ≤ deliver_blind_stop_m（> 0 時）就不前進（別台車、地圖上沒有的東西），一直擋住由盲走逾時收。
集合點還要讓盲走那段直線（集合點 → 罐子到 home 時的車身中心）全程離地圖障礙物 ≥ standoff_clearance_m（有 clearance 時），
不然換下一個角度（組員 A：注意盲走會不會卡到車身）。
盲走走超過 deliver_staging_m + _BLIND_EXTRA_M 還沒到就照樣放（起始區夠大，超過沒關係）；
超過預估時間（被 SafetyGate 擋住）→ NAV_FAILED。
"""
from __future__ import annotations

import math
from typing import Callable

from common.mission.standoff import STANDOFF_OFFSETS_RAD
from common.mission.states import MissionEvent
from common.types import Command, Navigator, Observation, Pose2D, RobotIO, clamp, wrap_angle

# 送回盲走（實作細節）：方位差大於 _BLIND_ALIGN_RAD 時原地轉、不前進；走超過集合點距離加這段還沒進半徑就照樣放
_BLIND_ALIGN_RAD = 0.15
_CORRIDOR_STEP_M = 0.05      # 盲走路線檢查的取樣間距
_BLIND_TURN_GAIN = 1.0
_BLIND_MAX_TURN_RADPS = 0.5
_BLIND_EXTRA_M = 0.2
_BLIND_RELEASE_TOL_M = 0.05   # 罐子離 home 這麼近就放
_BLIND_PASSED_M = 0.02        # 離 home 的距離比最近時大這麼多＝已走過，放下
_BLIND_TIMEOUT_FACTOR = 2.0
_BLIND_TIMEOUT_MARGIN_S = 10.0


class BlindDelivery:
    def __init__(
        self,
        *,
        io: RobotIO,
        navigator: Navigator,
        home: Pose2D,
        staging_m: float,
        speed_mps: float,
        stop_m: float,
        held_offset_m: float,
        clearance: Callable[[Pose2D], float | None] | None,
        standoff_clearance_m: float,
        log: Callable[[str], None],
    ) -> None:
        self._io = io
        self._nav = navigator
        self._home = home
        self._staging_m = staging_m
        self._speed_mps = speed_mps
        self._stop_m = stop_m
        self._held_offset_m = held_offset_m
        self._clearance = clearance
        self._standoff_clearance_m = standoff_clearance_m
        self._log = log
        self._start: tuple[Pose2D, float] | None = None   # 盲走開始的位姿（odom 優先）與時間；None＝沒在盲走
        self._nearest_m = math.inf                        # 盲走對正後，罐子離 home 最近的距離

    def active(self) -> bool:
        return self._start is not None

    def start(self, now_s: float) -> None:
        self._start = (_travel_pose(self._io.observe()), now_s)
        self._nearest_m = math.inf

    def cancel(self) -> None:
        self._start = None

    def staging_goal(self) -> Pose2D | None:
        """送回的集合點：home 往車目前那一側 deliver_staging_m、車頭朝 home；規劃不到就繞 home 每 10° 換。
        車已經在這個距離內時用車目前的位置（Nav2 只原地轉向）。都規劃不到回 None（照舊開往 home）。"""
        home, pose = self._home, self._io.observe().pose
        dist = math.hypot(pose.x - home.x, pose.y - home.y)
        base = math.atan2(pose.y - home.y, pose.x - home.x) if dist > 1e-3 else pose.yaw + math.pi
        if dist <= self._staging_m:
            return Pose2D(pose.x, pose.y, wrap_angle(base + math.pi))
        for offset in (0.0,) + STANDOFF_OFFSETS_RAD:
            a = base + offset
            goal = Pose2D(home.x + self._staging_m * math.cos(a), home.y + self._staging_m * math.sin(a),
                          wrap_angle(a + math.pi))
            if self._corridor_clear(goal, a) and self._nav.path_length(goal) is not None:
                if offset:
                    self._log(f"集合點原方向規劃不到或盲走路線太靠近障礙物，改用 {math.degrees(offset):+.0f}° 的 {goal}")
                return goal
        self._log("集合點都規劃不到，照舊開往 home")
        return None

    def step(self, now_s: float, held: Pose2D | None) -> tuple[Command | None, MissionEvent | None, str]:
        """送回第二段：轉向 home 再直線慢開（不經 Nav2）。held：夾爪上罐子的位置。
        回傳（要送的速度, 事件, 原因）；速度由 MissionRunner 經 SafetyGate 送出。"""
        obs = self._io.observe()
        start, start_s = self._start
        here = _travel_pose(obs)
        travelled = math.hypot(here.x - start.x, here.y - start.y)
        if travelled >= self._staging_m + _BLIND_EXTRA_M:
            return None, MissionEvent.ARRIVED_HOME_WITH_TARGET, f"盲走 {travelled:.2f} m 還沒到 home，照樣放下"
        limit_s = (self._staging_m / self._speed_mps) * _BLIND_TIMEOUT_FACTOR + _BLIND_TIMEOUT_MARGIN_S
        if now_s - start_s > limit_s:
            return None, MissionEvent.NAV_FAILED, f"盲走超過 {limit_s:.0f} s（前方被擋？）"
        home = self._home
        error = wrap_angle(math.atan2(home.y - obs.pose.y, home.x - obs.pose.x) - obs.pose.yaw)
        if held is not None and abs(error) <= _BLIND_ALIGN_RAD:
            # 只在對正後判斷：原地轉向時罐子繞著車轉，離 home 的距離會先變大
            d = math.hypot(held.x - home.x, held.y - home.y)
            if d <= _BLIND_RELEASE_TOL_M or d > self._nearest_m + _BLIND_PASSED_M:
                return (None, MissionEvent.ARRIVED_HOME_WITH_TARGET,
                        f"目標 ({held.x:.2f}, {held.y:.2f}) 到 home（離 {d:.2f} m）")
            self._nearest_m = min(self._nearest_m, d)
        w = clamp(_BLIND_TURN_GAIN * error, _BLIND_MAX_TURN_RADPS)
        v = self._speed_mps if abs(error) <= _BLIND_ALIGN_RAD else 0.0
        if v > 0 and self._stop_m > 0 and obs.front_min_m <= self._stop_m:
            v = 0.0     # 前方有東西：停著等，一直擋住由上面的逾時收
            self._log(f"盲走前方 {obs.front_min_m:.2f} m 有東西，停住")
        return Command(v_mps=v, w_radps=w), None, ""

    def _corridor_clear(self, staging: Pose2D, angle: float) -> bool:
        """盲走那段直線（集合點 → 罐子到 home 時的車身中心＝home 往 angle 方向 held_target_offset_m）
        每 _CORRIDOR_STEP_M 一點，都要離地圖障礙物 ≥ standoff_clearance_m；沒有地圖或沒設時不檢查。"""
        if self._clearance is None or self._standoff_clearance_m <= 0:
            return True
        home = self._home
        end = (home.x + self._held_offset_m * math.cos(angle), home.y + self._held_offset_m * math.sin(angle))
        length = math.hypot(staging.x - end[0], staging.y - end[1])
        steps = max(1, int(math.ceil(length / _CORRIDOR_STEP_M)))
        for i in range(steps + 1):
            f = i / steps
            c = self._clearance(Pose2D(staging.x + (end[0] - staging.x) * f, staging.y + (end[1] - staging.y) * f, 0.0))
            if c is not None and c < self._standoff_clearance_m:
                return False
        return True


def _travel_pose(obs: Observation) -> Pose2D:
    """算走了多遠用 odom 位姿（不受定位修正跳動），沒有才用 map 位姿（同 TargetApproach）。"""
    return obs.odom_pose if obs.odom_pose is not None else obs.pose
