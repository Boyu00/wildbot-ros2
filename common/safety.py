"""基本安全（C）：對應 diagrams/class_core.puml 的 common.safety，規則見決策 D14、D15。

- SafetyGate：行為的速度在送出前經過這裡，夾到控制器上限；stop_distance_m 有設定時，
  前進方向（前進看 front_min_m、後退看 rear_min_m）太近就把線速度歸零；contact_mode 時略過距離檢查。
  只把速度歸零，不觸發狀態機事件（D15：SAFETY_STOP 只由 /team/estop 觸發）。
- ArmLimits：手臂指令的每個關節角都經 clamp_rad() 夾限；不認得的關節直接拒絕，不放行。

數值不寫在這裡：由呼叫端讀 configs/safety.yaml 後傳入。
"""
from __future__ import annotations

import math
from dataclasses import replace

from common.types import Command, Observation


class SafetyGate:
    def __init__(self, max_v_mps: float, max_w_radps: float, stop_distance_m: float | None = None) -> None:
        if not (max_v_mps > 0 and max_w_radps > 0):
            raise ValueError(f"速度上限必須 > 0，收到 {max_v_mps}、{max_w_radps}")
        if stop_distance_m is not None and not stop_distance_m > 0:
            raise ValueError(f"stop_distance_m 必須 > 0 或 None，收到 {stop_distance_m}")
        self.max_v_mps = float(max_v_mps)
        self.max_w_radps = float(max_w_radps)
        self.stop_distance_m = stop_distance_m

    def filter(self, cmd: Command, obs: Observation) -> Command:
        v = _clamp(cmd.v_mps, self.max_v_mps)
        w = _clamp(cmd.w_radps, self.max_w_radps)
        if self.stop_distance_m is not None and not cmd.contact_mode:
            if v > 0 and obs.front_min_m <= self.stop_distance_m:
                v = 0.0
            elif v < 0 and obs.rear_min_m <= self.stop_distance_m:
                v = 0.0
        return replace(cmd, v_mps=v, w_radps=w)


class ArmLimits:
    """limits_rad：關節名稱 → (下限, 上限)，單位 rad。"""

    def __init__(self, limits_rad: dict[str, tuple[float, float]]) -> None:
        if not limits_rad:
            raise ValueError("limits_rad 不可為空")
        for joint, (low, high) in limits_rad.items():
            if not (math.isfinite(low) and math.isfinite(high) and low < high):
                raise ValueError(f"{joint} 的夾限不合理：{low}–{high}")
        self._limits_rad = {joint: (float(low), float(high)) for joint, (low, high) in limits_rad.items()}

    def clamp_rad(self, joint: str, value_rad: float) -> float:
        if joint not in self._limits_rad:
            raise KeyError(f"沒有 {joint} 的夾限，拒絕送出（已知：{sorted(self._limits_rad)}）")
        if not math.isfinite(value_rad):
            raise ValueError(f"{joint} 的角度不是有限值：{value_rad}")
        low, high = self._limits_rad[joint]
        return min(max(value_rad, low), high)


def _clamp(value: float, limit: float) -> float:
    # NaN 或無限大的速度一律當成 0，不送出去
    if not math.isfinite(value):
        return 0.0
    return min(max(value, -limit), limit)
