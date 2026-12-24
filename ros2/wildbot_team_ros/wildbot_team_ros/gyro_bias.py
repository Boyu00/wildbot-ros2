"""開機靜止量陀螺零偏（S22；負責：B）。純 Python。

只在確定沒動的時候估一次，之後固定扣掉，所以不會把行駛中的慢轉當成零偏。
代價：之後零偏漂移不會更新。
"""
from __future__ import annotations

import statistics


class GyroBiasEstimator:
    def __init__(self, min_samples: int = 100, max_std_radps: float = 0.02,
                 max_bias_radps: float = 0.1, settle_s: float = 1.0) -> None:
        self._min_samples = min_samples
        self._max_std = max_std_radps
        self._max_bias = max_bias_radps
        self._settle_s = settle_s
        self._window: list[tuple[float, float, float]] = []
        self._still_after_s = float("-inf")
        self.bias: tuple[float, float, float] | None = None

    def moving(self, t_s: float) -> None:
        """收到非零速度指令：丟掉已收的樣本，停車後再等 settle_s。"""
        self._window.clear()
        self._still_after_s = t_s + self._settle_s

    def add(self, t_s: float, gyro_radps: tuple[float, float, float]) -> None:
        if self.bias is not None or t_s < self._still_after_s:
            return
        self._window.append(gyro_radps)
        if len(self._window) < self._min_samples:
            return
        axes = list(zip(*self._window))
        mean = tuple(statistics.mean(a) for a in axes)
        if max(statistics.pstdev(a) for a in axes) <= self._max_std and max(map(abs, mean)) <= self._max_bias:
            self.bias = mean
        else:
            self._window.clear()     # 在晃或被轉動：整段重來
