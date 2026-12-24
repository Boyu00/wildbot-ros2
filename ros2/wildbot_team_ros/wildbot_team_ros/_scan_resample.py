"""把點數會變動的 2D 掃描重取樣成固定點數（N01；負責：B）。純 Python。

slam_toolbox（Karto）用第一筆掃描決定一圈幾點，之後點數不同的掃描一律拒收；實車 MS200 每圈 444–453 點。
"""
from __future__ import annotations

import math


def resample_ranges(ranges, angle_min: float, angle_increment: float, range_min: float, range_max: float,
                    beams: int) -> list[float]:
    """回傳 beams 個距離，第 i 個朝向 i·2π/beams。

    每個原始點用它自己那一圈的角度放到最近的格子；同一格取最近的距離，沒有有效點的格子是 inf。
    """
    step = 2.0 * math.pi / beams
    out = [math.inf] * beams
    for i, r in enumerate(ranges):
        if math.isfinite(r) and range_min <= r <= range_max:
            k = round((angle_min + i * angle_increment) / step) % beams
            out[k] = min(out[k], r)
    return out
