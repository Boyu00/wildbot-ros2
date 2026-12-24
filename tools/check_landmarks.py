#!/usr/bin/env python3
"""S19 驗收：自動產生的航點對照 Unity 場景座標（configs/landmarks_gold_sim.yaml）。

    python tools/check_landmarks.py <auto.yaml> configs/landmarks_gold_sim.yaml

對照座標是人從 Unity Inspector 抄的（map x＝Unity Z、y＝−Unity X），要在看辨識結果之前寫好（D12）：
  home: {x, y, yaw_deg}   bridge_ramp_a: {x, y}   bridge_ramp_b: {x, y}   door_front: {x, y}
門檻：home ≤ 0.10 m 且 ≤ 5°；橋入口與出口到兩坡道端點連線的距離 ≤ 0.10 m，
且各在對應端點外 0.2～0.8 m；door_front ≤ 0.15 m。每個標籤的 sources 要是 auto。
有任何不符或缺項：印出實際誤差，結束碼 1。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import yaml

HOME_M, HOME_DEG = 0.10, 5.0
BRIDGE_LATERAL_M = 0.10
BRIDGE_OUTSIDE_M = (0.2, 0.8)
DOOR_M = 0.15
LABELS = ("home", "bridge_end_a", "bridge_end_b", "door_front")


def compare(auto: dict, gold: dict) -> list[str]:
    errors = []
    sources = auto.get("sources", {})
    for label in LABELS:
        if label not in auto:
            errors.append(f"{label}：缺項")
        elif sources.get(label) != "auto":
            errors.append(f"{label}：來源是 {sources.get(label)!r}，不是 auto")
    if "home" in auto:
        d = math.hypot(auto["home"]["x"] - gold["home"]["x"], auto["home"]["y"] - gold["home"]["y"])
        a = abs(math.remainder(auto["home"]["yaw_deg"] - gold["home"]["yaw_deg"], 360.0))
        if d > HOME_M or a > HOME_DEG:
            errors.append(f"home：位置差 {d:.2f} m（上限 {HOME_M}）、航向差 {a:.1f}°（上限 {HOME_DEG}）")
    if "bridge_end_a" in auto and "bridge_end_b" in auto:
        ra = (gold["bridge_ramp_a"]["x"], gold["bridge_ramp_a"]["y"])
        rb = (gold["bridge_ramp_b"]["x"], gold["bridge_ramp_b"]["y"])
        length = math.dist(ra, rb)
        ux, uy = (rb[0] - ra[0]) / length, (rb[1] - ra[1]) / length
        for label in ("bridge_end_a", "bridge_end_b"):
            dx, dy = auto[label]["x"] - ra[0], auto[label]["y"] - ra[1]
            along, lateral = dx * ux + dy * uy, abs(-dx * uy + dy * ux)
            outside = -along if along < length / 2 else along - length    # 在最近那個端點外多遠
            if lateral > BRIDGE_LATERAL_M:
                errors.append(f"{label}：橫向偏離橋中線 {lateral:.2f} m（上限 {BRIDGE_LATERAL_M}）")
            if not BRIDGE_OUTSIDE_M[0] <= outside <= BRIDGE_OUTSIDE_M[1]:
                errors.append(f"{label}：在坡道端點外 {outside:.2f} m（要在 {BRIDGE_OUTSIDE_M[0]}～{BRIDGE_OUTSIDE_M[1]}）")
        sides = sorted(((auto[k]["x"] - ra[0]) * ux + (auto[k]["y"] - ra[1]) * uy) for k in ("bridge_end_a", "bridge_end_b"))
        if not (sides[0] < length / 2 < sides[1]):
            errors.append("bridge_end_a 與 bridge_end_b 在橋的同一側")
    if "door_front" in auto:
        d = math.hypot(auto["door_front"]["x"] - gold["door_front"]["x"],
                       auto["door_front"]["y"] - gold["door_front"]["y"])
        if d > DOOR_M:
            errors.append(f"door_front：位置差 {d:.2f} m（上限 {DOOR_M}）")
    return errors


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print(__doc__, file=sys.stderr)
        return 2
    try:
        auto = yaml.safe_load(Path(argv[0]).read_text(encoding="utf-8"))
        gold = yaml.safe_load(Path(argv[1]).read_text(encoding="utf-8"))
    except OSError as error:
        print(f"錯誤：{error}", file=sys.stderr)
        return 2
    errors = compare(auto, gold)
    for line in errors:
        print(f"不符：{line}")
    print("全部符合" if not errors else f"共 {len(errors)} 項不符")
    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
