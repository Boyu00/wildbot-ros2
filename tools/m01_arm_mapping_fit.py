#!/usr/bin/env python3
"""M01：由「實車角度 ↔ Unity 偏移」的對照點，算 configs/arm_sim_mapping.yaml 的 real_zero_deg 與 sign。

換算式（unity_codec.py 的 ArmSimMapping）：unity_offset_deg = sign * (real_deg - real_zero_deg)

對照點怎麼來（步驟見 docs/notes/M06_實車上線準備.md「M01 手臂」）：
1. 實車用 tools/real_arm_teach.py 擺一個姿態，從側面拍照，記下 /joint_states 的角度（度）；
2. Unity 用 tools/sim_arm_teach.py 把手臂調到照片上同樣的樣子，記下印出的 Unity axis1／axis2／gripper；
3. 每個關節至少 2 個相差 ≥ 30° 的點（只有 1 個點時判斷不了 sign）。

輸入 YAML：
    arm_1_joint: [[real_deg, unity_deg], [real_deg, unity_deg], ...]
    arm_2_joint: [...]
    gripper_joint: [...]

    python3 tools/m01_arm_mapping_fit.py pairs.yaml

輸出每個關節的 sign、real_zero_deg、殘差（度）。最大殘差 > 5°，或 |斜率| 不在 1 ± 0.1 時 exit 1：代表照片對照不準，
或該關節在 Unity 與實車不是 1:1，不能用這個換算式，要停下來討論（只靠殘差擋不住：2 個點、斜率 0.8 時殘差只有 ±4°）。
三個關節都要有對照點；缺任何一個 exit 2，不能只填一部分。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import yaml

MAX_RESIDUAL_DEG = 5.0
MIN_SPAN_DEG = 30.0
MAX_SLOPE_ERROR = 0.1   # |斜率| 要在 1 ± 0.1 內


def fit_joint(pairs: list[tuple[float, float]]) -> dict:
    """回傳 {sign, real_zero_deg, slope, residuals_deg}；點不夠時丟 ValueError。

    sign 由最小平方斜率的正負決定；real_zero_deg 在 sign 固定、斜率 1 的前提下取平均：
    real_zero = mean(real - sign * unity)。slope 另外回報，|slope| 離 1 太遠表示不是 1:1。
    """
    if len(pairs) < 2:
        raise ValueError("至少要 2 個對照點")
    real = [float(r) for r, _ in pairs]
    unity = [float(u) for _, u in pairs]
    if max(unity) - min(unity) < MIN_SPAN_DEG:
        raise ValueError(f"Unity 角度的範圍要 ≥ {MIN_SPAN_DEG:.0f}°（收到 {min(unity):.1f}–{max(unity):.1f}°）")
    n = len(pairs)
    mr, mu = sum(real) / n, sum(unity) / n
    var_r = sum((r - mr) ** 2 for r in real)
    if var_r == 0:
        raise ValueError("實車角度全部相同，算不出斜率")
    cov = sum((r - mr) * (u - mu) for r, u in zip(real, unity))
    slope = cov / var_r            # d unity / d real
    sign = 1 if slope > 0 else -1
    zero = sum(r - sign * u for r, u in zip(real, unity)) / n
    residuals = [u - sign * (r - zero) for r, u in zip(real, unity)]
    return {"sign": sign, "real_zero_deg": zero, "slope": slope, "residuals_deg": residuals}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("pairs", help="對照點 YAML")
    args = parser.parse_args(argv)
    data = yaml.safe_load(Path(args.pairs).read_text(encoding="utf-8")) or {}
    worst = 0.0
    bad_slope = []
    for joint in ("arm_1_joint", "arm_2_joint", "gripper_joint"):
        if joint not in data:
            print(f"{joint}：沒有對照點（三個關節都要有）", file=sys.stderr)
            return 2
        try:
            fit = fit_joint([tuple(p) for p in data[joint]])
        except ValueError as exc:
            print(f"{joint}：{exc}", file=sys.stderr)
            return 2
        res = fit["residuals_deg"]
        worst = max(worst, max(abs(r) for r in res))
        if abs(abs(fit["slope"]) - 1.0) > MAX_SLOPE_ERROR:
            bad_slope.append(f"{joint} {fit['slope']:+.3f}")
        print(f"{joint}：sign {fit['sign']:+d}、real_zero_deg {fit['real_zero_deg']:.1f}"
              f"｜斜率 {fit['slope']:+.3f}（應接近 ±1）｜殘差 {', '.join(f'{r:+.1f}' for r in res)}°（{len(res)} 點）")
    if worst > MAX_RESIDUAL_DEG:
        print(f"最大殘差 {worst:.1f}° > {MAX_RESIDUAL_DEG:.0f}°：不要寫進 arm_sim_mapping.yaml", file=sys.stderr)
        return 1
    if bad_slope:
        print(f"斜率不是 1:1（{'、'.join(bad_slope)}，要在 ±{1 - MAX_SLOPE_ERROR:.1f}–{1 + MAX_SLOPE_ERROR:.1f}）："
              "不要寫進 arm_sim_mapping.yaml", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
