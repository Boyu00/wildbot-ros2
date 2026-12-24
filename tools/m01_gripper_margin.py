#!/usr/bin/env python3
"""M01：由空夾與夾罐的夾爪角度，算 configs/arm_poses_real.yaml 的 gripper_empty_margin_deg。

ArmSkills.grasp() 的判斷（_ros_io_math.gripper_is_empty）：
    |夾合後實際角度 - gripper_closed_deg| <= gripper_empty_margin_deg  →  沒夾到

量法（車上，有人在旁）：`python3 tools/real_arm_teach.py grip-sample empty|can --out grip.yaml`
各做至少 5 次，會把每次夾合後 /joint_states 的夾爪角度（度）追加到 grip.yaml：

    closed_deg: 168.0          # 送出的夾合角度（= gripper_closed_deg）
    empty: [168.4, 168.9, ...] # 空夾
    can: [190.2, 191.0, ...]   # 夾直立罐

    python3 tools/m01_gripper_margin.py grip.yaml

margin 取兩群「離全合的距離」的正中間：(空夾最大距離 + 夾罐最小距離) / 2。
兩群重疊，或間隙 < MIN_GAP_DEG 時 exit 1：代表 /joint_states 分不出有沒有夾到（例如上游防卡死退太多），
不能填，要停下來討論。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import yaml

MIN_SAMPLES = 5
MIN_GAP_DEG = 2.0   # 兩群之間至少要有這麼大的間隙，兩邊各留 ≥ 1°。2026-12-15 實車：空夾、夾罐各 5 次各自只跳 0.24°（一格讀值），
                    # 間隙 2.6°（罐子夾在最深處，是間隙最小的情況）；組員 C 決定由 4° 降到 2°


def compute_margin(closed_deg: float, empty: list[float], can: list[float]) -> dict:
    """回傳 {margin_deg, empty_max_deg, can_min_deg, gap_deg}；樣本不夠或分不開時丟 ValueError。"""
    if len(empty) < MIN_SAMPLES or len(can) < MIN_SAMPLES:
        raise ValueError(f"空夾與夾罐各要 ≥ {MIN_SAMPLES} 次（收到 empty {len(empty)}、can {len(can)}）")
    empty_dist = [abs(float(a) - closed_deg) for a in empty]
    can_dist = [abs(float(a) - closed_deg) for a in can]
    empty_max = max(empty_dist)
    can_min = min(can_dist)
    gap = can_min - empty_max
    if gap < MIN_GAP_DEG:
        raise ValueError(
            f"分不開：空夾離全合最多 {empty_max:.1f}°、夾罐最少 {can_min:.1f}°，間隙 {gap:.1f}° < {MIN_GAP_DEG:.0f}°")
    return {"margin_deg": (empty_max + can_min) / 2.0, "empty_max_deg": empty_max, "can_min_deg": can_min,
            "gap_deg": gap}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("samples", help="grip-sample 存的 YAML")
    args = parser.parse_args(argv)
    data = yaml.safe_load(Path(args.samples).read_text(encoding="utf-8")) or {}
    if data.get("closed_deg") is None:
        print("缺少 closed_deg（送出的夾合角度）", file=sys.stderr)
        return 2
    try:
        out = compute_margin(float(data["closed_deg"]), data.get("empty") or [], data.get("can") or [])
    except ValueError as exc:
        print(exc, file=sys.stderr)
        return 1
    print(f"空夾 {len(data['empty'])} 次離全合最多 {out['empty_max_deg']:.1f}°；"
          f"夾罐 {len(data['can'])} 次最少 {out['can_min_deg']:.1f}°；間隙 {out['gap_deg']:.1f}°")
    print(f"gripper_empty_margin_deg: {out['margin_deg']:.1f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
