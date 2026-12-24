"""S18：從 rosbag 量 /scan 的距離雜訊，對照模擬的 scan_range_noise_std_m。

    python3 tools/s18_scan_noise.py <bag 資料夾>                 # 自動找車靜止的時段
    python3 tools/s18_scan_noise.py <bag> --start 2 --end 30     # 只用 bag 開頭算起 2–30 s
    python3 tools/s18_scan_noise.py <bag> --no-odom              # bag 裡沒有 odom 時（要自己確定車沒動）

做法：車靜止時，同一條射線的距離隨時間的變化就是雜訊。每條射線取
1.4826×MAD（對偶發離群值穩健）當標準差，依距離分組；物體邊緣的射線
（和左右鄰居中位數差超過 --edge-jump-m）會混到前後兩個面，另外排除。
同時報告掉點率（inf、nan、超出 range_min–range_max 的比例）與掃描頻率。

需要 ROS 2 Jazzy（rosbag2_py、rclpy），在容器內執行；統計函式不需要 ROS（tests/test_s18_scan_noise.py）。
實車 bag 用 E01 的 e01_static；模擬 bag 用同一支工具量，兩邊數字並排記入 docs/test_log.md。
"""
import argparse
import math
import sys
from dataclasses import dataclass

import numpy as np

MAD_TO_STD = 1.4826
DISTANCE_BINS_M = (0.0, 0.5, 1.0, 2.0, 4.0, 8.0, math.inf)
STATIC_LINEAR_MPS = 0.005
STATIC_ANGULAR_RADPS = 0.01


@dataclass
class BinStats:
    lo_m: float
    hi_m: float
    beams: int
    median_std_m: float
    p90_std_m: float


@dataclass
class ScanNoiseReport:
    scans: int
    beams_per_scan: int
    rate_hz: float
    dropout_ratio: float          # 所有射線×時間中無效讀值的比例
    always_invalid_beams: int     # 整段都沒有有效讀值的射線
    edge_beams: int               # 因位在物體邊緣而排除的射線
    bins: list


def valid_mask(ranges: np.ndarray, range_min: float, range_max: float) -> np.ndarray:
    return np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)


def beam_noise(ranges: np.ndarray, range_min: float, range_max: float,
               min_valid_ratio: float = 0.9, edge_jump_m: float = 0.05):
    """ranges：T×N（T 筆掃描、N 條射線）。回傳每條射線的 (中位距離, 穩健標準差, 是否採用, 是否邊緣)。"""
    if ranges.ndim != 2 or ranges.shape[0] < 2:
        raise ValueError(f"需要至少 2 筆掃描的 T×N 陣列，收到 {ranges.shape}")
    r = np.where(valid_mask(ranges, range_min, range_max), ranges, np.nan)
    valid_ratio = np.mean(~np.isnan(r), axis=0)
    usable = valid_ratio >= min_valid_ratio
    med = np.full(r.shape[1], np.nan)
    std = np.full(r.shape[1], np.nan)
    if np.any(usable):
        med[usable] = np.nanmedian(r[:, usable], axis=0)
        mad = np.nanmedian(np.abs(r[:, usable] - med[usable]), axis=0)
        std[usable] = MAD_TO_STD * mad
    # 邊緣：與左右鄰居（環狀，全周掃描）任一中位距離差超過門檻；鄰居無效也算邊緣。
    left, right = np.roll(med, 1), np.roll(med, -1)
    with np.errstate(invalid="ignore"):
        edge = usable & ~((np.abs(med - left) <= edge_jump_m) & (np.abs(med - right) <= edge_jump_m))
    return med, std, usable & ~edge, edge


def summarize(ranges: np.ndarray, stamps_s: np.ndarray, range_min: float, range_max: float,
              min_valid_ratio: float = 0.9, edge_jump_m: float = 0.05) -> ScanNoiseReport:
    med, std, use, edge = beam_noise(ranges, range_min, range_max, min_valid_ratio, edge_jump_m)
    valid = valid_mask(ranges, range_min, range_max)
    span = float(stamps_s[-1] - stamps_s[0])
    rate = (len(stamps_s) - 1) / span if span > 0 else float("nan")
    bins = []
    for lo, hi in zip(DISTANCE_BINS_M[:-1], DISTANCE_BINS_M[1:]):
        sel = use & (med >= lo) & (med < hi)
        if np.any(sel):
            bins.append(BinStats(lo, hi, int(np.sum(sel)), float(np.median(std[sel])),
                                 float(np.percentile(std[sel], 90))))
        else:
            bins.append(BinStats(lo, hi, 0, float("nan"), float("nan")))
    return ScanNoiseReport(scans=ranges.shape[0], beams_per_scan=ranges.shape[1], rate_hz=rate,
                           dropout_ratio=float(1.0 - np.mean(valid)),
                           always_invalid_beams=int(np.sum(~np.any(valid, axis=0))),
                           edge_beams=int(np.sum(edge)), bins=bins)


def static_windows(odom_t: np.ndarray, odom_v: np.ndarray, odom_w: np.ndarray,
                   min_len_s: float = 3.0):
    """odom 速度都低於門檻的連續時段 [(t0, t1), ...]，只留長度 ≥ min_len_s 的。"""
    still = (np.abs(odom_v) < STATIC_LINEAR_MPS) & (np.abs(odom_w) < STATIC_ANGULAR_RADPS)
    out, start = [], None
    for t, s in zip(odom_t, still):
        if s and start is None:
            start = t
        elif not s and start is not None:
            if t - start >= min_len_s:
                out.append((start, t))
            start = None
    if start is not None and odom_t[-1] - start >= min_len_s:
        out.append((start, odom_t[-1]))
    return out


# ---------- 讀 bag（需要 ROS 2） ----------

def read_bag(path: str, scan_topic: str, odom_topic: str | None):
    try:
        import rosbag2_py
    except ImportError:
        raise SystemExit("找不到 rosbag2_py：要在 ROS 2 Jazzy 容器內執行（source /opt/ros/jazzy/setup.bash）")
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=""),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if scan_topic not in types:
        raise SystemExit(f"bag 裡沒有 {scan_topic}；有：{sorted(types)}")
    if odom_topic and odom_topic not in types:
        raise SystemExit(f"bag 裡沒有 {odom_topic}（要自己確定車沒動就加 --no-odom）；有：{sorted(types)}")
    scan_cls = get_message(types[scan_topic])
    odom_cls = get_message(types[odom_topic]) if odom_topic else None
    scans, odom = [], []
    while reader.has_next():
        topic, data, bag_ns = reader.read_next()
        if topic == scan_topic:
            scans.append((bag_ns * 1e-9, deserialize_message(data, scan_cls)))
        elif odom_topic and topic == odom_topic:
            m = deserialize_message(data, odom_cls)
            odom.append((bag_ns * 1e-9, m.twist.twist.linear.x, m.twist.twist.angular.z))
    if len(scans) < 2:
        raise SystemExit(f"{scan_topic} 只有 {len(scans)} 筆")
    return scans, odom


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--scan-topic", default="/scan")
    ap.add_argument("--odom-topic", default="/base_controller/odom")
    ap.add_argument("--no-odom", action="store_true", help="不用 odom 判斷靜止，整段（或 --start/--end）都算")
    ap.add_argument("--start", type=float, help="bag 開頭算起的秒數")
    ap.add_argument("--end", type=float)
    ap.add_argument("--min-valid-ratio", type=float, default=0.9)
    ap.add_argument("--edge-jump-m", type=float, default=0.05)
    args = ap.parse_args(argv)

    scans, odom = read_bag(args.bag, args.scan_topic, None if args.no_odom else args.odom_topic)
    t0 = scans[0][0]
    lo = t0 + args.start if args.start is not None else -math.inf
    hi = t0 + args.end if args.end is not None else math.inf
    if not args.no_odom:
        if not odom:
            raise SystemExit(f"{args.odom_topic} 沒有資料")
        o = np.array(odom)
        wins = [(a, b) for a, b in static_windows(o[:, 0], o[:, 1], o[:, 2]) if b > lo and a < hi]
        if not wins:
            raise SystemExit("找不到車靜止 ≥ 3 s 的時段（odom |v|<0.005 m/s、|w|<0.01 rad/s）")
        a, b = max(wins, key=lambda w: w[1] - w[0])
        # 前後各去掉 0.5 s：剛停或快要動時車還在晃。
        lo, hi = max(lo, a + 0.5), min(hi, b - 0.5)
        print(f"靜止時段：bag 第 {lo - t0:.1f}–{hi - t0:.1f} s（共找到 {len(wins)} 段，用最長的）")
    sel = [(t, m) for t, m in scans if lo <= t <= hi]
    if len(sel) < 10:
        raise SystemExit(f"時段內只有 {len(sel)} 筆掃描，至少要 10 筆")
    n = len(sel[0][1].ranges)
    if any(len(m.ranges) != n for _, m in sel):
        raise SystemExit("掃描的射線數不固定，這支工具不處理")
    first = sel[0][1]
    ranges = np.array([m.ranges for _, m in sel], dtype=float)
    stamps = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in sel])
    rep = summarize(ranges, stamps, first.range_min, first.range_max,
                    args.min_valid_ratio, args.edge_jump_m)

    print(f"frame_id={first.header.frame_id}  射線 {n} 條  "
          f"角度 {math.degrees(first.angle_min):.1f}–{math.degrees(first.angle_max):.1f}°、"
          f"每 {math.degrees(first.angle_increment):.3f}°  range {first.range_min}–{first.range_max} m")
    print(f"掃描 {rep.scans} 筆、頻率 {rep.rate_hz:.2f} Hz（header 時間戳）")
    print(f"掉點率 {rep.dropout_ratio * 100:.1f}%、整段無效的射線 {rep.always_invalid_beams} 條、"
          f"邊緣排除 {rep.edge_beams} 條")
    print("距離 (m)      射線數  標準差中位數 (mm)  P90 (mm)")
    for b in rep.bins:
        hi_txt = "∞" if math.isinf(b.hi_m) else f"{b.hi_m:g}"
        if b.beams:
            print(f"{b.lo_m:g}–{hi_txt:<8}  {b.beams:6d}  {b.median_std_m * 1000:17.1f}  {b.p90_std_m * 1000:8.1f}")
        else:
            print(f"{b.lo_m:g}–{hi_txt:<8}  {0:6d}  {'—':>17}  {'—':>8}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
