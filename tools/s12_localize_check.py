"""S12 驗收：TargetLocalizerNode 的目標位置對 Unity 真值，10 個車位、0.3–1.5 m、誤差 ≤ 0.05 m。

真值只用在這支驗收腳本（決策 D12），來自 Unity 的 StudentTargetProbe（unity_patch/Assets/Scripts/Validation）：
Play 中按 F10，把每隻熊貓（Panda_LocalTest*）在 RGBDcamera 光學座標的位置附加到
Unity 專案的 Logs/s12_truth.txt。真值點是熊貓所有 Renderer 外框的中心。

比的是什麼：
- /team/detections_3d（base_link）對真值中心，平面（x、y）誤差 ≤ 0.05 m 才算通過。
  不比 /team/target_points（map）：那會把 AMCL 的誤差算進 S12。
- 真值從相機光學座標轉到 base_link，用的是橋接節點發布的同一個靜態 TF；這個 TF 由 S16 驗證過
  （地面反投影 z 中位數 −1.9 mm），所以這裡量的是深度＋反投影的誤差。
- TLN 的點在熊貓朝向相機的表面上，不是中心（見 target_localizer_node.py）。表面偏移只當診斷印出，
  判定一律用中心；誤差若偏一個半徑左右，是 TLN 要補償的發現，不改真值點。
- 距離範圍用相機到真值中心的直線距離（深度相機的量測距離）：0.3 m 約是 base_link 前 0.42 m。

一個車位算一個點：車停穩（窗口內 odom 位置移動 ≤ 1 cm、航向 ≤ 0.5°）後在窗口內收 detections_3d，每隻熊貓取中位數。
同一車位看到幾隻都比；車位通過＝範圍內至少一隻配對成功且全部 ≤ 0.05 m。

用法（WSL，已 source ROS 2 與工作區；先在 Unity 按 Play、車落定）：
    ros2 launch / ros2 run 起 unity_bridge_node、detector_node、target_localizer_node（不需要 Nav2、AMCL）
    （Unity 沒套 S15 的 IMU patch 時，橋接節點加 -p sim_odom:=physics，不然沒有 odom、無法判斷車停穩）
    python3 tools/s12_localize_check.py [--truth-file /mnt/d/PhysicalAI_final_project/Logs/s12_truth.txt]
每個車位：用鍵盤把車開到新位置、停好，在 Unity 的 Game 視窗按 F10；腳本看到新的真值就自動收 3 秒偵測，
不用回終端機。開始前按過的 F10 不算。
"""
from __future__ import annotations

import argparse
import json
import math
import re
import statistics
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

MAX_ERROR_M = 0.05
MIN_RANGE_M, MAX_RANGE_M = 0.3, 1.5
REQUIRED_PLACEMENTS = 10
GATE_M = 0.25           # 偵測點離真值中心超過這個距離就不算同一隻
MIN_DETECTIONS = 5      # 一個車位、一隻熊貓至少要幾次偵測才取中位數
# 車停穩：窗口內 odom 位置離第一筆 ≤ 1 cm、航向 ≤ 0.5°。不用速度判斷：模擬靜止時 odom 速度偶爾跳到 0.02 m/s。
MAX_STILL_MOVE_M = 0.01
MAX_STILL_TURN_RAD = math.radians(0.5)

_BEGIN = re.compile(r"S12_TRUTH begin seq=(\d+) unix=(\d+)")
_ITEM = re.compile(r"S12_TRUTH name=(\S+) x=(\S+) y=(\S+) z=(\S+) size_x=(\S+) size_y=(\S+) size_z=(\S+)")
# S13 起探針另外記 Unity 世界座標（舊檔沒有這些欄位，解析成 None）
_WORLD = re.compile(r"world_x=(\S+) world_y=(\S+) world_z=(\S+)")
_CAMERA = re.compile(r"S12_TRUTH camera world_x=(\S+) world_y=(\S+) world_z=(\S+) fwd_x=(\S+) fwd_z=(\S+)")


@dataclass
class TruthTarget:
    name: str
    optical: tuple[float, float, float]
    size: tuple[float, float, float]
    world: tuple[float, float, float] | None = None   # Unity 世界座標（x、y 上、z）


@dataclass
class TruthBlock:
    seq: int
    unix: int
    targets: list[TruthTarget] = field(default_factory=list)
    camera: tuple[float, float, float, float, float] | None = None   # 相機世界 x、y、z 與朝向 fwd_x、fwd_z


def parse_truth(text: str) -> list[TruthBlock]:
    """Logs/s12_truth.txt → 每次按 F10 一個 block（沒有 end 的不完整 block 丟掉）。"""
    blocks: list[TruthBlock] = []
    current: TruthBlock | None = None
    for line in text.splitlines():
        m = _BEGIN.search(line)
        if m:
            current = TruthBlock(int(m.group(1)), int(m.group(2)))
            continue
        if current is None:
            continue
        m = _CAMERA.search(line)
        if m:
            current.camera = tuple(float(g) for g in m.groups())
            continue
        m = _ITEM.search(line)
        if m:
            v = [float(g) for g in m.groups()[1:]]
            w = _WORLD.search(line[m.end():])
            world = tuple(float(g) for g in w.groups()) if w else None
            current.targets.append(TruthTarget(m.group(1), (v[0], v[1], v[2]), (v[3], v[4], v[5]), world))
        elif "S12_TRUTH end" in line:
            blocks.append(current)
            current = None
    return blocks


def rotate(q: tuple[float, float, float, float], v: tuple[float, float, float]) -> tuple[float, float, float]:
    """四元數 (x, y, z, w) 旋轉向量 v。"""
    qx, qy, qz, qw = q
    # t = 2 * cross(q_vec, v)；v' = v + w * t + cross(q_vec, t)
    tx = 2 * (qy * v[2] - qz * v[1])
    ty = 2 * (qz * v[0] - qx * v[2])
    tz = 2 * (qx * v[1] - qy * v[0])
    return (v[0] + qw * tx + (qy * tz - qz * ty),
            v[1] + qw * ty + (qz * tx - qx * tz),
            v[2] + qw * tz + (qx * ty - qy * tx))


def to_base(translation, rotation, point) -> tuple[float, float, float]:
    """base_link←光學座標的 TF（平移、四元數）套到點上。"""
    r = rotate(rotation, point)
    return (r[0] + translation[0], r[1] + translation[1], r[2] + translation[2])


def assign(points, truths: dict[str, tuple[float, float, float]], gate_m: float = GATE_M):
    """每個偵測點配到平面距離最近、且在 gate 內的真值；回傳 ({名稱: [點]}, 沒配到的點數)。"""
    matched: dict[str, list] = {}
    unmatched = 0
    for p in points:
        best, best_d = None, gate_m
        for name, t in truths.items():
            d = math.hypot(p[0] - t[0], p[1] - t[1])
            if d <= best_d:
                best, best_d = name, d
        if best is None:
            unmatched += 1
        else:
            matched.setdefault(best, []).append(p)
    return matched, unmatched


def median_point(points) -> tuple[float, float, float]:
    return tuple(statistics.median(p[i] for p in points) for i in range(3))


@dataclass
class Row:
    name: str
    range_m: float          # 相機到真值中心
    count: int
    error_m: float | None   # 平面誤差（中心）；偵測不夠時 None
    surface_error_m: float | None  # 診斷：對「中心往相機退一個半徑」的平面誤差
    in_range: bool

    @property
    def passed(self) -> bool:
        return self.error_m is not None and self.error_m <= MAX_ERROR_M + 1e-9


def evaluate(truth: TruthBlock, tf_translation, tf_rotation, points,
             gate_m: float = GATE_M, min_detections: int = MIN_DETECTIONS):
    """一個車位：真值轉 base_link、配對、每隻取中位數比誤差。回傳 (rows, 沒配到的點數)。"""
    centers = {t.name: to_base(tf_translation, tf_rotation, t.optical) for t in truth.targets}
    matched, unmatched = assign(points, centers, gate_m)
    camera = tf_translation
    rows = []
    for t in truth.targets:
        c = centers[t.name]
        pts = matched.get(t.name, [])
        if not pts:
            continue
        rng = math.sqrt(sum(v * v for v in t.optical))
        err = surf = None
        if len(pts) >= min_detections:
            m = median_point(pts)
            err = math.hypot(m[0] - c[0], m[1] - c[1])
            dx, dy = c[0] - camera[0], c[1] - camera[1]
            dist = math.hypot(dx, dy)
            radius = max(t.size[0], t.size[2]) / 2  # Unity 世界的水平尺寸（x、z）
            sx, sy = (c[0] - dx / dist * radius, c[1] - dy / dist * radius) if dist > 0 else (c[0], c[1])
            surf = math.hypot(m[0] - sx, m[1] - sy)
        rows.append(Row(t.name, rng, len(pts), err, surf, MIN_RANGE_M <= rng <= MAX_RANGE_M))
    return rows, unmatched


def is_still(poses: list[tuple[float, float, float]]) -> bool:
    """odom 位姿 (x, y, yaw) 在窗口內幾乎沒變；沒有資料算沒停穩（無法確認）。"""
    if len(poses) < 2:
        return False
    x0, y0, a0 = poses[0]
    for x, y, a in poses[1:]:
        turn = abs(math.atan2(math.sin(a - a0), math.cos(a - a0)))
        if math.hypot(x - x0, y - y0) > MAX_STILL_MOVE_M or turn > MAX_STILL_TURN_RAD:
            return False
    return True


def placement_passes(rows: list[Row]) -> bool:
    usable = [r for r in rows if r.in_range and r.error_m is not None]
    return bool(usable) and all(r.passed for r in usable)


def exit_code(results: list[bool]) -> int:
    return 0 if len(results) >= REQUIRED_PLACEMENTS and all(results) else 1


def newest_after(blocks: list[TruthBlock], after_seq: int, after_unix: int) -> TruthBlock | None:
    """最後一個比 (after_seq, after_unix) 新的 block；Unity 重新 Play 時 seq 從 1 重來，所以也看時間。"""
    if not blocks:
        return None
    b = blocks[-1]
    if b.unix > after_unix or (b.unix == after_unix and b.seq > after_seq):
        return b
    return None


def _new_block(path: Path, after_seq: int, after_unix: int) -> TruthBlock | None:
    if not path.exists():
        return None
    return newest_after(parse_truth(path.read_text(encoding="utf-8")), after_seq, after_unix)


def main() -> int:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener
    from vision_msgs.msg import Detection3DArray

    parser = argparse.ArgumentParser(description="S12 驗收：TLN 位置對 Unity 真值")
    parser.add_argument("--truth-file", default="/mnt/d/PhysicalAI_final_project/Logs/s12_truth.txt")
    parser.add_argument("--placements", type=int, default=REQUIRED_PLACEMENTS)
    parser.add_argument("--window-s", type=float, default=3.0)
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--camera-frame", default="camera_color_optical_frame")
    parser.add_argument("--odom-topic", default="/base_controller/odom")
    parser.add_argument("--out", default="s12_localize_result.json")
    args = parser.parse_args()
    truth_path = Path(args.truth_file)

    rclpy.init()
    node = rclpy.create_node("s12_localize_check")
    buf = Buffer()
    TransformListener(buf, node)
    state = {"points": [], "collect": False, "poses": []}

    def on_det(msg):
        if state["collect"]:
            for d in msg.detections:
                p = d.results[0].pose.pose.position if d.results else d.bbox.center.position
                state["points"].append((p.x, p.y, p.z))

    def on_odom(msg):
        if state["collect"]:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            state["poses"].append((p.x, p.y, yaw))

    node.create_subscription(Detection3DArray, "/team/detections_3d", on_det, 10)
    node.create_subscription(Odometry, args.odom_topic, on_odom, 10)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    spin(1.0)
    last = parse_truth(truth_path.read_text(encoding="utf-8"))[-1] if truth_path.exists() else None
    last_seq, last_unix = (last.seq, last.unix) if last else (0, 0)
    results, report = [], []
    i = 0
    try:
        while i < args.placements:
            print(f"\n[{i + 1}/{args.placements}] 把車開到新位置停好，在 Unity 的 Game 視窗按 F10（不用回終端機）", flush=True)
            block = None
            while block is None:
                spin(0.3)  # 等 F10 時也要處理訊息，TF 才會進來
                block = _new_block(truth_path, last_seq, last_unix)
            last_seq, last_unix = block.seq, block.unix
            print(f"  收到 F10（seq={block.seq}），收 {args.window_s:.0f} 秒偵測，車不要動…", flush=True)
            state.update(points=[], poses=[], collect=True)
            spin(args.window_s)
            state["collect"] = False
            if not is_still(state["poses"]):
                print(f"  車沒停穩或沒收到 odom（{len(state['poses'])} 筆 odom），這個車位重來")
                continue
            try:
                tf = buf.lookup_transform(args.base_frame, args.camera_frame, Time())
            except TransformException as e:
                print(f"  查不到 TF：{e}")
                continue
            tr = tf.transform.translation
            ro = tf.transform.rotation
            rows, unmatched = evaluate(block, (tr.x, tr.y, tr.z), (ro.x, ro.y, ro.z, ro.w), state["points"])
            ok = placement_passes(rows)
            if not any(r.in_range and r.error_m is not None for r in rows):
                print(f"  0.3–1.5 m 內沒有偵測夠的熊貓（偵測點 {len(state['points'])}、沒配到 {unmatched}），換位置重來")
                continue
            for r in rows:
                err = "偵測不夠" if r.error_m is None else f"{r.error_m * 100:.1f} cm"
                surf = "" if r.surface_error_m is None else f"（對表面 {r.surface_error_m * 100:.1f} cm）"
                flag = "" if r.in_range else "，範圍外不計"
                print(f"  {r.name}：距離 {r.range_m:.2f} m、{r.count} 次、誤差 {err}{surf}{flag}")
            print(f"  沒配到的偵測點 {unmatched}；車位{'通過' if ok else '未通過'}")
            results.append(ok)
            report.append({"seq": block.seq, "passed": ok, "unmatched": unmatched,
                           "rows": [r.__dict__ for r in rows]})
            i += 1
    except (KeyboardInterrupt, EOFError):
        print("\n中斷")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    Path(args.out).write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    errors = [r["error_m"] for p in report for r in p["rows"] if r["in_range"] and r["error_m"] is not None]
    print(f"\n車位通過 {sum(results)}/{len(results)}（要 {REQUIRED_PLACEMENTS} 個全過）")
    if errors:
        print(f"範圍內誤差：平均 {statistics.mean(errors) * 100:.1f} cm、最大 {max(errors) * 100:.1f} cm；"
              f"明細寫到 {args.out}")
    return exit_code(results)


if __name__ == "__main__":
    sys.exit(main())
