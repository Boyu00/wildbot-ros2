"""磚塊（約 1.7 cm 高）能不能從深度圖和地板分出來：只訂閱深度圖，不發布、不動車。

做法：每一幀把深度反投影到 base_link（用 camera_tf.yaml 的安裝位姿，地板在 z＝0 的慣例），
在磚塊視窗外的地板點擬合平面，再看視窗內的點離平面多高。系統性偏移（地板高度、俯角誤差）被平面吃掉，
剩下的才是這一幀的階差與雜訊；跨幀的階差標準差是「重複性」。

距離基準是**車體前緣＝不含手臂的車體外殼前緣**（車體長 40.5 cm 的一半，base_link 前方 0.2025 m；組員 2026-12-20 確認）。
注意 robot_geometry.yaml 的 body_front_m（0.373）含伸出的手臂，不是這個基準。磚塊中心 x = 0.2025 + f，y = l。f、l 單位 m，l 向左為正。
磚塊大小用 --size-x、--size-y 指定（預設 0.10 m 見方；實際尺寸待量，預設只是假設）。

在車上容器內（深度圖 topic 預設 /camera/depth/image_raw，camera_info 預設 /camera/depth/camera_info）：
    python3 tools/brick_step_check.py --point 1 --f 0.20 --l 0.0 [--seconds 5]
車靜止、磚塊放好，每個點執行一次。輸出最後一行 CSV：
    CSV,point,f,l,frames,step_cm,frame_std_cm,floor_sigma_cm,ratio_repeat,ratio_point,n_window,n_floor,備註
ratio_repeat＝平均階差 ÷ 跨幀階差標準差；ratio_point＝平均階差 ÷ 單點地板殘差標準差（逐像素判斷用，通常小得多）。
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
CONFIG = REPO / "ros2" / "wildbot_team_ros" / "config"
CHASSIS_FRONT_M = 0.2025    # 車體外殼前緣（不含手臂）：40.5 cm 車長的一半，E01 尺量
MIN_FRAMES = 5
MIN_WINDOW_POINTS = 20
MIN_FLOOR_POINTS = 200
MAX_FLOOR_ABS_M = 0.06      # 地板點離平面超過這個就不算地板（含磚塊以外的雜物、飛點）


def depth_to_base(depth_m: np.ndarray, fx: float, fy: float, cx: float, cy: float, mount: dict,
                  stride: int = 4) -> np.ndarray:
    """H×W 深度（m；0、NaN 無效）→ N×3 的 base_link 點（x 前、y 左、z 離地；地板在 z＝0 的慣例）。

    相機光學座標（x 右、y 下、z 前）先換成「機身朝向」座標（前、左、上），再繞 y 軸俯 pitch_deg，最後加安裝位置。
    滾轉視為 0（camera_tf.yaml：−0.2°）。
    """
    depth = np.asarray(depth_m, dtype=np.float64)[::stride, ::stride]
    v, u = np.mgrid[0:depth.shape[0] * stride:stride, 0:depth.shape[1] * stride:stride]
    ok = np.isfinite(depth) & (depth > 0)
    z_opt = depth[ok]
    x_opt = (u[ok] - cx) / fx * z_opt
    y_opt = (v[ok] - cy) / fy * z_opt
    fwd, left, up = z_opt, -x_opt, -y_opt
    p = math.radians(mount["pitch_deg"])
    x = fwd * math.cos(p) + up * math.sin(p)
    z = -fwd * math.sin(p) + up * math.cos(p)
    return np.column_stack([x + mount["x"], left + mount["y"], z + mount["z"]])


def _fit_plane(points: np.ndarray, iterations: int = 4) -> np.ndarray:
    """z = a·x + b·y + c 的穩健最小平方（反覆剔除 3 倍 MAD 以外的點）。回傳 (a, b, c)。"""
    keep = np.ones(len(points), dtype=bool)
    coef = np.zeros(3)
    for _ in range(iterations):
        design = np.column_stack([points[keep, 0], points[keep, 1], np.ones(keep.sum())])
        coef, *_ = np.linalg.lstsq(design, points[keep, 2], rcond=None)
        res = points[:, 2] - (coef[0] * points[:, 0] + coef[1] * points[:, 1] + coef[2])
        mad = np.median(np.abs(res[keep] - np.median(res[keep]))) * 1.4826
        keep = np.abs(res) < max(3.0 * mad, 0.003)
        if keep.sum() < 3:
            break
    return coef


def step_stats(points: np.ndarray, brick_x: float, brick_y: float, size_x: float, size_y: float,
               margin: float = 0.05, floor_depth_m: float = 1.0, others: tuple = ()) -> dict | None:
    """一幀的磚塊階差。回傳 None＝點數不足（視窗內或地板點太少）。

    視窗＝磚塊外框內縮 1 cm（避開邊緣的飛點與混合像素）；地板＝視窗外擴 margin 以外、
    磚塊中心前後 floor_depth_m 內、左右 ±0.35 m 的點。
    """
    dx, dy = points[:, 0] - brick_x, points[:, 1] - brick_y
    inner = (np.abs(dx) < size_x / 2 - 0.01) & (np.abs(dy) < size_y / 2 - 0.01)
    outer = (np.abs(dx) < size_x / 2 + margin) & (np.abs(dy) < size_y / 2 + margin)
    zone = (np.abs(dx) < floor_depth_m) & (np.abs(dy) < 0.35)
    keep_floor = zone & ~outer
    for ox, oy in others:       # 同一排的其他磚塊（同大小）不算地板
        keep_floor &= ~((np.abs(points[:, 0] - ox) < size_x / 2 + margin) & (np.abs(points[:, 1] - oy) < size_y / 2 + margin))
    floor = points[keep_floor]
    floor = floor[np.abs(floor[:, 2]) < MAX_FLOOR_ABS_M + 0.03]
    window = points[inner]
    if len(window) < MIN_WINDOW_POINTS or len(floor) < MIN_FLOOR_POINTS:
        return None
    a, b, c = _fit_plane(floor)
    plane = lambda p: a * p[:, 0] + b * p[:, 1] + c   # noqa: E731
    floor_res = floor[:, 2] - plane(floor)
    floor_res = floor_res[np.abs(floor_res) < MAX_FLOOR_ABS_M]
    sigma = float(np.median(np.abs(floor_res - np.median(floor_res))) * 1.4826)
    step = float(np.median(window[:, 2] - plane(window)))
    return {"step_m": step, "floor_sigma_m": sigma, "n_window": int(len(window)), "n_floor": int(len(floor_res))}


def summarize(frames: list[dict]) -> dict:
    steps = np.array([f["step_m"] for f in frames])
    sigmas = np.array([f["floor_sigma_m"] for f in frames])
    mean_step = float(np.mean(steps))
    frame_std = float(np.std(steps, ddof=1)) if len(steps) > 1 else float("nan")
    sigma = float(np.median(sigmas))
    return {"frames": len(frames), "step_m": mean_step, "frame_std_m": frame_std, "floor_sigma_m": sigma,
            "ratio_repeat": mean_step / frame_std if frame_std > 0 else float("inf"),
            "ratio_point": mean_step / sigma if sigma > 0 else float("inf"),
            "n_window": int(np.median([f["n_window"] for f in frames])),
            "n_floor": int(np.median([f["n_floor"] for f in frames]))}


def decode_depth(msg) -> np.ndarray:
    """sensor_msgs/Image → H×W 的 m。16UC1＝mm（0 無效）；32FC1＝m。"""
    if msg.encoding in ("16UC1", "mono16"):
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint16).reshape(msg.height, msg.width)
        return raw.astype(np.float64) / 1000.0
    if msg.encoding == "32FC1":
        return np.frombuffer(bytes(msg.data), dtype=np.float32).reshape(msg.height, msg.width).astype(np.float64)
    raise ValueError(f"不支援的深度編碼 {msg.encoding!r}（要 16UC1 或 32FC1）")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--point", type=int, required=True)
    ap.add_argument("--f", type=float, required=True, help="磚塊中心離車體前緣的前方距離 m")
    ap.add_argument("--l", type=float, default=0.0, help="磚塊中心的左方偏移 m（右邊為負）")
    ap.add_argument("--size-x", type=float, default=0.10, help="磚塊前後長 m（預設假設值，待量）")
    ap.add_argument("--size-y", type=float, default=0.10, help="磚塊左右寬 m（預設假設值，待量）")
    ap.add_argument("--front-m", type=float, default=None,
                    help="「車體前緣」在 base_link 前方多少 m；預設 0.2025（不含手臂的外殼前緣）。含手臂的前緣是 0.373")
    ap.add_argument("--others", default="", help="同一場地其他磚塊的 f:l（逗號分隔，例如 0.675:0,0.875:0），從地板擬合排除")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--depth-topic", default="/camera/depth/image_raw")
    ap.add_argument("--info-topic", default="/camera/depth/camera_info")
    args = ap.parse_args()

    import yaml
    import rclpy
    from rclpy.qos import QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    mount = yaml.safe_load((CONFIG / "camera_tf.yaml").read_text(encoding="utf-8"))["mount"]
    front = CHASSIS_FRONT_M if args.front_m is None else args.front_m
    bx, by = front + args.f, args.l
    others = tuple((front + float(a), float(b)) for a, b in (t.split(":") for t in args.others.split(",") if t))

    info = {}
    frames: list[dict] = []
    skipped = [0]

    rclpy.init()
    node = rclpy.create_node("brick_step_check")

    def on_info(msg):
        info["k"] = tuple(msg.k)
        info["size"] = (msg.width, msg.height)

    def on_depth(msg):
        if "k" not in info:
            return
        k = info["k"]
        pts = depth_to_base(decode_depth(msg), k[0], k[4], k[2], k[5], mount)
        stats = step_stats(pts, bx, by, args.size_x, args.size_y, others=others)
        if stats is None:
            skipped[0] += 1
        else:
            frames.append(stats)

    node.create_subscription(CameraInfo, args.info_topic, on_info, QoSProfile(depth=1))
    node.create_subscription(Image, args.depth_topic, on_depth, qos_profile_sensor_data)
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.try_shutdown()

    print(f"[點 {args.point}] 車體前緣 {front:.3f} m＋f {args.f} → 磚塊中心 x={bx:.3f} y={by:.3f}；"
          f"磚塊 {args.size_x}×{args.size_y} m；{args.seconds:.0f} s 有效 {len(frames)} 幀、點數不足 {skipped[0]} 幀")
    if "k" not in info:
        print(f"沒收到 {args.info_topic}，無法反投影", file=sys.stderr)
    if len(frames) < MIN_FRAMES:
        print(f"[點 {args.point}] 有效幀不足（{len(frames)} < {MIN_FRAMES}），不計算；磚塊可能不在視野或太近", file=sys.stderr)
        print(f"CSV,{args.point},{args.f},{args.l},{len(frames)},,,,,,,,幀數不足")
        return 1
    s = summarize(frames)
    print(f"  階差 {s['step_m']*100:+.2f} cm（跨幀標準差 {s['frame_std_m']*100:.2f} cm）；"
          f"地板單點殘差 σ {s['floor_sigma_m']*100:.2f} cm；視窗 {s['n_window']} 點、地板 {s['n_floor']} 點")
    print(f"  可分辨度：重複性 {s['ratio_repeat']:.1f}、逐點 {s['ratio_point']:.2f}（磚塊真值 1.7 cm）")
    print(f"CSV,{args.point},{args.f},{args.l},{s['frames']},{s['step_m']*100:.3f},{s['frame_std_m']*100:.3f},"
          f"{s['floor_sigma_m']*100:.3f},{s['ratio_repeat']:.2f},{s['ratio_point']:.3f},{s['n_window']},{s['n_floor']},")
    return 0


if __name__ == "__main__":
    sys.exit(main())
