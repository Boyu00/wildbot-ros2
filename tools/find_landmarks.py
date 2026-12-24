#!/usr/bin/env python3
"""S19：建圖後自動標出起始區、橋兩端、門前點，輸出與人工航點檔同格式的 yaml（決策 D26）。

    python tools/find_landmarks.py --map <名稱>.yaml --nav-map <名稱>_nav.yaml --keyframes <影格資料夾> \\
        --base configs/waypoints_sim_task2_3.yaml --out configs/waypoints_auto_<名稱>.yaml \\
        --overlay <標記圖.png> --handle color|yolo

- 認到的地標覆蓋 --base 的同名項；沒認到的沿用 --base 並在 sources 標 manual，--base 沒有就不寫。
- --base 可省略（實車沒有人工航點檔時用，模擬座標不能套到實車地圖）；--keyframes 也可省略（沒開 record_keyframes）：
  home 用 --home X Y YAW_DEG 指定（slam_toolbox 的 map 原點就是起步位姿，實車通常是 0 0 0），門前點列為缺項。
- 橋面可走、只有兩端坡道在 _nav 是低矮障礙時（實車），也能由兩道護欄加兩端坡道認出（configs/landmarks.yaml 的 deck_free_*）。
- 有任何地標沒認到：yaml 照寫，列出缺項與原因，結束碼 1。地圖檔缺少或讀不出來：不寫任何檔，結束碼 1。
- 數值在 configs/landmarks.yaml。
- --handle 選門把的辨識方式：color＝顏色範圍（模擬，configs 的 handle_color_hsv）；yolo＝course_best.pt 的 red_bar
  （實體門把，權重資料夾用環境變數 WILDBOT_WEIGHTS_DIR；weights/README.md 有 SHA-256）。
"""
from __future__ import annotations

import argparse
import io
import math
import os
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from common.coverage import Grid  # noqa: E402
from common.geometry import PinholeCamera  # noqa: E402
from common.landmarks import (Keyframe, KeyframeStore, LandmarkError, LandmarkFinder,  # noqa: E402
                              LandmarkParams, _centers_xy, _components)
from common.types import Pose2D  # noqa: E402

LABELS = ("home", "bridge_end_a", "bridge_end_b", "door_front")


def load_map(yaml_path: Path) -> Grid:
    """map_saver 存的 pgm＋yaml → Grid（-1 未知、0 空地、100 占據）。"""
    if not yaml_path.is_file():
        raise LandmarkError(f"找不到地圖檔 {yaml_path}")
    meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    image = yaml_path.parent / meta["image"]
    if not image.is_file():
        raise LandmarkError(f"找不到地圖影像 {image}")
    pixels = np.asarray(Image.open(image).convert("L"), dtype=float)[::-1]    # 第一列是 y 最大處
    probability = pixels / 255.0 if meta.get("negate", 0) else (255.0 - pixels) / 255.0
    data = np.full(pixels.shape, -1, np.int16)
    data[probability > meta["occupied_thresh"]] = 100
    data[probability < meta["free_thresh"]] = 0
    return Grid(data, float(meta["resolution"]), float(meta["origin"][0]), float(meta["origin"][1]))


def handle_components_color(rgb: np.ndarray, hsv_range: dict | None) -> list[np.ndarray]:
    """顏色範圍內的連通區塊，每個回傳 (N, 2) 的 (row, col)；小於 min_area_px 的丟掉。"""
    if not hsv_range:
        raise ValueError("handle_color_hsv 是 null：先在 configs/landmarks.yaml 填顏色範圍")
    hsv = np.asarray(Image.fromarray(rgb).convert("HSV")).astype(int)
    mask = np.all((hsv >= np.array(hsv_range["lower"])) & (hsv <= np.array(hsv_range["upper"])), axis=-1)
    return [c for c in _components(mask) if len(c) >= hsv_range["min_area_px"]]


def handle_boxes_color(rgb: np.ndarray, hsv_range: dict | None) -> list[tuple[float, float, float, float]]:
    """(x1, y1, x2, y2)，右下角不含（像素邊界）。"""
    return [(float(c[:, 1].min()), float(c[:, 0].min()), float(c[:, 1].max() + 1), float(c[:, 0].max() + 1))
            for c in handle_components_color(rgb, hsv_range)]


def locate_handles(frames: list[Keyframe], mode: str, config: dict) -> tuple[np.ndarray, np.ndarray, dict]:
    """每張影格裡看到的門把 → map 座標點與當時相機位置。回傳 (points_xy, viewer_xy, 診斷)。"""
    lo, hi = config["handle_min_depth_m"], config["handle_max_depth_m"]
    detector = None
    if mode == "yolo":
        from common.detection import YoloDetector    # 延遲 import：只有實體模式才需要 ultralytics
        weights = os.environ.get("WILDBOT_WEIGHTS_DIR")
        if not weights:
            raise LandmarkError("--handle yolo 需要環境變數 WILDBOT_WEIGHTS_DIR")
        detector = YoloDetector(str(Path(weights) / "course_best.pt"), [config["handle_label"]],
                                config["handle_min_confidence"])
    points, viewers, per_frame = [], [], []
    for frame in frames:
        rgb = np.asarray(Image.open(io.BytesIO(frame.jpeg)).convert("RGB"))
        depth_m = frame.depth_mm.astype(float) * 0.001
        if depth_m.shape != rgb.shape[:2]:
            raise LandmarkError(f"深度 {depth_m.shape} 與彩色 {rgb.shape[:2]} 大小不同：深度要對齊彩色")
        hits = []   # (u, v, depth_m)
        if mode == "color":
            for cells in handle_components_color(rgb, config["handle_color_hsv"]):
                d = depth_m[cells[:, 0], cells[:, 1]]
                d = d[np.isfinite(d) & (d >= lo) & (d <= hi)]
                if len(d):
                    hits.append((float(cells[:, 1].mean()), float(cells[:, 0].mean()), float(np.median(d))))
        else:
            for det in detector.detect(rgb[:, :, ::-1]):
                depth = PinholeCamera.box_depth(depth_m, det.box_xyxy, lo, hi, percentile=20.0)
                if depth is not None:
                    x1, y1, x2, y2 = det.box_xyxy
                    hits.append(((x1 + x2) / 2, (y1 + y2) / 2, depth))
        per_frame.append(len(hits))
        for u, v, d in hits:
            optical = np.array([*frame.camera.deproject(u, v, d), 1.0])
            in_map = frame.map_from_camera @ optical
            if in_map[2] < config["handle_min_height_m"]:
                continue
            points.append(in_map[:2])
            viewers.append(frame.map_from_camera[:2, 3])
    return np.array(points).reshape(-1, 2), np.array(viewers).reshape(-1, 2), {"frames_with_hits": sum(1 for n in per_frame if n)}


def draw_overlay(laser: Grid, found: dict[str, Pose2D | None], path: Path, nav: Grid | None = None,
                 scale: int = 8) -> None:
    """雷射地圖（黑＝牆、灰＝未知）；_nav 多出來的低矮障礙畫橘色；橋兩端連一條線；地標紅圈＋名稱。"""
    h, w = laser.data.shape
    pixels = np.where(laser.data >= 65, 0, np.where(laser.data < 0, 205, 255)).astype(np.uint8)[::-1]
    image = Image.fromarray(pixels).convert("RGB")
    if nav is not None:
        X, Y = _centers_xy(laser.data.shape, laser)
        low = LandmarkFinder._resample(nav, X, Y) & (laser.data < 65)
        rgb = np.asarray(image).copy()
        rgb[low[::-1]] = (255, 150, 40)
        image = Image.fromarray(rgb)
    image = image.resize((w * scale, h * scale), Image.NEAREST)
    draw = ImageDraw.Draw(image)

    def to_px(pose: Pose2D) -> tuple[float, float]:
        return ((pose.x - laser.origin_x_m) / laser.resolution_m * scale,
                (h - (pose.y - laser.origin_y_m) / laser.resolution_m) * scale)

    a, b = found.get("bridge_end_a"), found.get("bridge_end_b")
    if a is not None and b is not None:
        draw.line((*to_px(a), *to_px(b)), fill=(0, 120, 220), width=3)
    for label, pose in found.items():
        if pose is None:
            continue
        px, py = to_px(pose)
        draw.ellipse((px - 7, py - 7, px + 7, py + 7), outline=(220, 0, 0), width=3)
        if not label.startswith("bridge_end_"):        # 橋兩端不分入口出口，不畫朝向
            draw.line((px, py, px + 26 * math.cos(pose.yaw), py - 26 * math.sin(pose.yaw)), fill=(220, 0, 0), width=3)
        draw.text((px + 10, py + 8), f"{label} ({pose.x:.2f}, {pose.y:.2f})", fill=(0, 0, 220))
    image.save(path)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", type=Path, required=True)
    ap.add_argument("--nav-map", type=Path, required=True)
    ap.add_argument("--keyframes", type=Path, default=None)
    ap.add_argument("--base", type=Path, default=None)
    ap.add_argument("--home", type=float, nargs=3, metavar=("X", "Y", "YAW_DEG"), default=None,
                    help="沒有 home.json 時的起點（map 座標）")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--overlay", type=Path, required=True)
    ap.add_argument("--handle", choices=("color", "yolo"), default="yolo")
    ap.add_argument("--config", type=Path, default=REPO / "configs" / "landmarks.yaml")
    args = ap.parse_args(argv)

    try:
        laser, nav = load_map(args.map), load_map(args.nav_map)
        base = (yaml.safe_load(args.base.read_text(encoding="utf-8")) or {}) if args.base else {}
        finder = LandmarkFinder(LandmarkParams.from_dict(yaml.safe_load(args.config.read_text(encoding="utf-8"))))
    except (LandmarkError, OSError, KeyError) as error:
        print(f"錯誤：{error}", file=sys.stderr)
        return 1

    found: dict[str, Pose2D | None] = {label: None for label in LABELS}
    reasons: dict[str, str] = {}
    try:
        if args.keyframes is None:
            raise LandmarkError("沒有給 --keyframes（建圖時沒開 record_keyframes）")
        found["home"] = KeyframeStore(args.keyframes).load_home()
    except LandmarkError as error:
        reasons["home"] = str(error)
        if args.home is not None:
            found["home"] = Pose2D(args.home[0], args.home[1], math.radians(args.home[2]))
            print(f"home：用 --home 指定的 {args.home}（{error}）")
    try:
        bridge = finder.find_bridge(laser, nav)
        found["bridge_end_a"], found["bridge_end_b"] = bridge.end_a, bridge.end_b
    except LandmarkError as error:
        reasons["bridge_end_a"] = reasons["bridge_end_b"] = str(error)
    try:
        if args.keyframes is None:
            raise LandmarkError("沒有影格：建圖時要開 record_keyframes:=true 才能辨識門把")
        frames = KeyframeStore(args.keyframes).load()
        if not frames:
            raise LandmarkError(f"{args.keyframes} 沒有影格")
        config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
        points, viewers, info = locate_handles(frames, args.handle, config)
        print(f"門把：{len(frames)} 張影格中 {info['frames_with_hits']} 張看到，共 {len(points)} 個點")
        found["door_front"] = finder.find_door_front(laser, points, viewers)
    except (LandmarkError, ValueError) as error:
        reasons["door_front"] = str(error)

    doc, missing = LandmarkFinder.compose_waypoints(base, found)
    args.out.write_text("# 由 tools/find_landmarks.py 產生（S19）；sources 標明每個地標是 auto 或 manual\n"
                        + yaml.safe_dump(doc, allow_unicode=True, sort_keys=False), encoding="utf-8")
    draw_overlay(laser, found, args.overlay, nav)
    for label in LABELS:
        if label in missing:
            print(f"缺項 {label}：{reasons[label]}", file=sys.stderr)
        else:
            print(f"{label}：auto {doc[label]}")
    print(f"已寫入 {args.out}、{args.overlay}")
    return 1 if missing else 0


if __name__ == "__main__":
    raise SystemExit(main())
