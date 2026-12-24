#!/usr/bin/env python3
"""N01：建圖最後存出的規劃用地圖（<名稱>_nav）去掉孤立的深度障礙。

_nav ＝ 雷射地圖＋深度記憶記住的低矮障礙（D17）。深度記憶只增不減，偶爾會把一兩格雜訊記成永久障礙
（teleop1 的 (1.61, 0.25) 近看只有平地，組員 A 手動清掉）。這支只動「深度獨有」的格子（_nav 是占據、雷射地圖不是）：
8 連通成群後，群的格數 ≤ --max-cells、而且離雷射障礙超過 --wall-gap-m，就改回雷射地圖在那格的值。

注意：真的低矮障礙也可能很小。第八趟的 2×2（4 格）孤立塊近看是橋的階梯底部，所以預設只濾單格（--max-cells 1）。
雷射地圖（定位用）不動；原本的 _nav 另存成 <名稱>_nav_raw.pgm／.yaml 備查。

用法（save_map.sh 存完 _nav 後自動呼叫；也可以單獨跑）：
  python3 tools/filter_isolated_obstacles.py --map maps/x.yaml --nav-map maps/x_nav.yaml
  python3 tools/filter_isolated_obstacles.py --map maps/x.yaml --nav-map maps/x_nav.yaml --dry-run   # 只列出，不改檔
"""
from __future__ import annotations

import argparse
import shutil
import sys
from collections import deque
from pathlib import Path

import numpy as np
import yaml
from PIL import Image


def read_map(yaml_path: Path) -> tuple[dict, np.ndarray, Path]:
    meta = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    image = Path(meta["image"])
    image = image if image.is_absolute() else yaml_path.parent / image
    return meta, np.array(Image.open(image)), image


def occupied(meta: dict, img: np.ndarray) -> np.ndarray:
    """map_server 的 trinary 判斷：(255 − 像素)／255 > occupied_thresh 算占據（negate 0）。"""
    if meta.get("negate", 0):
        raise ValueError("不支援 negate: 1 的地圖")
    return (255 - img.astype(float)) / 255.0 > meta["occupied_thresh"]


def components(mask: np.ndarray) -> list[np.ndarray]:
    """8 連通成群；每群回傳 (N, 2) 的 (row, col)。"""
    seen = np.zeros_like(mask, dtype=bool)
    groups = []
    h, w = mask.shape
    for r0, c0 in zip(*np.nonzero(mask)):
        if seen[r0, c0]:
            continue
        seen[r0, c0] = True
        queue, cells = deque([(r0, c0)]), []
        while queue:
            r, c = queue.popleft()
            cells.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < h and 0 <= cc < w and mask[rr, cc] and not seen[rr, cc]:
                        seen[rr, cc] = True
                        queue.append((rr, cc))
        groups.append(np.array(cells))
    return groups


def isolated_groups(laser_occ: np.ndarray, nav_occ: np.ndarray, max_cells: int, wall_gap_cells: int) -> list[np.ndarray]:
    """深度獨有、格數 ≤ max_cells、而且 wall_gap_cells 格內沒有雷射障礙的群。"""
    if laser_occ.shape != nav_occ.shape:
        raise ValueError(f"兩張圖大小不同：雷射 {laser_occ.shape}、_nav {nav_occ.shape}")
    out = []
    for cells in components(nav_occ & ~laser_occ):
        if len(cells) > max_cells:
            continue
        r0, c0 = np.maximum(cells.min(axis=0) - wall_gap_cells, 0)
        r1, c1 = cells.max(axis=0) + wall_gap_cells + 1
        if not laser_occ[r0:r1, c0:c1].any():
            out.append(cells)
    return out


def cell_xy(meta: dict, shape: tuple[int, int], r: int, c: int) -> tuple[float, float]:
    res, (ox, oy) = meta["resolution"], meta["origin"][:2]
    return ox + (c + 0.5) * res, oy + (shape[0] - r - 0.5) * res


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", required=True, type=Path, help="雷射地圖 yaml（<名稱>.yaml）")
    ap.add_argument("--nav-map", required=True, type=Path, help="規劃用地圖 yaml（<名稱>_nav.yaml），會被改寫")
    ap.add_argument("--max-cells", type=int, default=1, help="群的格數不超過這個才算孤立（預設 1）")
    ap.add_argument("--wall-gap-m", type=float, default=0.10, help="離雷射障礙超過這個距離才算孤立（預設 0.10 m）")
    ap.add_argument("--dry-run", action="store_true", help="只列出，不改檔")
    a = ap.parse_args()

    lmeta, limg, _ = read_map(a.map)
    nmeta, nimg, nimage = read_map(a.nav_map)
    if (lmeta["resolution"], lmeta["origin"][:2]) != (nmeta["resolution"], nmeta["origin"][:2]):
        print("錯誤：雷射地圖與 _nav 的解析度或原點不同", file=sys.stderr)
        return 1
    laser_occ = occupied(lmeta, limg)
    nav_occ = occupied(nmeta, nimg)
    gap = int(np.ceil(a.wall_gap_m / nmeta["resolution"]))
    groups = isolated_groups(laser_occ, nav_occ, a.max_cells, gap)
    depth_only = int((nav_occ & ~laser_occ).sum())
    print(f"{a.nav_map.name}：深度獨有 {depth_only} 格；孤立（≤ {a.max_cells} 格、{a.wall_gap_m} m 內沒有雷射障礙）{len(groups)} 群、"
          f"{sum(len(g) for g in groups)} 格")
    for g in groups:
        xs = [cell_xy(nmeta, nimg.shape, r, c) for r, c in g]
        print("  去掉：" + "、".join(f"({x:.2f}, {y:.2f})" for x, y in xs))
    if a.dry_run or not groups:
        return 0

    raw_yaml = a.nav_map.with_name(a.nav_map.stem + "_raw.yaml")
    raw_image = nimage.with_name(nimage.stem + "_raw" + nimage.suffix)
    if raw_yaml.exists() or raw_image.exists():
        print(f"錯誤：{raw_yaml.name} 或 {raw_image.name} 已存在（已濾過？）；要重濾先把 _raw 改回 _nav", file=sys.stderr)
        return 1
    shutil.copyfile(nimage, raw_image)
    raw_meta = dict(nmeta, image=raw_image.name)
    raw_yaml.write_text(yaml.safe_dump(raw_meta, sort_keys=False, allow_unicode=True), encoding="utf-8")

    out = nimg.copy()
    for g in groups:
        out[g[:, 0], g[:, 1]] = limg[g[:, 0], g[:, 1]]
    Image.fromarray(out).save(nimage)
    print(f"已改寫 {nimage.name}；原圖存成 {raw_image.name}、{raw_yaml.name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
