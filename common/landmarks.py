"""地標自動標定（S19；負責人：B）：對應 diagrams/class_perception.puml 的 common.landmarks（決策 D26）。

建圖時 KeyframeRecorderNode 用 KeyframeStore 存影格；建完圖後 tools/find_landmarks.py 用 LandmarkFinder 辨識。
"""
from __future__ import annotations

import json
import math
from dataclasses import MISSING, dataclass, fields
from pathlib import Path

import numpy as np

from common.coverage import Grid
from common.geometry import PinholeCamera
from common.types import Pose2D


class LandmarkError(ValueError):
    """地標認不到或不唯一，或缺少辨識需要的資料。訊息要能讓人知道缺什麼。"""


@dataclass
class LandmarkParams:
    bridge_min_length_m: float
    bridge_max_length_m: float
    bridge_min_width_m: float
    bridge_max_width_m: float
    rail_min_length_m: float
    rail_max_thickness_m: float
    rail_max_angle_rad: float
    wall_dilate_m: float
    min_fill_ratio: float
    clearance_m: float
    door_standoff_m: float
    door_cluster_radius_m: float
    wall_search_m: float
    wall_min_length_m: float
    door_min_hits: int
    keyframe_step_m: float
    keyframe_step_rad: float
    # 橋面本身可走（實車 2026-12-17 run2：兩護欄之間深度沒標障礙，只有兩端坡道是低矮障礙）時的備援
    deck_free_ramp_max_m: float = 0.8     # 坡道低矮障礙離護欄端點最遠算到這裡
    deck_free_min_cells: int = 3          # 每一端至少要有這麼多低矮障礙格

    @staticmethod
    def from_dict(doc: dict) -> "LandmarkParams":
        """configs/landmarks.yaml 的內容；角度鍵名是 *_deg。多出來的鍵（工具專用）忽略。"""
        values = {}
        for field in fields(LandmarkParams):
            if field.default is not MISSING and field.name not in doc:
                continue            # 有預設值的鍵可以不寫
            degrees = field.name.endswith("_rad")
            key = field.name[:-4] + "_deg" if degrees else field.name
            if key not in doc:
                raise LandmarkError(f"設定缺少 {key}")
            value = doc[key]
            values[field.name] = math.radians(value) if degrees else value
        return LandmarkParams(**values)


@dataclass
class Keyframe:
    stamp_s: float
    jpeg: bytes                  # 彩色影像原始壓縮資料
    depth_mm: np.ndarray         # 對齊彩色的深度，uint16，0＝無效
    map_from_camera: np.ndarray  # 4×4：相機光學座標 → map
    camera: PinholeCamera


class KeyframeStore:
    """資料夾內容：home.json（x、y、yaw，rad）與 frame_0000.npz…"""

    def __init__(self, root: str | Path) -> None:
        self.root = Path(root)

    @staticmethod
    def should_record(last: Pose2D | None, now: Pose2D, step_m: float, step_rad: float) -> bool:
        if last is None:
            return True
        return (math.hypot(now.x - last.x, now.y - last.y) >= step_m
                or abs(math.remainder(now.yaw - last.yaw, math.tau)) >= step_rad)

    def save_home(self, pose: Pose2D) -> None:
        self.root.mkdir(parents=True, exist_ok=True)
        (self.root / "home.json").write_text(json.dumps({"x": pose.x, "y": pose.y, "yaw": pose.yaw}),
                                             encoding="utf-8")

    def load_home(self) -> Pose2D:
        path = self.root / "home.json"
        if not path.is_file():
            raise LandmarkError(f"找不到 {path}：建圖時要開 record_keyframes")
        doc = json.loads(path.read_text(encoding="utf-8"))
        return Pose2D(doc["x"], doc["y"], doc["yaw"])

    def save(self, frame: Keyframe) -> None:
        self.root.mkdir(parents=True, exist_ok=True)
        number = 0
        while (path := self.root / f"frame_{number:04d}.npz").exists():
            number += 1
        c = frame.camera
        np.savez_compressed(path, stamp_s=frame.stamp_s, jpeg=np.frombuffer(frame.jpeg, np.uint8),
                            depth_mm=frame.depth_mm, map_from_camera=frame.map_from_camera,
                            camera=np.array([c.fx, c.fy, c.cx, c.cy]))

    def load(self) -> list[Keyframe]:
        frames = []
        for path in sorted(self.root.glob("frame_*.npz")):
            with np.load(path) as data:
                frames.append(Keyframe(
                    stamp_s=float(data["stamp_s"]), jpeg=data["jpeg"].tobytes(), depth_mm=data["depth_mm"],
                    map_from_camera=data["map_from_camera"],
                    camera=PinholeCamera(*(float(v) for v in data["camera"]))))
        return frames


@dataclass
class BridgeLandmark:
    end_a: Pose2D       # 橋兩端外側的點（已含 clearance_m）；yaw 都是 end_a 指向 end_b
    end_b: Pose2D
    length_m: float     # 低矮障礙沿橋軸的長度（含坡道）
    width_m: float      # 兩側護欄的中心距


_OCCUPIED = 65          # map_saver trinary 的 occupied_thresh 0.65


def _occupied(grid: Grid) -> np.ndarray:
    return grid.data >= _OCCUPIED


def _centers_xy(shape: tuple[int, int], grid: Grid) -> tuple[np.ndarray, np.ndarray]:
    xs = grid.origin_x_m + (np.arange(shape[1]) + 0.5) * grid.resolution_m
    ys = grid.origin_y_m + (np.arange(shape[0]) + 0.5) * grid.resolution_m
    return np.meshgrid(xs, ys)


def _components(mask: np.ndarray) -> list[np.ndarray]:
    """8 連通元件，每個回傳 (N, 2) 的 (row, col)。"""
    seen = np.zeros_like(mask, dtype=bool)
    out = []
    for r0, c0 in zip(*np.nonzero(mask)):
        if seen[r0, c0]:
            continue
        seen[r0, c0] = True
        stack, cells = [(r0, c0)], []
        while stack:
            r, c = stack.pop()
            cells.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < mask.shape[0] and 0 <= cc < mask.shape[1] and mask[rr, cc] and not seen[rr, cc]:
                        seen[rr, cc] = True
                        stack.append((rr, cc))
        out.append(np.array(cells))
    return out


def _dilate(mask: np.ndarray, cells: int) -> np.ndarray:
    out = mask.copy()
    for dr in range(-cells, cells + 1):
        for dc in range(-cells, cells + 1):
            shifted = np.zeros_like(mask)
            src = mask[max(0, -dr): mask.shape[0] - max(0, dr), max(0, -dc): mask.shape[1] - max(0, dc)]
            shifted[max(0, dr): max(0, dr) + src.shape[0], max(0, dc): max(0, dc) + src.shape[1]] = src
            out |= shifted
    return out


@dataclass
class _Rail:
    center: np.ndarray    # (x, y)
    axis: np.ndarray      # 單位向量，+y 半平面（y 接近 0 時 +x）
    length_m: float


class LandmarkFinder:
    def __init__(self, params: LandmarkParams) -> None:
        self.params = params

    # ------------------------------------------------------------ 橋
    def find_bridge(self, laser: Grid, nav: Grid) -> BridgeLandmark:
        p = self.params
        res = laser.resolution_m
        X, Y = _centers_xy(laser.data.shape, laser)
        occ_laser = _occupied(laser)
        occ_nav = self._resample(nav, X, Y)
        low = occ_nav & ~_dilate(occ_laser, math.ceil(p.wall_dilate_m / res))

        rails = self._rails(laser, occ_laser)
        if len(rails) < 2:
            raise LandmarkError(f"雷射地圖上找不到兩道平行護欄（只有 {len(rails)} 條夠長的線段）")
        accepted, reasons = [], []
        for i in range(len(rails)):
            for j in range(i + 1, len(rails)):
                result = self._try_pair(rails[i], rails[j], low, X, Y, res)
                (accepted if isinstance(result, tuple) else reasons).append(result)
        if not accepted:
            raise LandmarkError("找不到橋：" + "；".join(sorted(set(reasons))[:4]))
        if len(accepted) > 1:
            centres = "、".join(f"({(a.end_a.x + a.end_b.x) / 2:.2f}, {(a.end_a.y + a.end_b.y) / 2:.2f})"
                               for a, *_ in accepted)
            raise LandmarkError(f"有 {len(accepted)} 組像橋的結構，中心在 {centres}；請人工指定")
        return accepted[0][0]

    @staticmethod
    def _resample(nav: Grid, X: np.ndarray, Y: np.ndarray) -> np.ndarray:
        cols = np.floor((X - nav.origin_x_m) / nav.resolution_m).astype(int)
        rows = np.floor((Y - nav.origin_y_m) / nav.resolution_m).astype(int)
        inside = (rows >= 0) & (rows < nav.data.shape[0]) & (cols >= 0) & (cols < nav.data.shape[1])
        out = np.zeros(X.shape, dtype=bool)
        out[inside] = _occupied(nav)[rows[inside], cols[inside]]
        return out

    def _rails(self, laser: Grid, occ_laser: np.ndarray) -> list[_Rail]:
        p = self.params
        res = laser.resolution_m
        X, Y = _centers_xy(laser.data.shape, laser)
        rails = []
        for cells in _components(occ_laser):
            if len(cells) < 3:
                continue
            xy = np.column_stack([X[cells[:, 0], cells[:, 1]], Y[cells[:, 0], cells[:, 1]]])
            centre = xy.mean(axis=0)
            values, vectors = np.linalg.eigh(np.cov((xy - centre).T))
            axis, normal = vectors[:, 1], vectors[:, 0]
            along, across = (xy - centre) @ axis, (xy - centre) @ normal
            length, thickness = np.ptp(along) + res, np.ptp(across) + res
            if length < p.rail_min_length_m or thickness > p.rail_max_thickness_m:
                continue
            if axis[1] < -1e-9 or (abs(axis[1]) <= 1e-9 and axis[0] < 0):
                axis = -axis
            rails.append(_Rail(centre, axis, float(length)))
        return rails

    def _try_pair(self, a: _Rail, b: _Rail, low: np.ndarray, X: np.ndarray, Y: np.ndarray, res: float):
        """通過回傳 (BridgeLandmark,)；沒通過回傳原因字串。"""
        p = self.params
        angle = math.acos(min(1.0, abs(float(a.axis @ b.axis))))
        if angle > p.rail_max_angle_rad:
            return "護欄夾角過大"
        axis = a.axis + b.axis
        axis = axis / np.linalg.norm(axis)
        normal = np.array([-axis[1], axis[0]])
        offset = b.center - a.center
        width = abs(float(offset @ normal))
        if not p.bridge_min_width_m <= width <= p.bridge_max_width_m:
            return f"護欄間距 {width:.2f} m 不在 {p.bridge_min_width_m}–{p.bridge_max_width_m} m"
        mid = (a.center + b.center) / 2
        spans = [(float((r.center - mid) @ axis) - r.length_m / 2, float((r.center - mid) @ axis) + r.length_m / 2)
                 for r in (a, b)]
        lo, hi = max(s[0] for s in spans), min(s[1] for s in spans)
        if hi - lo < p.rail_min_length_m:
            return "兩道護欄在橋軸方向沒有重疊"
        rel = np.stack([X - mid[0], Y - mid[1]], axis=-1)
        along, lateral = rel @ axis, rel @ normal
        strip = low & (np.abs(lateral) <= width / 2 + p.wall_dilate_m)
        between = (np.abs(lateral) <= width / 2) & (along >= lo) & (along <= hi)
        none_low = "兩道護欄之間沒有低矮障礙（_nav 與雷射地圖沒有差異）"
        if between.sum() == 0:
            return none_low
        if (low & between).sum() / between.sum() >= p.min_fill_ratio:
            best = max(_components(strip), key=len, default=None)
            if best is None:
                return none_low
            extent = along[best[:, 0], best[:, 1]]
            start, stop = float(extent.min()) - res / 2, float(extent.max()) + res / 2
        else:
            # 橋面可走：兩護欄之間沒有障礙，改看護欄兩端外側的坡道，兩端都要有低矮障礙才算橋
            ramp = p.deck_free_ramp_max_m
            on_axis = low & (np.abs(lateral) <= width / 2)        # 護欄外側旁邊的低矮物不是坡道
            before = along[on_axis & (along < lo) & (along >= lo - ramp)]
            after = along[on_axis & (along > hi) & (along <= hi + ramp)]
            if len(before) < p.deck_free_min_cells or len(after) < p.deck_free_min_cells:
                return none_low + f"；護欄兩端 {ramp} m 內的低矮障礙也不足（{len(before)}／{len(after)} 格）"
            start, stop = float(before.min()) - res / 2, float(after.max()) + res / 2
        length = stop - start
        if not p.bridge_min_length_m <= length <= p.bridge_max_length_m:
            return f"橋長度 {length:.2f} m 不在 {p.bridge_min_length_m}–{p.bridge_max_length_m} m"
        centre_lateral = float((a.center - mid) @ normal + (b.center - mid) @ normal) / 2
        yaw = math.atan2(axis[1], axis[0])
        points = [mid + normal * centre_lateral + axis * s for s in (start - p.clearance_m, stop + p.clearance_m)]
        return (BridgeLandmark(Pose2D(float(points[0][0]), float(points[0][1]), yaw),
                               Pose2D(float(points[1][0]), float(points[1][1]), yaw), float(length), width),)

    # ------------------------------------------------------------ 門（任務 4）
    def find_door_front(self, laser: Grid, handle_points_xy: np.ndarray, viewer_xy: np.ndarray) -> Pose2D:
        """handle_points_xy：每次看到門把換算到 map 的點；viewer_xy：看到時相機的位置（同樣 N 個，決定門面朝哪側）。

        點先依 door_cluster_radius_m 分群；恰好一群有 door_min_hits 個點以上才算認到，取中位數。
        門前點＝門把投影到附近雷射牆線上，再往相機那一側退 door_standoff_m，yaw 面向牆。
        """
        p = self.params
        points = np.asarray(handle_points_xy, dtype=float).reshape(-1, 2)
        viewers = np.asarray(viewer_xy, dtype=float).reshape(-1, 2)
        if len(points) != len(viewers):
            raise LandmarkError("handle_points_xy 與 viewer_xy 的數量不同")
        # 只認貼在長牆邊的點：門在外牆上；橋護欄、角錐旁的金色物體不是門把
        X, Y = _centers_xy(laser.data.shape, laser)
        occupied = _occupied(laser)
        wall = np.zeros_like(occupied)
        for cells in _components(occupied):
            if math.hypot(np.ptp(cells[:, 0]) + 1, np.ptp(cells[:, 1]) + 1) * laser.resolution_m >= p.wall_min_length_m:
                wall[cells[:, 0], cells[:, 1]] = True
        wall_xy = np.column_stack([X[wall], Y[wall]])
        if len(points) and len(wall_xy):
            near_wall = np.array([np.min(np.hypot(*(wall_xy - pt).T)) <= p.wall_search_m for pt in points])
        else:
            near_wall = np.zeros(len(points), dtype=bool)
        if len(points) and not near_wall.any():
            raise LandmarkError(f"{len(points)} 個門把點都不在長牆（≥ {p.wall_min_length_m} m）{p.wall_search_m} m 內")
        points, viewers = points[near_wall], viewers[near_wall]
        clusters = self._cluster(points, p.door_cluster_radius_m)
        solid = [c for c in clusters if len(c) >= p.door_min_hits]
        if not solid:
            raise LandmarkError(f"沒有一群門把點達到 {p.door_min_hits} 次（共 {len(points)} 點，最大一群 "
                                f"{max((len(c) for c in clusters), default=0)} 點）")
        if len(solid) > 1:
            centres = "、".join(f"({np.median(points[c], axis=0)[0]:.2f}, {np.median(points[c], axis=0)[1]:.2f})"
                               for c in solid)
            raise LandmarkError(f"有 {len(solid)} 群門把點，中心在 {centres}；請人工指定")
        members = solid[0]
        centre = np.median(points[members], axis=0)
        viewer = viewers[members].mean(axis=0)

        near = wall & (np.hypot(X - centre[0], Y - centre[1]) <= p.wall_search_m)
        if near.sum() < 3:
            raise LandmarkError(f"門把點 ({centre[0]:.2f}, {centre[1]:.2f}) 的 {p.wall_search_m} m 內雷射地圖沒有牆")
        wall = np.column_stack([X[near], Y[near]])
        origin = wall.mean(axis=0)
        _, vectors = np.linalg.eigh(np.cov((wall - origin).T))
        direction, normal = vectors[:, 1], vectors[:, 0]
        if normal @ (viewer - centre) < 0:
            normal = -normal
        on_wall = origin + direction * float((centre - origin) @ direction)
        front = on_wall + normal * p.door_standoff_m
        return Pose2D(float(front[0]), float(front[1]), math.atan2(-normal[1], -normal[0]))

    @staticmethod
    def _cluster(points: np.ndarray, radius: float) -> list[list[int]]:
        """單一連結分群：相距不到 radius 的點同一群。"""
        label = list(range(len(points)))

        def root(i: int) -> int:
            while label[i] != i:
                label[i] = label[label[i]]
                i = label[i]
            return i

        for i in range(len(points)):
            for j in range(i + 1, len(points)):
                if np.hypot(*(points[i] - points[j])) <= radius:
                    label[root(i)] = root(j)
        groups: dict[int, list[int]] = {}
        for i in range(len(points)):
            groups.setdefault(root(i), []).append(i)
        return list(groups.values())

    # ------------------------------------------------------------ 輸出
    @staticmethod
    def compose_waypoints(base: dict, found: dict[str, Pose2D | None]) -> tuple[dict, list[str]]:
        """base：人工航點檔的內容。found：標籤 → 辨識結果（None＝沒認到）。

        回傳 (新航點, 缺項)。認到的覆蓋 base；沒認到的沿用 base 的同名項並標 manual，base 沒有就不寫。
        sources 記錄每個標籤是 auto 還是 manual。
        """
        doc = {key: value for key, value in base.items() if key != "sources"}
        sources, missing = {}, []
        for label, pose in found.items():
            if pose is not None:
                doc[label] = {"x": float(pose.x), "y": float(pose.y), "yaw_deg": math.degrees(pose.yaw)}
                sources[label] = "auto"
                continue
            missing.append(label)
            if label in base:
                sources[label] = "manual"
        doc["sources"] = sources
        return doc, missing
