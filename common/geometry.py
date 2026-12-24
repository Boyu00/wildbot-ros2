"""相機幾何：針孔模型反投影，對應 class_perception.puml 的 common.geometry（負責人：A）。

決策 D07：TargetLocalizerNode 的 depth 模式＝框內對齊深度的中位數 → 相機內參反投影 → 相機 TF。
這裡只做前兩步；相機座標轉到 base_link、map 是 TF 的工作，放在節點裡。

座標系：相機光學座標（REP-103 的 *_optical_frame）：x 向右、y 向下、z 向前，單位 m。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# box_depth 只取框中央這個比例的區域
_INNER_FRACTION = 0.5


@dataclass
class PinholeCamera:
    fx: float
    fy: float
    cx: float
    cy: float

    def __post_init__(self) -> None:
        if self.fx <= 0 or self.fy <= 0:
            raise ValueError("fx、fy 必須大於 0")

    def deproject(self, u: float, v: float, depth_m: float) -> tuple[float, float, float]:
        """像素 (u, v) 與該點沿光軸的深度 z（m）→ 相機光學座標 (x, y, z)。

        depth_m 是對齊深度影像的值（沿光軸的 z，不是到相機中心的直線距離）。
        """
        if not math.isfinite(depth_m) or depth_m <= 0:
            raise ValueError(f"深度無效：{depth_m}")
        x = (u - self.cx) * depth_m / self.fx
        y = (v - self.cy) * depth_m / self.fy
        return (x, y, depth_m)

    def depth_from_height(self, box_height_px: float, object_height_m: float) -> float:
        """深度無效時的備援：由框高（像素）與已知物體高度（m）估計沿光軸的深度 z = fy × H ÷ h。

        用在鋁罐反光、深度回傳 0 的情況（罐高約 0.12 m，實測後寫入設定檔）。
        假設物體直立、大致正對相機；倒下的罐子框高變小，估出的距離會偏遠，
        所以對位時要以深度為主，這個值只在深度無效時使用。
        """
        if not math.isfinite(box_height_px) or box_height_px <= 0:
            raise ValueError(f"框高無效：{box_height_px}")
        if object_height_m <= 0:
            raise ValueError("object_height_m 必須大於 0")
        return self.fy * object_height_m / box_height_px

    @staticmethod
    def box_depth(depth_m: np.ndarray, box_xyxy: tuple[float, float, float, float],
                  min_m: float, max_m: float, percentile: float = 50.0) -> float | None:
        """框內有效深度的百分位數（m）；沒有有效深度時回傳 None（D07：深度無效時不輸出）。

        只取框中央 50% 的區域，減少框邊的背景深度；0、NaN 與超出 [min_m, max_m] 的值視為無效。
        percentile：鋁罐、熊貓用 50（中位數）；細長的門把框內背景多，改用較小的值（例如 20）取前景。
        depth_m 單位是 m：實車深度影像通常是 uint16、單位 mm，呼叫前要乘 0.001。
        """
        if depth_m.ndim != 2:
            raise ValueError("depth_m 必須是 2 維深度影像（單位 m）")
        if not 0.0 <= percentile <= 100.0:
            raise ValueError("percentile 必須在 0–100 之間")
        h, w = depth_m.shape
        x1, y1, x2, y2 = box_xyxy
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        hw, hh = (x2 - x1) * _INNER_FRACTION / 2, (y2 - y1) * _INNER_FRACTION / 2
        c1, c2 = max(0, int(math.floor(cx - hw))), min(w, int(math.ceil(cx + hw)))
        r1, r2 = max(0, int(math.floor(cy - hh))), min(h, int(math.ceil(cy + hh)))
        if c1 >= c2 or r1 >= r2:
            return None
        patch = depth_m[r1:r2, c1:c2].astype(float).ravel()
        valid = patch[np.isfinite(patch) & (patch >= min_m) & (patch <= max_m)]
        if valid.size == 0:
            return None
        return float(np.percentile(valid, percentile))


def plausible_height(box_y1: float, box_y2: float, image_height: float, depth_m: float, fy: float,
                     min_m: float, max_m: float, edge_px: float = 2.0) -> bool:
    """框高換算的實際高度（框高 × 深度 ÷ fy）是否在 [min_m, max_m] 內；0 表示那一邊不檢查。

    用來擋掉被認成目標、但大小明顯不對的東西（例如紅色小方塊被認成鋁罐）。
    框貼著影像上緣或下緣（edge_px 內）時物體被切掉一部分，只檢查上限。
    倒下的罐子框高約等於罐身直徑，min_m 要比直徑小。
    """
    if not (math.isfinite(depth_m) and depth_m > 0 and fy > 0):
        raise ValueError("depth_m、fy 必須是正數")
    height = (box_y2 - box_y1) * depth_m / fy
    if max_m > 0 and height > max_m:
        return False
    cut = box_y1 <= edge_px or box_y2 >= image_height - edge_px
    return cut or min_m <= 0 or height >= min_m



def quaternion_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """單位四元數 (x, y, z, w) → 3×3 旋轉矩陣（geometry_msgs 的順序）。"""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0:
        raise ValueError("四元數長度為 0")
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def register_depth(depth_m: np.ndarray, depth_cam: PinholeCamera, color_cam: PinholeCamera,
                   rotation: np.ndarray, translation: np.ndarray, color_hw: tuple[int, int],
                   stride: int = 1) -> np.ndarray:
    """軟體對齊：深度影像（深度相機視角）→ 彩色相機視角、彩色影像大小的深度（m，沒有值的地方是 0）。

    每個深度像素用深度內參反投影成點，rotation、translation 把點從深度相機光學座標轉到彩色相機光學座標
    （TF lookup_transform(彩色 frame, 深度 frame) 的結果），再用彩色內參投影。多個點落在同一個彩色像素時取最近的。
    stride > 1 時只取每 stride 個像素（較快；對齊後的影像會有小洞，box_depth 取中位數時會略過）。
    實車相機的硬體對齊沒有打開時用（2026-12-13：深度 1280×800、彩色 1280×720，兩顆鏡頭相距約 1 cm）。
    """
    if depth_m.ndim != 2:
        raise ValueError("depth_m 必須是 2 維深度影像（單位 m）")
    if stride < 1:
        raise ValueError("stride 必須 ≥ 1")
    h_c, w_c = color_hw
    vs, us = np.mgrid[0:depth_m.shape[0]:stride, 0:depth_m.shape[1]:stride]
    z = depth_m[vs, us]
    valid = np.isfinite(z) & (z > 0)
    us, vs, z = us[valid].astype(float), vs[valid].astype(float), z[valid]
    points = np.stack([(us - depth_cam.cx) * z / depth_cam.fx, (vs - depth_cam.cy) * z / depth_cam.fy, z])
    pc = np.asarray(rotation, float) @ points + np.asarray(translation, float).reshape(3, 1)
    front = pc[2] > 0
    pc = pc[:, front]
    u = np.rint(color_cam.fx * pc[0] / pc[2] + color_cam.cx).astype(np.int64)
    v = np.rint(color_cam.fy * pc[1] / pc[2] + color_cam.cy).astype(np.int64)
    inside = (u >= 0) & (u < w_c) & (v >= 0) & (v < h_c)
    out = np.full(h_c * w_c, np.inf)
    np.minimum.at(out, v[inside] * w_c + u[inside], pc[2][inside])
    out[np.isinf(out)] = 0.0
    return out.reshape(h_c, w_c)
