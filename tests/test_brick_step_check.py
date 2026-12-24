"""tools/brick_step_check.py：反投影與地板平面階差的數學。只測換算，不需要 ROS。

合成深度圖用已知的相機安裝位姿對地板與磚塊頂面做射線求交（內參是合成用的假設值，不是實車內參）。
負對照：沒有磚塊時階差要接近 0；俯角誤差、地板偏移不能讓階差變成假的。
"""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
from brick_step_check import depth_to_base, step_stats, summarize  # noqa: E402

MOUNT = {"x": 0.1025, "y": 0.020, "z": 0.250, "pitch_deg": 25.3}
W, H, FX, FY = 640, 400, 500.0, 500.0
CX, CY = W / 2, H / 2
FRONT = 0.373


def render(brick, brick_h=0.017, size=(0.10, 0.10), noise=0.003, pitch_err_deg=0.0, floor_z=0.0, seed=0):
    """回傳 H×W 的深度（m，沿光軸 z）。brick＝(x, y) 中心或 None。pitch_err_deg＝實際俯角比 MOUNT 多的度數。"""
    rng = np.random.default_rng(seed)
    p = math.radians(MOUNT["pitch_deg"] + pitch_err_deg)
    v, u = np.mgrid[0:H, 0:W]
    ox, oy, oz = (u - CX) / FX, (v - CY) / FY, np.ones_like(u, dtype=float)    # 光學座標方向（z＝1）
    fwd, left, up = oz, -ox, -oy
    dx = fwd * math.cos(p) + up * math.sin(p)
    dy = left
    dz = -fwd * math.sin(p) + up * math.cos(p)
    origin = np.array([MOUNT["x"], MOUNT["y"], MOUNT["z"]])
    depth = np.full((H, W), np.nan)
    with np.errstate(divide="ignore", invalid="ignore"):
        t_floor = (floor_z - origin[2]) / dz
        t = np.where((dz < 0) & (t_floor > 0), t_floor, np.nan)
        if brick is not None:
            t_top = (floor_z + brick_h - origin[2]) / dz
            hx, hy = origin[0] + t_top * dx, origin[1] + t_top * dy
            on_brick = (dz < 0) & (t_top > 0) & (np.abs(hx - brick[0]) < size[0] / 2) & (np.abs(hy - brick[1]) < size[1] / 2)
            t = np.where(on_brick, t_top, t)
    depth = t * 1.0                     # 方向的光軸分量為 1，所以 t 就是沿光軸的深度
    depth = depth + rng.normal(0.0, noise, depth.shape)
    depth[(depth < 0.15) | (depth > 3.0)] = np.nan
    return depth


class BrickStepTest(unittest.TestCase):
    def stats(self, f, **kw):
        brick = (FRONT + f, 0.0)
        has_brick = kw.pop("has_brick", True)
        depth = render(brick if has_brick else None, **kw)
        pts = depth_to_base(depth, FX, FY, CX, CY, MOUNT)
        return step_stats(pts, brick[0], brick[1], 0.10, 0.10)

    def test_floor_center_ray_lands_at_expected_distance(self):
        depth = np.full((H, W), 0.25 / math.sin(math.radians(25.3)))     # 光軸上的距離 0.585 m
        pts = depth_to_base(depth, FX, FY, CX, CY, MOUNT, stride=40)
        center = pts[np.argmin(np.hypot(pts[:, 0] - 0.63, pts[:, 1]))]
        self.assertAlmostEqual(center[0], 0.1025 + 0.25 / math.tan(math.radians(25.3)), delta=0.02)

    def test_brick_step_recovered_at_several_distances(self):
        for f in (0.25, 0.35, 0.50):
            s = self.stats(f)
            self.assertIsNotNone(s, f"f={f}")
            self.assertAlmostEqual(s["step_m"], 0.017, delta=0.004, msg=f"f={f}：{s}")

    def test_no_brick_gives_near_zero_step(self):
        for f in (0.25, 0.35, 0.50):
            s = self.stats(f, has_brick=False)
            self.assertIsNotNone(s, f"f={f}")
            self.assertLess(abs(s["step_m"]), 0.004, f"f={f}：{s}")

    def test_pitch_error_and_floor_offset_do_not_fake_a_step(self):
        # 俯角差 1°、地板整體高 1 cm：平面擬合要吃掉，沒有磚塊時階差仍接近 0；有磚塊時仍約 1.7 cm
        for kw in ({"pitch_err_deg": 1.0}, {"floor_z": 0.01}):
            s0 = self.stats(0.35, has_brick=False, **kw)
            s1 = self.stats(0.35, **kw)
            self.assertLess(abs(s0["step_m"]), 0.005, f"{kw}：{s0}")
            self.assertAlmostEqual(s1["step_m"], 0.017, delta=0.005, msg=f"{kw}：{s1}")

    def test_repeatability_ratio_separates_brick_from_empty_floor(self):
        with_brick = summarize([self.stats(0.35, seed=i) for i in range(8)])
        empty = summarize([self.stats(0.35, has_brick=False, seed=i) for i in range(8)])
        self.assertGreater(with_brick["ratio_repeat"], 3.0, with_brick)
        self.assertLess(abs(empty["step_m"]), 0.003, empty)

    def test_too_few_points_returns_none(self):
        pts = depth_to_base(np.full((H, W), np.nan), FX, FY, CX, CY, MOUNT)
        self.assertIsNone(step_stats(pts, 0.6, 0.0, 0.10, 0.10))


if __name__ == "__main__":
    unittest.main()
