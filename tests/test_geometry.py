"""common/geometry.py 的單元測試：用已知答案的合成點驗證反投影與框內深度。"""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.geometry import PinholeCamera, plausible_height, quaternion_to_matrix, register_depth  # noqa: E402

# 640x480、水平視角 90° 的相機：fx = 320 / tan(45°) = 320
CAM = PinholeCamera(fx=320.0, fy=320.0, cx=320.0, cy=240.0)


class DeprojectTest(unittest.TestCase):
    def test_principal_point_is_on_optical_axis(self):
        self.assertEqual(CAM.deproject(320.0, 240.0, 1.5), (0.0, 0.0, 1.5))

    def test_known_point_round_trip(self):
        # 相機座標 (0.3, -0.1, 1.2) 投影成像素，再反投影回來
        x, y, z = 0.3, -0.1, 1.2
        u = CAM.fx * x / z + CAM.cx
        v = CAM.fy * y / z + CAM.cy
        rx, ry, rz = CAM.deproject(u, v, z)
        self.assertAlmostEqual(rx, x)
        self.assertAlmostEqual(ry, y)
        self.assertAlmostEqual(rz, z)

    def test_image_edge_matches_field_of_view(self):
        # 影像右緣在 45° 方向：x == z
        x, _, z = CAM.deproject(640.0, 240.0, 2.0)
        self.assertAlmostEqual(math.degrees(math.atan2(x, z)), 45.0)

    def test_invalid_depth_raises(self):
        for d in (0.0, -1.0, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                CAM.deproject(100.0, 100.0, d)

    def test_invalid_intrinsics_raise(self):
        with self.assertRaises(ValueError):
            PinholeCamera(fx=0.0, fy=320.0, cx=320.0, cy=240.0)


class DepthFromHeightTest(unittest.TestCase):
    def test_round_trip_with_projection(self):
        # 0.12 m 高的罐子在 1.0 m 處，投影高度 = fy × 0.12 ÷ 1.0 = 38.4 像素
        self.assertAlmostEqual(CAM.depth_from_height(38.4, 0.12), 1.0)

    def test_half_height_doubles_distance(self):
        self.assertAlmostEqual(CAM.depth_from_height(19.2, 0.12), 2.0)

    def test_invalid_inputs_raise(self):
        for h in (0.0, -3.0, float("nan")):
            with self.assertRaises(ValueError):
                CAM.depth_from_height(h, 0.12)
        with self.assertRaises(ValueError):
            CAM.depth_from_height(30.0, 0.0)


class BoxDepthTest(unittest.TestCase):
    def test_low_percentile_picks_thin_foreground(self):
        # 門把：細長的橫條，框中央區域只有 30% 是門把（0.6 m），其餘是門板後方（0.9 m）
        depth = np.full((480, 640), 0.9)
        depth[235:241, 200:440] = 0.6
        box = (200.0, 220.0, 440.0, 260.0)
        self.assertAlmostEqual(PinholeCamera.box_depth(depth, box, 0.15, 6.0), 0.9)          # 中位數量到背景
        self.assertAlmostEqual(PinholeCamera.box_depth(depth, box, 0.15, 6.0, 20.0), 0.6)    # 第 20 百分位量到門把

    def test_bad_percentile_raises(self):
        with self.assertRaises(ValueError):
            PinholeCamera.box_depth(np.ones((10, 10)), (0, 0, 10, 10), 0.1, 5.0, 120.0)

    def test_target_depth_wins_over_background_at_box_edge(self):
        depth = np.full((480, 640), 3.0)          # 背景 3 m
        depth[200:280, 300:340] = 0.8             # 罐子 0.8 m
        box = (290.0, 190.0, 350.0, 290.0)        # 框比罐子大一圈，邊緣含背景
        self.assertAlmostEqual(PinholeCamera.box_depth(depth, box, 0.15, 6.0), 0.8)

    def test_zero_and_out_of_range_are_ignored(self):
        depth = np.zeros((480, 640))
        depth[230:250, 310:330] = 1.2
        depth[230:235, 310:330] = 9.0             # 超出範圍
        self.assertAlmostEqual(PinholeCamera.box_depth(depth, (300, 220, 340, 260), 0.15, 6.0), 1.2)

    def test_no_valid_depth_returns_none(self):
        depth = np.zeros((480, 640))
        self.assertIsNone(PinholeCamera.box_depth(depth, (300, 220, 340, 260), 0.15, 6.0))

    def test_box_outside_image_returns_none(self):
        depth = np.ones((480, 640))
        self.assertIsNone(PinholeCamera.box_depth(depth, (700, 500, 760, 560), 0.15, 6.0))


class PlausibleHeightTest(unittest.TestCase):
    """罐高 11.5 cm（實測）；車上相機 fy 約 380 px 時，1 m 外的直立罐框高約 44 px。"""
    FY = 380.0

    def test_upright_can_passes(self):
        self.assertTrue(plausible_height(200, 244, 480, 1.0, self.FY, 0.05, 0.20))   # 0.116 m

    def test_small_red_cube_rejected(self):
        self.assertFalse(plausible_height(200, 215, 480, 1.0, self.FY, 0.05, 0.20))  # 0.039 m

    def test_too_tall_rejected(self):
        self.assertFalse(plausible_height(100, 300, 480, 1.0, self.FY, 0.05, 0.20))  # 0.53 m

    def test_fallen_can_passes_with_wide_range(self):
        self.assertTrue(plausible_height(200, 225, 480, 1.0, self.FY, 0.05, 0.20))   # 0.066 m（罐身直徑）

    def test_cut_at_bottom_edge_only_checks_max(self):
        # 罐子貼著畫面下緣只露一小段：不擋；負對照是同樣框高但不貼邊（上面的方塊）會被擋
        self.assertTrue(plausible_height(465, 479, 480, 0.4, self.FY, 0.05, 0.20))
        self.assertTrue(plausible_height(0, 10, 480, 1.0, self.FY, 0.05, 0.20))
        self.assertFalse(plausible_height(0, 300, 480, 1.0, self.FY, 0.05, 0.20))   # 貼邊仍檢查上限

    def test_zero_disables_each_side(self):
        self.assertTrue(plausible_height(200, 202, 480, 1.0, self.FY, 0.0, 0.20))
        self.assertTrue(plausible_height(0, 480, 480, 5.0, self.FY, 0.05, 0.0))

    def test_invalid_inputs_raise(self):
        with self.assertRaises(ValueError):
            plausible_height(0, 10, 480, 0.0, self.FY, 0.05, 0.2)
        with self.assertRaises(ValueError):
            plausible_height(0, 10, 480, 1.0, 0.0, 0.05, 0.2)


class RegisterDepthTest(unittest.TestCase):
    CAM = PinholeCamera(fx=100.0, fy=100.0, cx=32.0, cy=24.0)

    def test_identity_keeps_image(self):
        depth = np.full((48, 64), 2.0)
        depth[10, 20] = 0.0
        out = register_depth(depth, self.CAM, self.CAM, np.eye(3), np.zeros(3), (48, 64))
        np.testing.assert_allclose(out, depth)

    def test_translation_direction(self):
        # 只有中心一點，深度 1 m；深度 → 彩色的平移 x = -0.1 m → 彩色像素往左 fx × 0.1 = 10 px
        depth = np.zeros((48, 64))
        depth[24, 32] = 1.0
        out = register_depth(depth, self.CAM, self.CAM, np.eye(3), np.array([-0.1, 0.0, 0.0]), (48, 64))
        self.assertEqual(list(zip(*np.nonzero(out))), [(24, 22)])
        # 負對照：平移方向反過來就落在右邊 42，不是 22
        flipped = register_depth(depth, self.CAM, self.CAM, np.eye(3), np.array([0.1, 0.0, 0.0]), (48, 64))
        self.assertEqual(list(zip(*np.nonzero(flipped))), [(24, 42)])

    def test_different_intrinsics_and_size(self):
        # 深度 64×48、fx 200；彩色 32×24、fx 100（視角相同、解析度一半）：2 m 平面對齊後仍是 2 m
        depth_cam = PinholeCamera(fx=200.0, fy=200.0, cx=32.0, cy=24.0)
        color_cam = PinholeCamera(fx=100.0, fy=100.0, cx=16.0, cy=12.0)
        out = register_depth(np.full((48, 64), 2.0), depth_cam, color_cam, np.eye(3), np.zeros(3), (24, 32))
        self.assertEqual(out.shape, (24, 32))
        self.assertGreater(np.count_nonzero(out) / out.size, 0.95)
        np.testing.assert_allclose(out[out > 0], 2.0)

    def test_nearest_point_wins(self):
        # 兩個深度像素落到同一個彩色像素：取近的
        depth = np.zeros((48, 64))
        depth[24, 32] = 1.0
        depth[24, 33] = 3.0
        color = PinholeCamera(fx=1.0, fy=1.0, cx=32.0, cy=24.0)   # 焦距很小，兩點都投到中心
        out = register_depth(depth, self.CAM, color, np.eye(3), np.zeros(3), (48, 64))
        self.assertEqual(out[24, 32], 1.0)

    def test_stride_and_invalid(self):
        out = register_depth(np.full((48, 64), 2.0), self.CAM, self.CAM, np.eye(3), np.zeros(3), (48, 64), stride=2)
        self.assertAlmostEqual(np.count_nonzero(out) / out.size, 0.25)
        with self.assertRaises(ValueError):
            register_depth(np.zeros(5), self.CAM, self.CAM, np.eye(3), np.zeros(3), (48, 64))

    def test_quaternion_to_matrix(self):
        np.testing.assert_allclose(quaternion_to_matrix(0, 0, 0, 1), np.eye(3))
        s = math.sqrt(0.5)   # 繞 z 轉 90°：x 軸轉到 y 軸
        np.testing.assert_allclose(quaternion_to_matrix(0, 0, s, s) @ [1, 0, 0], [0, 1, 0], atol=1e-12)


if __name__ == "__main__":
    unittest.main()
