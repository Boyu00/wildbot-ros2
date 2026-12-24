"""S16 模擬深度：unity_codec.py 的 UnityCodec.parse_depth 與 DepthNoiseModel。

不需要 ROS 或 Unity；需要 numpy 與 OpenCV（python3-opencv）。
測試用的 PNG 由 OpenCV 編碼，只代表「16-bit 灰階 PNG」這個格式；
Unity 實際送出的 PNG 能否解碼、方向是否正確，要在 Unity 實測（記入 docs/test_log.md）。

執行（repo 根目錄）：python -m unittest discover -s tests -v
"""
import base64
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros.unity_codec import (  # noqa: E402
    DepthNoiseModel, UnityCodec, _camera_optical_quaternion)


def depth_message(depth_mm: np.ndarray, **overrides) -> dict:
    ok, png = cv2.imencode(".png", depth_mm)
    assert ok
    msg = {
        "format": "jpeg", "width": depth_mm.shape[1], "height": depth_mm.shape[0], "data": "",
        "depthFormat": "png16", "depthWidth": depth_mm.shape[1], "depthHeight": depth_mm.shape[0],
        "depthData": base64.b64encode(png.tobytes()).decode("ascii"),
    }
    msg.update(overrides)
    return msg


class ParseDepthTest(unittest.TestCase):
    def setUp(self):
        self.codec = UnityCodec(1.0, 1.0)

    def test_roundtrip_keeps_every_value_and_orientation(self):
        # 每一格都不同，任何翻轉、轉置或位元截斷都會被抓到
        depth = (np.arange(48 * 64, dtype=np.uint32) * 21 % 65536).astype(np.uint16).reshape(48, 64)
        out = self.codec.parse_depth(depth_message(depth))
        self.assertEqual(out.dtype, np.uint16)
        np.testing.assert_array_equal(out, depth)

    def test_values_above_8_bit_survive(self):
        depth = np.full((4, 5), 9876, dtype=np.uint16)
        np.testing.assert_array_equal(self.codec.parse_depth(depth_message(depth)), depth)

    def test_message_without_depth_returns_none(self):
        self.assertIsNone(self.codec.parse_depth({"format": "jpeg", "width": 4, "height": 4, "data": ""}))

    def test_unknown_format_rejected(self):
        msg = depth_message(np.zeros((4, 4), np.uint16), depthFormat="raw16")
        with self.assertRaises(ValueError):
            self.codec.parse_depth(msg)

    def test_size_mismatch_rejected(self):
        msg = depth_message(np.zeros((4, 6), np.uint16), depthWidth=4)
        with self.assertRaises(ValueError):
            self.codec.parse_depth(msg)

    def test_8_bit_png_rejected(self):
        ok, png = cv2.imencode(".png", np.zeros((4, 4), np.uint8))
        msg = depth_message(np.zeros((4, 4), np.uint16),
                            depthData=base64.b64encode(png.tobytes()).decode("ascii"))
        with self.assertRaises(ValueError):
            self.codec.parse_depth(msg)

    def test_empty_depth_data_rejected(self):
        msg = depth_message(np.zeros((4, 4), np.uint16), depthData="")
        with self.assertRaises(ValueError):
            self.codec.parse_depth(msg)

    def test_corrupt_png_rejected(self):
        msg = depth_message(np.zeros((4, 4), np.uint16),
                            depthData=base64.b64encode(b"not a png").decode("ascii"))
        with self.assertRaises(ValueError):
            self.codec.parse_depth(msg)


class DepthNoiseModelTest(unittest.TestCase):
    def test_without_noise_values_unchanged_inside_range(self):
        model = DepthNoiseModel(0.15, 10.0, 0.0, seed=1)
        depth = np.array([[150, 1000, 10000]], dtype=np.uint16)
        np.testing.assert_array_equal(model.apply(depth), depth)

    def test_out_of_range_and_no_hit_become_zero(self):
        model = DepthNoiseModel(0.15, 10.0, 0.0, seed=1)
        depth = np.array([[0, 149, 10001, 65535, 500]], dtype=np.uint16)
        np.testing.assert_array_equal(model.apply(depth), [[0, 0, 0, 0, 500]])

    def test_noise_std_matches_coefficient_at_2_m(self):
        model = DepthNoiseModel(0.15, 10.0, 0.01, seed=7)
        out = model.apply(np.full((400, 500), 2000, dtype=np.uint16)).astype(np.float64)
        self.assertTrue((out > 0).all())
        self.assertAlmostEqual(out.mean(), 2000.0, delta=1.0)
        # 0.01 × 2² = 0.04 m = 40 mm
        self.assertAlmostEqual(out.std(), 40.0, delta=1.0)

    def test_noise_grows_with_square_of_distance(self):
        # 負對照：1 m 的雜訊應是 2 m 的四分之一（10 mm），不能和 2 m 一樣
        model = DepthNoiseModel(0.15, 10.0, 0.01, seed=7)
        out = model.apply(np.full((400, 500), 1000, dtype=np.uint16)).astype(np.float64)
        self.assertAlmostEqual(out.std(), 10.0, delta=0.5)

    def test_noise_does_not_create_depth_where_there_was_none(self):
        model = DepthNoiseModel(0.0, 10.0, 0.5, seed=3)
        self.assertEqual(int(model.apply(np.zeros((50, 50), np.uint16)).max()), 0)

    def test_noise_can_push_near_pixels_out_of_range(self):
        model = DepthNoiseModel(0.15, 10.0, 0.5, seed=3)
        out = model.apply(np.full((100, 100), 160, dtype=np.uint16))
        zeros = int((out == 0).sum())
        self.assertGreater(zeros, 0)
        self.assertTrue((out[out > 0] >= 150).all())

    def test_seed_reproducible(self):
        depth = np.full((20, 20), 1500, dtype=np.uint16)
        a = DepthNoiseModel(0.15, 10.0, 0.01, seed=11).apply(depth)
        b = DepthNoiseModel(0.15, 10.0, 0.01, seed=11).apply(depth)
        np.testing.assert_array_equal(a, b)

    def test_invalid_parameters_rejected(self):
        for args in ((1.0, 0.5, 0.0), (-0.1, 1.0, 0.0), (0.1, 70.0, 0.0), (0.1, 1.0, -0.01)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                DepthNoiseModel(*args)

    def test_rejects_non_uint16(self):
        with self.assertRaises(ValueError):
            DepthNoiseModel(0.1, 1.0, 0.0).apply(np.zeros((2, 2), np.float32))


def rotate(q, v):
    x, y, z, w = q
    r = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return r @ np.asarray(v, dtype=float)


class CameraOpticalQuaternionTest(unittest.TestCase):
    """base_link → camera_color_optical_frame：光學 z 朝前、x 朝右、y 朝下（REP 103）。"""

    def test_level_camera_matches_standard_optical_rotation(self):
        np.testing.assert_allclose(_camera_optical_quaternion(0.0), (-0.5, 0.5, -0.5, 0.5), atol=1e-12)

    def test_pitched_down_16_deg(self):
        pitch = np.radians(16.0)
        q = _camera_optical_quaternion(pitch)
        self.assertAlmostEqual(float(np.linalg.norm(q)), 1.0, places=12)
        # 光軸朝前且往下（z 為負），不是往上
        np.testing.assert_allclose(rotate(q, (0, 0, 1)), (np.cos(pitch), 0, -np.sin(pitch)), atol=1e-12)
        # 影像的右邊是車的右邊（-y）
        np.testing.assert_allclose(rotate(q, (1, 0, 0)), (0, -1, 0), atol=1e-12)
        # 影像往下是地面方向，略朝前
        np.testing.assert_allclose(rotate(q, (0, 1, 0)), (-np.sin(pitch), 0, -np.cos(pitch)), atol=1e-12)


if __name__ == "__main__":
    unittest.main()
