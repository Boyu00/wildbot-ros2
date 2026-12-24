"""common/detection.py 的單元測試（不需要 ultralytics 或權重）。

這裡只驗證「模型輸出陣列 → Detection」的轉換與建構時的檢查；真的載入權重推論的測試在
tests/integration_detector.py，要另外執行。
"""
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np  # noqa: E402

from common.detection import (YoloDetector, _check_onnx_imgsz, _decode_output, _letterbox_params, _names_dict,  # noqa: E402
                              _nms_per_class, _to_detections, _unletterbox, lift_shadows)

NAMES = {0: "black_bear", 1: "purple_panda_figure", 2: "red_bar", 3: "robot"}


class LiftShadowsTest(unittest.TestCase):
    def setUp(self):
        try:
            import cv2  # noqa: F401
            import numpy
        except ImportError:
            self.skipTest("需要 OpenCV、numpy")
        self.np = numpy

    def test_dark_region_lifted_bright_region_kept(self):
        img = self.np.full((360, 640, 3), 150, self.np.uint8)
        img[:, :200] = 25
        out = lift_shadows(img, 110.0)
        self.assertGreater(out[:, :100].mean(), 80)
        self.assertTrue((out[:, 400:] == 150).all())
        self.assertEqual((out.shape, out.dtype), (img.shape, img.dtype))
        self.assertTrue((img[:, :200] == 25).all())      # 不改原圖

    def test_bright_image_untouched(self):
        img = self.np.full((360, 640, 3), 150, self.np.uint8)
        self.assertTrue((lift_shadows(img, 110.0) == img).all())

    def test_black_image_does_not_fail(self):
        self.assertEqual(lift_shadows(self.np.zeros((360, 640, 3), self.np.uint8), 110.0).max(), 0)


class ToDetectionsTest(unittest.TestCase):
    def test_filters_labels_and_confidence_and_sorts(self):
        xyxy = [[0, 0, 10, 10], [5, 5, 20, 20], [1, 2, 3, 4], [7, 7, 9, 9]]
        conf = [0.6, 0.9, 0.95, 0.2]
        cls = [1, 1, 3, 1]
        dets = _to_detections(xyxy, conf, cls, NAMES, ["purple_panda_figure"], 0.5)
        self.assertEqual([d.confidence for d in dets], [0.9, 0.6])
        self.assertEqual(dets[0].box_xyxy, (5.0, 5.0, 20.0, 20.0))
        self.assertTrue(all(d.label == "purple_panda_figure" and d.distance_m is None for d in dets))

    def test_empty_output(self):
        self.assertEqual(_to_detections([], [], [], NAMES, ["red_bar"], 0.5), [])

    def test_unknown_class_id_raises(self):
        with self.assertRaises(ValueError):
            _to_detections([[0, 0, 1, 1]], [0.9], [7], NAMES, ["red_bar"], 0.5)

    def test_length_mismatch_raises(self):
        with self.assertRaises(ValueError):
            _to_detections([[0, 0, 1, 1]], [0.9, 0.8], [2], NAMES, ["red_bar"], 0.5)

    def test_alias_merges_label_and_drops_duplicate_box(self):
        # 同一隻熊貓同時被認成兩類（框幾乎重疊）：改名後只剩信心度高的那個
        xyxy = [[100, 100, 200, 300], [102, 98, 201, 305], [400, 100, 450, 200]]
        conf = [0.7, 0.8, 0.6]
        cls = [1, 0, 0]
        aliases = {"black_bear": "purple_panda_figure"}
        dets = _to_detections(xyxy, conf, cls, NAMES, ["purple_panda_figure", "black_bear"], 0.25, aliases)
        self.assertEqual([(d.label, d.confidence) for d in dets],
                         [("purple_panda_figure", 0.8), ("purple_panda_figure", 0.6)])

    def test_negative_control_without_alias_both_boxes_stay(self):
        # 負對照：不設別名時兩個重疊框類別不同，兩個都留（這就是 TargetMemory 會記成兩個目標的情況）
        xyxy = [[100, 100, 200, 300], [102, 98, 201, 305]]
        dets = _to_detections(xyxy, [0.7, 0.8], [1, 0], NAMES, ["purple_panda_figure", "black_bear"], 0.25)
        self.assertEqual(sorted(d.label for d in dets), ["black_bear", "purple_panda_figure"])

    def test_same_label_far_apart_both_kept(self):
        dets = _to_detections([[0, 0, 10, 10], [20, 0, 30, 10]], [0.9, 0.8], [2, 2], NAMES, ["red_bar"], 0.25)
        self.assertEqual(len(dets), 2)

    def test_names_list_and_dict(self):
        self.assertEqual(_names_dict(["a", "b"]), {0: "a", 1: "b"})
        self.assertEqual(_names_dict({"0": "a"}), {0: "a"})


class ConstructorChecksTest(unittest.TestCase):
    def test_missing_weights_file_fails_clearly(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(FileNotFoundError):
                YoloDetector(str(Path(d) / "nope.pt"), ["red_bar"], 0.5)

    def test_bad_arguments(self):
        with self.assertRaises(ValueError):
            YoloDetector("x.pt", [], 0.5)
        with self.assertRaises(ValueError):
            YoloDetector("x.pt", ["red_bar"], 1.5)


    def test_bad_aliases(self):
        with self.assertRaises(ValueError):   # 來源類別不在 labels
            YoloDetector("x.pt", ["red_bar"], 0.5, {"black_bear": "red_bar"})
        with self.assertRaises(ValueError):   # 連鎖改名
            YoloDetector("x.pt", ["a", "b"], 0.5, {"a": "b", "b": "c"})


class OnnxPostprocessTest(unittest.TestCase):
    """ONNX 路徑（D49）的前處理參數與輸出解碼；不需要 onnxruntime 或權重。"""

    def test_letterbox_car_camera_exact_fit(self):
        # 車上相機 640x480 進 480x640 的模型：不縮放、不補邊
        self.assertEqual(_letterbox_params((480, 640), (480, 640)), (1.0, (0, 0), (480, 640)))

    def test_letterbox_wide_image_pads_top_and_bottom(self):
        r, (top, left), (nh, nw) = _letterbox_params((576, 1024), (480, 640))
        self.assertAlmostEqual(r, 0.625)
        self.assertEqual(((nh, nw), left), ((360, 640), 0))
        self.assertEqual(top, 60)

    def test_unletterbox_round_trip_and_clip(self):
        r, (top, left), _ = _letterbox_params((576, 1024), (480, 640))
        model_box = np.array([[100 * r + left, 200 * r + top, 300 * r + left, 400 * r + top],
                              [-10, -10, 700, 500]])
        back = _unletterbox(model_box, r, top, left, (576, 1024))
        np.testing.assert_allclose(back[0], [100, 200, 300, 400], atol=1e-6)
        np.testing.assert_allclose(back[1], [0, 0, 1024, 576])   # 超出影像的裁掉

    def test_decode_raw_output_filters_and_converts(self):
        # (1, 4 + 2 類, 3 個預測)：cx, cy, w, h, 類 0 分數, 類 1 分數
        raw = np.array([[[50, 200, 400],
                         [50, 100, 300],
                         [20, 40, 10],
                         [40, 20, 10],
                         [0.9, 0.1, 0.05],
                         [0.05, 0.6, 0.1]]], dtype=np.float32)
        xyxy, conf, cls = _decode_output(raw, 0.25)
        np.testing.assert_allclose(xyxy, [[40, 30, 60, 70], [180, 90, 220, 110]])
        np.testing.assert_allclose(conf, [0.9, 0.6], rtol=1e-6)
        self.assertEqual(cls.tolist(), [0.0, 1.0])

    def test_decode_raw_output_nms_same_class_only(self):
        # 兩個幾乎重疊的類 0 框只留高的；重疊的類 1 框保留（NMS 只在同類別內）
        raw = np.array([[[100, 102, 101],
                         [100, 101, 100],
                         [50, 50, 50],
                         [50, 50, 50],
                         [0.8, 0.9, 0.0],
                         [0.0, 0.0, 0.7]]], dtype=np.float32)
        xyxy, conf, cls = _decode_output(raw, 0.25)
        np.testing.assert_allclose(conf, [0.9, 0.7], rtol=1e-6)
        self.assertEqual(cls.tolist(), [0.0, 1.0])

    def test_decode_end2end_output(self):
        e2e = np.zeros((1, 300, 6), dtype=np.float32)
        e2e[0, 0] = [10, 20, 30, 40, 0.8, 1]
        e2e[0, 1] = [50, 60, 70, 80, 0.1, 0]
        xyxy, conf, cls = _decode_output(e2e, 0.25)
        np.testing.assert_allclose(xyxy, [[10, 20, 30, 40]])
        self.assertEqual(cls.tolist(), [1.0])

    def test_onnx_input_must_match_imgsz(self):
        _check_onnx_imgsz("m.onnx", (480, 640), 640)
        with self.assertRaises(ValueError):          # 實車設定 960，模型卻是 480×640
            _check_onnx_imgsz("m.onnx", (480, 640), 960)

    def test_decode_unknown_shape_raises(self):
        with self.assertRaises(ValueError):
            _decode_output(np.zeros((2, 5, 10)), 0.25)

    def test_decode_nothing_above_threshold(self):
        xyxy, conf, cls = _decode_output(np.zeros((1, 5, 8), dtype=np.float32), 0.25)
        self.assertEqual((xyxy.shape, len(conf), len(cls)), ((0, 4), 0, 0))

    def test_nms_negative_control_far_boxes_kept(self):
        xyxy = np.array([[0, 0, 10, 10], [100, 0, 110, 10]], dtype=float)
        self.assertEqual(_nms_per_class(xyxy, np.array([0.5, 0.9]), np.array([0, 0]), 0.7).tolist(), [1, 0])


if __name__ == "__main__":
    unittest.main()
