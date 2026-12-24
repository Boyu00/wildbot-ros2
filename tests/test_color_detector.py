"""ColorDetector（S09 模擬門把顏色偵測）的單元測試：用畫出來的影像驗證框、ROI 與門檻。

需要 OpenCV（DetectorNode 與 Docker 映像都有）；缺少時明確失敗，不略過。
"""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.detection import ColorDetector  # noqa: E402

GOLD_BGR = (0, 170, 230)      # OpenCV HSV ≈ (22, 255, 230)
YELLOW_BGR = (0, 220, 230)    # 車身黃，H ≈ 28，也在門檻內：要靠 ROI 排除
BLUE_BGR = (200, 80, 0)       # 門框藍，H ≈ 107
GRAY_BGR = (128, 128, 128)    # S = 0


def make(**kw):
    args = dict(label="red_bar", hsv_lower=(8, 50, 60), hsv_upper=(30, 255, 255),
                roi_xyxy=(20, 0, 620, 395), min_area_px=150)
    args.update(kw)
    return ColorDetector(**args)


def blank():
    img = np.zeros((480, 640, 3), np.uint8)
    img[:] = GRAY_BGR
    return img


class ColorDetectorTest(unittest.TestCase):
    def test_gold_bar_box(self):
        img = blank()
        img[200:212, 250:400] = GOLD_BGR     # 橫桿：x 250–399、y 200–211
        dets = make().detect(img)
        self.assertEqual(len(dets), 1)
        d = dets[0]
        self.assertEqual(d.label, "red_bar")
        self.assertEqual(d.confidence, 1.0)
        self.assertIsNone(d.distance_m)
        self.assertEqual(d.box_xyxy, (250.0, 200.0, 400.0, 212.0))

    def test_no_gold_returns_empty(self):
        img = blank()
        img[100:300, 100:500] = BLUE_BGR      # 負對照：大片藍色門板不能被當成門把
        self.assertEqual(make().detect(img), [])

    def test_car_body_outside_roi_ignored(self):
        img = blank()
        img[400:480, 0:640] = YELLOW_BGR      # 車身在 ROI 下方，面積比門把大很多
        img[200:212, 250:400] = GOLD_BGR
        dets = make().detect(img)
        self.assertEqual([d.box_xyxy for d in dets], [(250.0, 200.0, 400.0, 212.0)])

    def test_car_body_detected_without_roi(self):
        # 對照：ROI 設成整張影像時，車身會贏過門把；證明上一個測試是 ROI 在起作用
        img = blank()
        img[400:480, 0:640] = YELLOW_BGR
        img[200:212, 250:400] = GOLD_BGR
        dets = make(roi_xyxy=(0, 0, 640, 480)).detect(img)
        self.assertEqual(dets[0].box_xyxy, (0.0, 400.0, 640.0, 480.0))

    def test_edge_pole_outside_roi_ignored(self):
        img = blank()
        img[0:395, 0:15] = GOLD_BGR           # 左邊緣直桿
        self.assertEqual(make().detect(img), [])

    def test_small_blob_below_min_area(self):
        img = blank()
        img[100:110, 100:110] = GOLD_BGR      # 100 px < 150
        self.assertEqual(make().detect(img), [])
        self.assertEqual(len(make(min_area_px=100).detect(img)), 1)

    def test_largest_blob_wins(self):
        img = blank()
        img[100:115, 100:130] = GOLD_BGR      # 450 px
        img[250:262, 300:450] = GOLD_BGR      # 1800 px
        dets = make().detect(img)
        self.assertEqual(dets[0].box_xyxy, (300.0, 250.0, 450.0, 262.0))

    def test_small_gap_is_closed(self):
        img = blank()
        img[200:212, 250:320] = GOLD_BGR
        img[200:212, 322:400] = GOLD_BGR      # 2 px 斷開（例如被夾爪擋住一條線）
        self.assertEqual(make().detect(img)[0].box_xyxy, (250.0, 200.0, 400.0, 212.0))

    def test_hue_out_of_range_rejected(self):
        img = blank()
        img[200:212, 250:400] = GOLD_BGR
        self.assertEqual(make(hsv_lower=(25, 50, 60), hsv_upper=(30, 255, 255)).detect(img), [])

    def test_invalid_params(self):
        for kw in (dict(label=""), dict(hsv_lower=(31, 0, 0)), dict(hsv_upper=(180, 255, 255)),
                   dict(hsv_lower=(1, 2)), dict(roi_xyxy=(100, 0, 50, 10)), dict(roi_xyxy=(0, 0, 10)),
                   dict(min_area_px=0)):
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                make(**kw)

    def test_roi_outside_image_raises(self):
        with self.assertRaises(ValueError):
            make(roi_xyxy=(700, 0, 800, 100)).detect(blank())

    def test_roi_past_image_edge_raises(self):
        # 影像比調參時小（例如 320×240）：ROI 超出邊界要報錯，不能裁切後照樣跑
        with self.assertRaises(ValueError):
            make().detect(np.zeros((240, 320, 3), np.uint8))


if __name__ == "__main__":
    unittest.main()
