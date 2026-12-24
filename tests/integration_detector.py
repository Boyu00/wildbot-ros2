"""YoloDetector 載入真權重的整合測試（V04）。不在預設的 unittest discover 裡，要另外執行：

    WILDBOT_WEIGHTS_DIR=/path/to/weights WILDBOT_TEST_IMAGES=/path/to/images \
        python -m unittest tests.integration_detector -v

需要：pip install ultralytics opencv-python；權重 course_best.pt（weights/README.md 有記錄來源與 SHA-256）；
WILDBOT_TEST_IMAGES 底下的 .jpg／.png（例如用 sensor_test/camera_capture.py 從 Unity 存的熊貓與門把畫面）。
缺少任何一項時測試會失敗並說明缺什麼，不會略過（AGENTS.md 原則 IV）。
"""
import hashlib
import os
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.detection import YoloDetector  # noqa: E402

COURSE_SHA256 = "66d96497b4ec265abef1907a701f066919655ef36e1dcba6ef781ab8dc9291e4"
COURSE_CLASSES = ["black_bear", "purple_panda_figure", "red_bar", "robot"]


def _require_env(name: str) -> Path:
    value = os.environ.get(name)
    if not value:
        raise AssertionError(f"沒有設定環境變數 {name}")
    path = Path(value)
    if not path.exists():
        raise AssertionError(f"{name}={path} 不存在")
    return path


class CourseBestTest(unittest.TestCase):
    def setUp(self):
        weights = _require_env("WILDBOT_WEIGHTS_DIR") / "course_best.pt"
        if not weights.is_file():
            self.fail(f"找不到 {weights}")
        digest = hashlib.sha256(weights.read_bytes()).hexdigest()
        self.assertEqual(digest, COURSE_SHA256, "雜湊與 weights/README.md 不同，不載入來源不明的權重")
        self.weights = weights

    def test_class_order_matches_readme(self):
        det = YoloDetector(str(self.weights), COURSE_CLASSES, 0.25)
        names = [det._names[i] for i in sorted(det._names)]
        self.assertEqual(names, COURSE_CLASSES, "類別順序與 weights/README.md 不同，更新 README")

    def test_runs_on_saved_images(self):
        try:
            import cv2
        except ImportError:
            self.fail("需要 opencv-python 讀圖：pip install opencv-python")
        images = sorted(p for p in _require_env("WILDBOT_TEST_IMAGES").iterdir()
                        if p.suffix.lower() in (".jpg", ".jpeg", ".png"))
        self.assertTrue(images, "WILDBOT_TEST_IMAGES 底下沒有圖片")
        # 模擬設定：black_bear 當成 purple_panda_figure（DetectorNode 的 label_aliases）
        det = YoloDetector(str(self.weights), ["purple_panda_figure", "black_bear", "red_bar"], 0.25,
                           {"black_bear": "purple_panda_figure"})
        with_detection = 0
        for p in images:
            img = cv2.imread(str(p))
            self.assertIsNotNone(img, f"讀不到 {p}")
            found = det.detect(img)
            self.assertNotIn("black_bear", {d.label for d in found})
            with_detection += bool(found)
            print(f"{p.name}: " + (", ".join(f"{d.label} {d.confidence:.2f}" for d in found) or "（沒有偵測）"))
        print(f"{with_detection}/{len(images)} 張有偵測")
        self.assertGreater(with_detection, 0, "所有圖片都沒有偵測：權重、類別或圖片有問題")


if __name__ == "__main__":
    unittest.main()
