"""tools/vision/capture_frames.py 不需要 ROS 的部分（V05 車上相機存圖）。"""
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "vision"))
import capture_frames as cf  # noqa: E402

JPEG = b"\xff\xd8\xff\xe0fake\xff\xd9"


class CaptureFramesTest(unittest.TestCase):
    def test_safe_tag(self):
        self.assertEqual(cf.safe_tag(" 1.5 "), "1.5")
        self.assertEqual(cf.safe_tag("../../etc"), "etc")
        self.assertEqual(cf.safe_tag("門把 左"), "")
        self.assertEqual(cf.safe_tag("door left"), "door_left")

    def test_image_suffix(self):
        self.assertEqual(cf.image_suffix("rgb8; jpeg compressed bgr8"), ".jpg")
        self.assertEqual(cf.image_suffix("png"), ".png")
        self.assertIsNone(cf.image_suffix("16UC1; compressedDepth png"))
        self.assertIsNone(cf.image_suffix("theora"))

    def test_saves_bytes_unchanged_and_numbers_continue(self):
        with tempfile.TemporaryDirectory() as d:
            saver = cf.FrameSaver(Path(d), "v05_1215")
            p0 = saver.save(JPEG, "jpeg")
            p1 = saver.save(JPEG, "jpeg", "1.5")
            p2 = saver.save(JPEG, "jpeg", "1.5")
            self.assertEqual(p0.relative_to(d).as_posix(), "v05_1215/v05_1215_000000.jpg")
            self.assertEqual(p1.relative_to(d).as_posix(), "v05_1215/1.5/v05_1215_1.5_000000.jpg")
            self.assertEqual(p2.name, "v05_1215_1.5_000001.jpg")
            self.assertEqual(p2.read_bytes(), JPEG)
            # 重跑：接著編號，不蓋掉
            self.assertEqual(cf.FrameSaver(Path(d), "v05_1215").save(JPEG, "jpeg", "1.5").name,
                             "v05_1215_1.5_000002.jpg")

    def test_rejects_depth_and_bad_session(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):
                cf.FrameSaver(Path(d), "v05_1215").save(b"x", "16UC1; compressedDepth")
            with self.assertRaises(ValueError):
                cf.FrameSaver(Path(d), "../x")


if __name__ == "__main__":
    unittest.main()
