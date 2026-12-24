"""tools/vision/dataset_utils.py 的單元測試（不需要 cv2 或 ultralytics）。"""
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "vision"))
import dataset_utils as du  # noqa: E402


class LabelFormatTest(unittest.TestCase):
    def test_xyxy_to_yolo(self):
        self.assertEqual(du.xyxy_to_yolo((100, 50, 300, 250), 400, 500), (0.5, 0.3, 0.5, 0.4))

    def test_boxes_are_clipped_to_image(self):
        cx, cy, w, h = du.xyxy_to_yolo((-50, -50, 100, 100), 200, 200)
        self.assertEqual((cx, cy, w, h), (0.25, 0.25, 0.5, 0.5))

    def test_format_and_read_round_trip(self):
        text = du.format_label_lines([(100, 50, 300, 250), (0, 0, 0.1, 0.1)], 400, 500)
        self.assertEqual(text.count("\n"), 1)  # 太小的框被丟掉
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "a.txt"
            p.write_text(text, encoding="utf-8")
            (box,) = du.read_yolo_labels(p, 400, 500)
        for got, want in zip(box, (100, 50, 300, 250)):
            self.assertAlmostEqual(got, want, places=3)

    def test_empty_label_file(self):
        self.assertEqual(du.format_label_lines([], 640, 480), "")

    def test_label_path_for(self):
        p = Path("datasets/coke_can/images/s1/a.jpg")
        self.assertEqual(du.label_path_for(p), Path("datasets/coke_can/labels/s1/a.txt"))
        with self.assertRaises(ValueError):
            du.label_path_for(Path("x/a.jpg"))


class MatchTest(unittest.TestCase):
    def test_iou(self):
        self.assertAlmostEqual(du.iou_xyxy((0, 0, 2, 2), (1, 0, 3, 2)), 1 / 3)
        self.assertEqual(du.iou_xyxy((0, 0, 1, 1), (2, 2, 3, 3)), 0.0)

    def test_one_prediction_cannot_match_two_targets(self):
        gt = [(0, 0, 10, 10), (1, 0, 11, 10)]
        self.assertEqual(du.count_matches(gt, [(0, 0, 10, 10)]), 1)

    def test_low_iou_is_not_a_match(self):
        self.assertEqual(du.count_matches([(0, 0, 10, 10)], [(8, 8, 18, 18)]), 0)


class SplitTest(unittest.TestCase):
    def make_tree(self, root: Path, sessions: dict[str, int]):
        for s, n in sessions.items():
            (root / s).mkdir(parents=True)
            for i in range(n):
                (root / s / f"{s}_{i:03d}.jpg").write_bytes(b"")

    def test_test_session_is_never_in_train_or_val(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            self.make_tree(root, {"s1": 40, "s2": 40, "s3": 20, "distractor_a": 10})
            sp = du.split_by_session(root, ["s3"], 0.25, seed=1)
            self.assertEqual({p.parent.name for p in sp["test"]}, {"s3"})
            self.assertNotIn("s3", {p.parent.name for p in sp["train"] + sp["val"]})
            self.assertEqual(len(sp["train"]) + len(sp["val"]), 90)
            self.assertEqual(len(sp["val"]), 22)

    def test_unknown_or_missing_test_session_fails(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            self.make_tree(root, {"s1": 3})
            with self.assertRaises(ValueError):
                du.split_by_session(root, ["nope"], 0.2)
            with self.assertRaises(ValueError):
                du.split_by_session(root, [], 0.2)

    def test_is_distractor(self):
        self.assertTrue(du.is_distractor(Path("images/distractor_1209/a.jpg")))
        self.assertFalse(du.is_distractor(Path("images/1209_lab/a.jpg")))


class SharpnessCutoffTest(unittest.TestCase):
    def test_drops_blurriest_fraction_per_video(self):
        values = [float(v) for v in range(1, 11)]          # 1..10
        cut = du.sharpness_cutoff(values, 0.2)
        self.assertEqual(sum(v >= cut for v in values), 8)

    def test_low_texture_video_keeps_most_frames(self):
        # 光滑地板：整支影片的變異數都低於舊的固定門檻 60，以前會全部丟掉（負對照）
        floor_video = [20.0, 22.0, 25.0, 30.0, 35.0]
        self.assertEqual(sum(v >= 60.0 for v in floor_video), 0)
        cut = du.sharpness_cutoff(floor_video, 0.2)
        self.assertEqual(sum(v >= cut for v in floor_video), 4)

    def test_floor_and_disabled(self):
        self.assertEqual(du.sharpness_cutoff([1.0, 2.0, 3.0], 0.0, 5.0), 5.0)
        self.assertEqual(du.sharpness_cutoff([], 0.2), 0.0)
        self.assertEqual(du.sharpness_cutoff([10.0, 100.0], 0.5, 50.0), 100.0)
        with self.assertRaises(ValueError):
            du.sharpness_cutoff([1.0], 1.0)


if __name__ == "__main__":
    unittest.main()
