"""tools/find_landmarks.py（S19）從命令列跑到寫出 yaml。不需要 ROS。"""
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "tests"))
sys.path.insert(0, str(REPO / "tools"))
from common.landmarks import KeyframeStore  # noqa: E402
from common.types import Pose2D  # noqa: E402
from test_landmarks import deck, grid, rails  # noqa: E402
from find_landmarks import handle_boxes_color  # noqa: E402


def write_map(folder: Path, name: str, g) -> Path:
    """寫成 map_saver 的 trinary pgm＋yaml（第一列是 y 最大處）。"""
    pixels = np.where(g.data >= 65, 0, 254).astype(np.uint8)[::-1]
    (folder / f"{name}.pgm").write_bytes(f"P5\n{pixels.shape[1]} {pixels.shape[0]}\n255\n".encode() + pixels.tobytes())
    meta = {"image": f"{name}.pgm", "resolution": g.resolution_m, "origin": [g.origin_x_m, g.origin_y_m, 0],
            "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.196, "mode": "trinary"}
    path = folder / f"{name}.yaml"
    path.write_text(yaml.safe_dump(meta), encoding="utf-8")
    return path


HSV = {"lower": [18, 40, 70], "upper": [34, 140, 140], "min_area_px": 20}


def image_with(color_rgb, box=(30, 20, 40, 50), size=(100, 80)):
    rgb = np.full((size[1], size[0], 3), (90, 90, 90), np.uint8)
    x1, y1, x2, y2 = box
    rgb[y1:y2, x1:x2] = color_rgb
    return rgb


class HandleColorTest(unittest.TestCase):
    def test_gold_block_found_with_exact_box(self):
        boxes = handle_boxes_color(image_with((110, 98, 62)), HSV)
        self.assertEqual(boxes, [(30.0, 20.0, 40.0, 50.0)])

    def test_saturated_orange_robot_is_not_a_handle(self):
        self.assertEqual(handle_boxes_color(image_with((230, 150, 10)), HSV), [])

    def test_grey_door_only(self):
        self.assertEqual(handle_boxes_color(image_with((90, 90, 90)), HSV), [])

    def test_tiny_speck_is_ignored(self):
        self.assertEqual(handle_boxes_color(image_with((110, 98, 62), box=(5, 5, 8, 8)), HSV), [])

    def test_null_range_is_an_explicit_error(self):
        with self.assertRaisesRegex(ValueError, "handle_color_hsv"):
            handle_boxes_color(image_with((110, 98, 62)), None)


class FindLandmarksToolTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)
        self.dir = Path(self._tmp.name)
        self.laser = write_map(self.dir, "m", grid(rails()))
        self.nav = write_map(self.dir, "m_nav", grid(rails() + [deck()]))
        self.base = self.dir / "base.yaml"
        self.base.write_text(yaml.safe_dump({"viewpoints": [{"x": 1.0, "y": 0.0, "yaw_deg": 90.0}]}),
                             encoding="utf-8")
        self.out = self.dir / "auto.yaml"
        self.png = self.dir / "auto.png"
        self.frames = self.dir / "kf"

    def run_tool(self, nav):
        return subprocess.run(
            [sys.executable, str(REPO / "tools" / "find_landmarks.py"), "--map", str(self.laser),
             "--nav-map", str(nav), "--keyframes", str(self.frames), "--base", str(self.base),
             "--out", str(self.out), "--overlay", str(self.png), "--handle", "color"],
            capture_output=True, text=True, encoding="utf-8", env={**__import__("os").environ, "PYTHONUTF8": "1"})

    def test_missing_nav_map_fails_without_output(self):
        result = self.run_tool(self.dir / "nope_nav.yaml")
        self.assertEqual(result.returncode, 1)
        self.assertIn("nope_nav.yaml", result.stderr)
        self.assertFalse(self.out.exists())

    def test_home_and_bridge_written_door_reported_missing(self):
        KeyframeStore(self.frames).save_home(Pose2D(1.5, 1.65, math.pi))
        result = self.run_tool(self.nav)
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertIn("door_front", result.stderr)
        doc = yaml.safe_load(self.out.read_text(encoding="utf-8"))
        self.assertEqual(doc["home"], {"x": 1.5, "y": 1.65, "yaw_deg": 180.0})
        self.assertEqual(doc["sources"], {"home": "auto", "bridge_end_a": "auto", "bridge_end_b": "auto"})
        ys = sorted([doc["bridge_end_a"]["y"], doc["bridge_end_b"]["y"]])
        self.assertAlmostEqual(ys[0], -1.45, delta=0.1)
        self.assertAlmostEqual(ys[1], 1.45, delta=0.1)
        self.assertNotIn("door_front", doc)
        self.assertTrue(self.png.is_file())

    def test_no_keyframe_folder_lists_home_missing_but_keeps_bridge(self):
        result = self.run_tool(self.nav)
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertIn("home", result.stderr)
        self.assertIn("bridge_end_a", yaml.safe_load(self.out.read_text(encoding="utf-8")))


if __name__ == "__main__":
    unittest.main()
