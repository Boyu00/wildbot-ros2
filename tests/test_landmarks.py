"""common/landmarks.py（S19）。不需要 ROS。"""
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from common.coverage import Grid  # noqa: E402
from common.geometry import PinholeCamera  # noqa: E402
from common.landmarks import (Keyframe, KeyframeStore, LandmarkError, LandmarkFinder,  # noqa: E402
                              LandmarkParams)
from common.types import Pose2D as P  # noqa: E402


def config() -> dict:
    return yaml.safe_load((REPO / "configs" / "landmarks.yaml").read_text(encoding="utf-8"))


class ParamsTest(unittest.TestCase):
    def test_from_dict_converts_degrees(self):
        p = LandmarkParams.from_dict(config())
        self.assertAlmostEqual(p.rail_max_angle_rad, math.radians(10))
        self.assertAlmostEqual(p.keyframe_step_rad, math.radians(20))

    def test_from_dict_names_the_missing_key(self):
        doc = config()
        del doc["clearance_m"]
        with self.assertRaisesRegex(LandmarkError, "clearance_m"):
            LandmarkParams.from_dict(doc)


class KeyframeStoreTest(unittest.TestCase):
    def test_should_record(self):
        s = KeyframeStore.should_record
        self.assertTrue(s(None, P(0, 0, 0), 0.25, 0.35))
        self.assertFalse(s(P(0, 0, 0), P(0.2, 0, 0.1), 0.25, 0.35))
        self.assertTrue(s(P(0, 0, 0), P(0.3, 0, 0), 0.25, 0.35))
        self.assertTrue(s(P(0, 0, 0), P(0, 0, 0.4), 0.25, 0.35))
        # 跨 ±π 時實際只轉 0.18 rad，不能當成轉了 6.1 rad
        self.assertFalse(s(P(0, 0, 3.05), P(0, 0, -3.05), 0.25, 0.35))

    def test_roundtrip_keeps_order_and_content(self):
        transform = np.arange(16, dtype=float).reshape(4, 4)
        frames = [Keyframe(stamp_s=10.0 + i, jpeg=bytes([0xFF, 0xD8, i, 0]), depth_mm=np.full((3, 4), 500 + i, np.uint16),
                           map_from_camera=transform + i, camera=PinholeCamera(600.0, 601.0, 320.0, 240.0))
                  for i in range(12)]
        with tempfile.TemporaryDirectory() as tmp:
            store = KeyframeStore(Path(tmp) / "kf")
            store.save_home(P(1.5, 1.65, math.pi))
            for frame in frames:
                store.save(frame)
            again = KeyframeStore(Path(tmp) / "kf")
            self.assertEqual(again.load_home(), P(1.5, 1.65, math.pi))
            loaded = again.load()
        self.assertEqual([f.stamp_s for f in loaded], [f.stamp_s for f in frames])
        self.assertEqual([f.jpeg for f in loaded], [f.jpeg for f in frames])
        self.assertEqual(loaded[3].depth_mm.dtype, np.uint16)
        np.testing.assert_array_equal(loaded[3].depth_mm, frames[3].depth_mm)
        np.testing.assert_array_equal(loaded[3].map_from_camera, frames[3].map_from_camera)
        self.assertEqual(loaded[3].camera, frames[3].camera)

    def test_new_store_in_used_folder_does_not_overwrite(self):
        frame = Keyframe(1.0, b"a", np.zeros((1, 1), np.uint16), np.eye(4), PinholeCamera(1, 1, 0, 0))
        with tempfile.TemporaryDirectory() as tmp:
            KeyframeStore(tmp).save(frame)
            KeyframeStore(tmp).save(frame)
            self.assertEqual(len(KeyframeStore(tmp).load()), 2)

    def test_missing_home_is_an_explicit_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(LandmarkError, "home.json"):
                KeyframeStore(tmp).load_home()


RES = 0.05


def grid(rects, origin=(-2.5, -2.5), size_m=5.0, walls=True) -> Grid:
    """rects：(x0, x1, y0, y1)，把格心落在矩形內的格子設成占據。"""
    n = round(size_m / RES)
    data = np.zeros((n, n), np.int16)
    xs = origin[0] + (np.arange(n) + 0.5) * RES
    ys = origin[1] + (np.arange(n) + 0.5) * RES
    X, Y = np.meshgrid(xs, ys)
    for x0, x1, y0, y1 in rects:
        data[(X >= x0 - 1e-9) & (X <= x1 + 1e-9) & (Y >= y0 - 1e-9) & (Y <= y1 + 1e-9)] = 100
    if walls:      # 外牆固定在世界座標 ±2.4
        edge = (np.maximum(np.abs(X), np.abs(Y)) >= 2.35) & (np.maximum(np.abs(X), np.abs(Y)) <= 2.45)
        data[edge] = 100
    return Grid(data, RES, origin[0], origin[1])


def rails(x=0.0, half=0.4, y=0.5):
    return [(x - half - 0.03, x - half + 0.03, -y, y), (x + half - 0.03, x + half + 0.03, -y, y)]


def deck(x=0.0, half=0.4, y0=-1.0, y1=1.0):
    return (x - half, x + half, y0, y1)


class FindBridgeTest(unittest.TestCase):
    def setUp(self):
        self.finder = LandmarkFinder(LandmarkParams.from_dict(config()))

    def check_found(self, bridge):
        ys = sorted([bridge.end_a.y, bridge.end_b.y])
        self.assertAlmostEqual(ys[0], -1.45, delta=0.1)       # 已含 clearance_m
        self.assertAlmostEqual(ys[1], 1.45, delta=0.1)
        self.assertAlmostEqual(bridge.end_a.x, 0.0, delta=0.05)
        self.assertAlmostEqual(bridge.end_b.x, 0.0, delta=0.05)
        heading = math.atan2(bridge.end_b.y - bridge.end_a.y, bridge.end_b.x - bridge.end_a.x)
        for yaw in (bridge.end_a.yaw, bridge.end_b.yaw):
            self.assertAlmostEqual(math.remainder(yaw - heading, math.tau), 0.0, delta=0.05)
        self.assertAlmostEqual(bridge.length_m, 2.0, delta=0.1)
        self.assertAlmostEqual(bridge.width_m, 0.8, delta=0.1)

    def test_bridge_found(self):
        self.check_found(self.finder.find_bridge(grid(rails()), grid(rails() + [deck()])))

    def test_nav_map_with_other_origin(self):
        nav = grid(rails() + [deck()], origin=(-3.0, -3.0), size_m=6.0)
        self.check_found(self.finder.find_bridge(grid(rails()), nav))

    def test_only_walls(self):
        with self.assertRaises(LandmarkError):
            self.finder.find_bridge(grid(rails()), grid(rails()))

    def test_low_block_without_rails(self):
        with self.assertRaises(LandmarkError):
            self.finder.find_bridge(grid([]), grid([deck()]))

    def test_half_bridge(self):
        with self.assertRaisesRegex(LandmarkError, "長度"):
            self.finder.find_bridge(grid(rails()), grid(rails() + [deck(y0=-0.5, y1=0.8)]))

    def test_one_rail_only(self):
        with self.assertRaises(LandmarkError):
            self.finder.find_bridge(grid(rails()[:1]), grid(rails()[:1] + [deck()]))

    def test_rails_without_low_deck_between(self):
        # 兩道平行牆，旁邊有低矮物但中間是空的
        with self.assertRaises(LandmarkError):
            self.finder.find_bridge(grid(rails()), grid(rails() + [(-1.2, -0.45, -1.0, 1.0)]))

    def test_free_deck_with_ramps_at_both_ends(self):
        # 實車 2026-12-17：橋面可走（兩護欄之間是空的），只有兩端坡道在 _nav 是低矮障礙
        ramps = [(-0.35, 0.35, -1.0, -0.55), (-0.35, 0.35, 0.55, 1.0)]
        self.check_found(self.finder.find_bridge(grid(rails()), grid(rails() + ramps)))

    def test_free_deck_with_one_ramp_only(self):
        with self.assertRaisesRegex(LandmarkError, "坡道|低矮障礙"):
            self.finder.find_bridge(grid(rails()), grid(rails() + [(-0.35, 0.35, 0.55, 1.0)]))

    def test_params_without_deck_keys_use_defaults(self):
        doc = config()
        del doc["deck_free_ramp_max_m"], doc["deck_free_min_cells"]
        self.assertEqual(LandmarkParams.from_dict(doc).deck_free_min_cells, 3)

    def test_two_bridges_are_ambiguous(self):
        two = rails(x=-1.2) + rails(x=1.2)
        with self.assertRaisesRegex(LandmarkError, "2 組"):
            self.finder.find_bridge(grid(two), grid(two + [deck(x=-1.2), deck(x=1.2)]))


WALL = [(-2.025, -1.975, -1.0, 1.0)]


def viewers(n=3, at=(-1.0, -0.2)):
    return np.tile(np.array(at), (n, 1))


class FindDoorTest(unittest.TestCase):
    def setUp(self):
        self.finder = LandmarkFinder(LandmarkParams.from_dict(config()))
        self.laser = grid(WALL, walls=False)

    def test_door_front(self):
        pts = np.array([[-1.95, -0.20], [-1.95, -0.21], [-1.94, -0.19]])
        g = self.finder.find_door_front(self.laser, pts, viewers())
        self.assertAlmostEqual(g.x, -1.4, delta=0.07)
        self.assertAlmostEqual(g.y, -0.2, delta=0.07)
        self.assertAlmostEqual(math.remainder(g.yaw - math.pi, math.tau), 0.0, delta=0.1)

    def test_faces_the_side_the_camera_was_on(self):
        # 同一面牆，相機在牆的另一側：前點要跑到另一側，朝向相反
        pts = np.array([[-2.05, -0.20], [-2.05, -0.21], [-2.04, -0.19]])
        g = self.finder.find_door_front(self.laser, pts, viewers(at=(-3.0, -0.2)))
        self.assertAlmostEqual(g.x, -2.6, delta=0.07)
        self.assertAlmostEqual(g.yaw, 0.0, delta=0.1)

    def test_too_few_hits(self):
        with self.assertRaisesRegex(LandmarkError, "2"):
            self.finder.find_door_front(self.laser, np.array([[-1.95, -0.2], [-1.95, -0.21]]), viewers(2))

    def test_no_points(self):
        with self.assertRaises(LandmarkError):
            self.finder.find_door_front(self.laser, np.zeros((0, 2)), np.zeros((0, 2)))

    def test_wall_outside_search_radius(self):
        pts = np.array([[-1.0, -0.2], [-1.0, -0.21], [-1.01, -0.19]])
        with self.assertRaisesRegex(LandmarkError, "牆"):
            self.finder.find_door_front(self.laser, pts, viewers())

    def test_two_clusters_are_ambiguous(self):
        pts = np.array([[-1.95, -0.2], [-1.95, -0.21], [-1.94, -0.19], [-1.95, 0.8], [-1.95, 0.81], [-1.94, 0.79]])
        with self.assertRaisesRegex(LandmarkError, "2 群"):
            self.finder.find_door_front(self.laser, pts, viewers(6))

    def test_points_beside_a_short_rail_are_not_a_door(self):
        # 橋的護欄（1 m）旁的金色物體不是門把；牆要夠長
        laser = grid([(-0.03, 0.03, -0.5, 0.5)], walls=False)
        pts = np.array([[0.1, -0.2], [0.1, -0.21], [0.11, -0.19]])
        with self.assertRaisesRegex(LandmarkError, "牆"):
            self.finder.find_door_front(laser, pts, viewers(3, at=(0.8, -0.2)))

    def test_door_found_among_decoys_away_from_the_wall(self):
        door = [[-1.95, -0.20], [-1.95, -0.21], [-1.94, -0.19]]
        decoys = [[-0.9, 1.0], [-0.9, 1.01], [-0.91, 0.99], [-0.9, 1.02]]    # 離牆 1 m 以上、點數還比較多
        g = self.finder.find_door_front(self.laser, np.array(door + decoys), viewers(7))
        self.assertAlmostEqual(g.y, -0.2, delta=0.07)

    def test_stray_points_do_not_move_the_door(self):
        pts = np.array([[-1.95, -0.20], [-1.95, -0.21], [-1.94, -0.19], [0.5, 1.5], [1.2, -1.0]])
        g = self.finder.find_door_front(self.laser, pts, viewers(5))
        self.assertAlmostEqual(g.y, -0.2, delta=0.07)


class ComposeTest(unittest.TestCase):
    def test_auto_overrides_and_manual_is_marked(self):
        view = {"x": 1.0, "y": 0.0, "yaw_deg": 90.0}
        base = {"home": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0},
                "door_front": {"x": -1.0, "y": 0.0, "yaw_deg": 180.0}, "viewpoints": [view]}
        doc, missing = LandmarkFinder.compose_waypoints(
            base, {"home": P(1, 2, math.pi), "door_front": None, "bridge_end_a": None})
        self.assertEqual(doc["home"], {"x": 1.0, "y": 2.0, "yaw_deg": 180.0})
        self.assertEqual(doc["door_front"], base["door_front"])
        self.assertNotIn("bridge_end_a", doc)
        self.assertEqual(doc["viewpoints"], [view])
        self.assertEqual(doc["sources"], {"home": "auto", "door_front": "manual"})
        self.assertEqual(sorted(missing), ["bridge_end_a", "door_front"])
        self.assertNotIn("sources", base)


if __name__ == "__main__":
    unittest.main()
