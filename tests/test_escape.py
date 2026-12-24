"""common.escape.ReverseEscape（S22）：車框用 robot_geometry.yaml 的模擬值。"""
import json
import unittest
from pathlib import Path

import numpy as np

from common.escape import ReverseEscape

STUCK = Path(__file__).parent / "data" / "s22_stuck_scan.json"


def recorded() -> np.ndarray:
    return np.array(json.loads(STUCK.read_text(encoding="utf-8"))["points"])


def wall(y_at_0: float, angle_deg: float) -> np.ndarray:
    """左側的直牆：y = y_at_0 + tan(angle) * x。"""
    x = np.arange(-0.7, 0.4, 0.01)
    return np.c_[x, y_at_0 + np.tan(np.radians(angle_deg)) * x]


def make() -> ReverseEscape:
    return ReverseEscape(0.194, 0.194, 0.163)


class PlanTest(unittest.TestCase):
    def test_recorded_stuck_scan_allows_reverse(self):
        self.assertGreaterEqual(make().plan(recorded()), 0.15)

    def test_wall_opening_behind_allows_reverse(self):
        self.assertAlmostEqual(make().plan(wall(0.17, -15)), 0.30)

    def test_obstacle_behind_blocks(self):
        points = np.vstack([wall(0.17, -15), [[-0.30, 0.0]]])
        self.assertEqual(make().plan(points), 0.0)

    def test_parallel_walls_give_no_gain(self):
        points = np.vstack([wall(0.17, 0), wall(-0.17, 0)])
        self.assertEqual(make().plan(points), 0.0)

    def test_wall_closing_behind_blocks(self):
        self.assertEqual(make().plan(wall(0.17, 15)), 0.0)

    def test_open_space_is_not_stuck(self):
        ahead = np.c_[np.full(50, 0.7), np.linspace(-0.5, 0.5, 50)]     # 只有前方有牆，沒有貼到
        self.assertEqual(make().plan(ahead), 0.0)

    def test_side_protrusion_within_noise_blocks(self):
        points = np.vstack([wall(0.17, -15), [[-0.30, -0.19]]])         # 車身外 2.7 cm
        self.assertEqual(make().plan(points), 0.0)

    def test_obstacle_just_beyond_stop_distance_limits_reverse(self):
        points = np.vstack([wall(0.17, -15), [[-0.57, 0.0]]])           # 車尾後 37.6 cm
        self.assertLessEqual(make().plan(points), 0.29)

    def test_no_points_means_no_motion(self):
        self.assertEqual(make().plan(np.empty((0, 2))), 0.0)


class StepTest(unittest.TestCase):
    def setUp(self):
        self.escape = make()
        self.points = wall(0.17, -15)
        self.escape.start(0.20, 1.0, 2.0, 100.0, points=self.points)

    def test_commands_straight_reverse(self):
        command = self.escape.step(self.points, 1.0, 2.0, 100.1)
        self.assertEqual((command.v_mps, command.w_radps), (-0.10, 0.0))

    def test_stops_after_distance(self):
        self.assertIsNone(self.escape.step(self.points, 0.79, 2.0, 102.0))

    def test_stops_when_rear_blocked(self):
        blocked = np.vstack([self.points, [[-0.22, 0.0]]])
        self.assertIsNone(self.escape.step(blocked, 0.95, 2.0, 100.5))

    def test_stops_when_stalled(self):
        self.assertIsNotNone(self.escape.step(self.points, 1.0, 2.0, 101.4))
        self.assertIsNone(self.escape.step(self.points, 1.0, 2.0, 101.6))

    def test_times_out_when_too_slow(self):
        for i in range(1, 40):                                          # 每秒只走 2 cm
            self.assertIsNotNone(self.escape.step(self.points, 1.0 - 0.002 * i, 2.0, 100.0 + 0.1 * i))
        self.assertIsNone(self.escape.step(self.points, 0.90, 2.0, 104.1))

    def test_stops_when_yaw_drifts(self):
        self.assertIsNone(self.escape.step(self.points, 0.95, 2.0, 100.5, yaw=np.radians(12)))

    def test_stops_when_side_closes_in(self):
        closer = np.vstack([self.points, [[0.0, -0.07]]])               # 側邊比起步時多侵入約 5 cm
        self.assertIsNone(self.escape.step(closer, 0.95, 2.0, 100.5))


if __name__ == "__main__":
    unittest.main()
