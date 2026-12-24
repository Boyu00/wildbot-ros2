"""common.escape.TurnEscape（N01）：轉不開時一段一段「先轉、再直走」離開；車框用實車值。

n01_run2_stuck_points.json 是實車第二趟建圖卡死當下的雷射點與局部 costmap 致命格（實錄，不是合成）。
"""
import json
import math
import unittest
from pathlib import Path

import numpy as np

from common.escape import TrailRetreat, TurnEscape

FRONT, REAR, HALF = 0.3475, 0.203, 0.173
RADIUS = math.hypot(FRONT, HALF)
DATA = json.loads((Path(__file__).parent / "data" / "n01_run2_stuck_points.json").read_text(encoding="utf-8"))
LASER, COSTMAP, TRAIL = (np.array(DATA[k]) for k in ("laser", "costmap", "trail"))
RECORDED = np.vstack([LASER, COSTMAP])


def make() -> TurnEscape:
    return TurnEscape(FRONT, REAR, HALF)


def local(world, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return (np.asarray(world, dtype=float) - (x, y)) @ np.array([[c, -s], [s, c]])


def inside(points, shrink=0.0) -> bool:
    """獨立於受測程式的碰撞判定：有點落在車框（每側內縮 shrink）內。"""
    x, y = np.asarray(points).T
    return bool(((x > -REAR + shrink) & (x < FRONT - shrink) & (np.abs(y) < HALF - shrink)).any())


def drive(escape, world, pose=(0.0, 0.0, 0.0), seconds=60.0, dt=0.1):
    """單輪車模型照 step() 走；途中任何一刻車框壓到點就失敗。"""
    x, y, yaw = pose
    t = 0.0
    while t < seconds:
        points = local(world, x, y, yaw)
        assert not inside(points), f"t={t:.1f} 撞到"
        command = escape.step(points, x, y, yaw, t)
        if command is None:
            return x, y, yaw
        yaw += command.w_radps * dt
        x += command.v_mps * math.cos(yaw) * dt
        y += command.v_mps * math.sin(yaw) * dt
        t += dt
    raise AssertionError("沒有結束")


def run8_scene() -> np.ndarray:
    """第八趟的幾何：車在原點轉了 +82° 之後，角錐底座（只有深度看得到）擋住左前角，車尾 0.12 m 後是牆。"""
    cone = np.array([[0.33, 0.20], [0.33, 0.225], [0.355, 0.20], [0.355, 0.225]])
    wall = np.c_[np.full(81, -0.323), np.linspace(-1.0, 1.0, 81)]
    return np.vstack([cone, wall])


class RecordedStuckTest(unittest.TestCase):
    def test_laser_only_judgement_misses_the_trap(self):
        """記錄病因：同一刻舊判斷（只看雷射）說沒被夾住，而車其實轉不開。"""
        old = TrailRetreat(FRONT, REAR, HALF)
        for i in range(40):
            old.record(-0.05 * i, 0.0, 0.0)
        self.assertEqual(old.plan(LASER, 0.0, 0.0, 0.0), 0.0)
        self.assertFalse(make().can_rotate(RECORDED))

    def test_finds_a_way_out_and_ends_where_car_can_rotate(self):
        escape, pose, segments = make(), (0.0, 0.0, 0.0), 0
        while not escape.can_rotate(local(RECORDED, *pose)):
            plan = escape.plan(local(RECORDED, *pose), local(TRAIL, *pose))
            self.assertIsNotNone(plan, f"第 {segments + 1} 段沒有出路")
            escape.start(*plan, *pose, 0.0)
            pose = drive(escape, RECORDED, pose)
            self.assertEqual(escape.end_reason, "arrived")
            segments += 1
            self.assertLessEqual(segments, 4)

    def test_no_trail_and_no_nearby_exit_means_no_plan(self):
        self.assertIsNone(make().plan(RECORDED))


class PlanTest(unittest.TestCase):
    def test_depth_only_cone_and_wall_behind(self):
        world, escape = run8_scene(), make()
        plan = escape.plan(world)
        self.assertIsNotNone(plan)
        escape.start(*plan, 0.0, 0.0, 0.0, 0.0)
        end = drive(escape, world)
        self.assertGreaterEqual(np.hypot(*local(world, *end).T).min(), RADIUS)

    def test_open_space_needs_no_escape(self):
        points = np.array([[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0]])
        self.assertTrue(make().can_rotate(points))
        self.assertIsNone(make().plan(points))

    def test_no_points_means_unknown(self):
        self.assertFalse(make().can_rotate(np.empty((0, 2))))
        self.assertIsNone(make().plan(np.empty((0, 2))))

    def test_boxed_in_on_all_sides_stays_put(self):
        a = np.linspace(-0.5, 0.5, 101)
        box = np.vstack([np.c_[a, np.full(101, 0.20)], np.c_[a, np.full(101, -0.20)],
                         np.c_[np.full(101, 0.37), a], np.c_[np.full(101, -0.23), a]])
        self.assertIsNone(make().plan(box))


class FreeTurnTest(unittest.TestCase):
    def test_keeps_requested_direction_when_free(self):
        points = np.array([[1.0, 0.0]])
        self.assertAlmostEqual(make().free_turn(points, 1.4), 1.4)

    def test_goes_the_other_way_when_blocked(self):
        cone = np.array([[0.25, 0.25]])                    # 左前 45°：左轉途中車頭會掃到
        self.assertAlmostEqual(make().free_turn(cone, 1.75), 1.75 - math.tau)

    def test_none_when_both_ways_are_blocked(self):
        points = np.array([[0.25, 0.25], [0.18, -0.31]])
        self.assertIsNone(make().free_turn(points, 1.75))

    def test_no_data_means_no_turn(self):
        self.assertIsNone(make().free_turn(np.empty((0, 2)), 1.4))


class StepTest(unittest.TestCase):
    def test_new_obstacle_behind_stops_reverse(self):
        escape = make()
        escape.start(0.0, -0.4, 0.0, 0.0, 0.0, 0.0)
        far = np.array([[1.0, 0.0]])
        self.assertLess(escape.step(far, 0.0, 0.0, 0.0, 0.1).v_mps, 0.0)
        self.assertIsNone(escape.step(np.array([[-0.23, 0.0]]), 0.0, 0.0, 0.0, 0.2))
        self.assertEqual(escape.end_reason, "blocked")

    def test_new_obstacle_ahead_stops_forward(self):
        escape = make()
        escape.start(0.0, 0.4, 0.0, 0.0, 0.0, 0.0)
        self.assertGreater(escape.step(np.array([[1.0, 0.0]]), 0.0, 0.0, 0.0, 0.1).v_mps, 0.0)
        self.assertIsNone(escape.step(np.array([[0.38, 0.0]]), 0.0, 0.0, 0.0, 0.2))
        self.assertEqual(escape.end_reason, "blocked")

    def test_new_obstacle_in_sweep_stops_turn(self):
        escape = make()
        escape.start(1.5, 0.3, 0.0, 0.0, 0.0, 0.0)
        far = np.array([[1.0, 0.0]])
        command = escape.step(far, 0.0, 0.0, 0.0, 0.1)
        self.assertEqual(command.v_mps, 0.0)
        self.assertGreater(command.w_radps, 0.0)
        self.assertIsNone(escape.step(np.array([[0.33, 0.185]]), 0.0, 0.0, 0.0, 0.2))
        self.assertEqual(escape.end_reason, "blocked")

    def test_turn_over_pi_goes_the_long_way(self):
        escape = make()
        escape.start(-4.0, 0.2, 0.0, 0.0, 3.0, 0.0)
        far, yaw, t, turned = np.array([[2.0, 0.0]]), 3.0, 0.0, 0.0
        while (command := escape.step(far, 0.0, 0.0, yaw, t)) is not None and command.w_radps != 0.0:
            self.assertLess(command.w_radps, 0.0)
            turned += command.w_radps * 0.1
            yaw, t = math.remainder(yaw + command.w_radps * 0.1, math.tau), t + 0.1
        self.assertAlmostEqual(turned, -4.0, delta=0.15)

    def test_stalled_wheels_give_up(self):
        escape = make()
        escape.start(0.0, 0.4, 0.0, 0.0, 0.0, 0.0)
        far = np.array([[1.0, 0.0]])
        self.assertIsNotNone(escape.step(far, 0.0, 0.0, 0.0, 0.1))
        self.assertIsNone(escape.step(far, 0.0, 0.0, 0.0, 2.0))
        self.assertEqual(escape.end_reason, "stalled")


if __name__ == "__main__":
    unittest.main()
