"""common.escape.TrailRetreat（S22）：停在轉不開的地方時沿開進來的軌跡倒出去；車框用實車值。"""
import math
import unittest

import numpy as np

from common.escape import TrailRetreat


def make() -> TrailRetreat:
    return TrailRetreat(0.373, 0.203, 0.173)


def slot() -> np.ndarray:
    """世界座標：x∈[1.0, 2.0] 是寬 0.46 m 的死巷（轉不開，外接半徑 0.41），x<1.0 是空地。"""
    x = np.arange(1.0, 2.0, 0.02)
    return np.vstack([np.c_[x, np.full(len(x), 0.23)], np.c_[x, np.full(len(x), -0.23)],
                      np.c_[np.full(23, 2.0), np.linspace(-0.23, 0.23, 23)]])


def local(world: np.ndarray, x: float, y: float, yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return (world - (x, y)) @ np.array([[c, -s], [s, c]])


def arc_drive(retreat: TrailRetreat) -> tuple[float, float, float]:
    """沿半徑 1 m 的弧線開進去並記錄，回傳終點姿態。"""
    pose = (0.0, 0.0, 0.0)
    for i in range(61):
        a = i * 0.01
        pose = (math.sin(a), 1.0 - math.cos(a), a)
        retreat.record(*pose)
    return pose


def run(retreat, world, pose, seconds=40.0):
    """單輪車模型照 step() 的指令走，回傳終點姿態與走過的點。"""
    x, y, yaw = pose
    path, t = [(x, y)], 0.0
    while t < seconds:
        command = retreat.step(local(world, x, y, yaw), x, y, yaw, t)
        if command is None:
            break
        yaw += command.w_radps * 0.1
        x += command.v_mps * math.cos(yaw) * 0.1
        y += command.v_mps * math.sin(yaw) * 0.1
        path.append((x, y))
        t += 0.1
    return (x, y, yaw), path


class CanRotateTest(unittest.TestCase):
    def test_slot_is_too_tight_and_open_space_is_not(self):
        self.assertFalse(make().can_rotate(local(slot(), 1.5, 0.0, 0.0)))
        self.assertTrue(make().can_rotate(local(slot(), 0.2, 0.0, 0.0)))

    def test_no_points_means_unknown(self):
        self.assertFalse(make().can_rotate(np.empty((0, 2))))


class PlanTest(unittest.TestCase):
    def drive_in(self, retreat, end=1.6):
        for x in np.arange(0.0, end + 1e-9, 0.02):
            retreat.record(float(x), 0.0, 0.0)

    def test_retreats_to_first_place_with_room(self):
        retreat = make()
        self.drive_in(retreat)
        distance = retreat.plan(local(slot(), 1.6, 0.0, 0.0), 1.6, 0.0, 0.0)
        self.assertGreater(distance, 0.9)     # 出口 x=1.0，再留 0.41＋0.10 的圓
        self.assertLess(distance, 1.4)

    def test_no_retreat_where_car_can_rotate(self):
        retreat = make()
        self.drive_in(retreat, 0.3)
        self.assertEqual(retreat.plan(local(slot(), 0.3, 0.0, 0.0), 0.3, 0.0, 0.0), 0.0)

    def test_no_trail_means_no_motion(self):
        self.assertEqual(make().plan(local(slot(), 1.6, 0.0, 0.0), 1.6, 0.0, 0.0), 0.0)

    def test_one_wall_beside_the_car_is_not_a_trap(self):
        retreat = make()
        self.drive_in(retreat, 0.3)
        wall = np.c_[np.arange(-0.5, 0.8, 0.02), np.full(65, 0.23)]
        self.assertEqual(retreat.plan(local(wall, 0.3, 0.0, 0.0), 0.3, 0.0, 0.0), 0.0)

    def test_stale_trail_far_away_is_ignored(self):
        retreat = make()
        self.drive_in(retreat, 0.3)
        points = local(slot(), 1.6, 0.0, 0.0)
        self.assertEqual(retreat.plan(points, 5.0, 0.0, 0.0), 0.0)

    def test_back_and_forth_is_not_replayed(self):
        retreat = make()
        for x in [*np.arange(0.0, 1.6, 0.02), *np.arange(1.6, 1.3, -0.02), *np.arange(1.3, 1.6, 0.02)]:
            retreat.record(float(x), 0.0, 0.0)
        self.assertLess(retreat.plan(local(slot(), 1.6, 0.0, 0.0), 1.6, 0.0, 0.0), 1.4)


class PathTest(unittest.TestCase):
    def test_path_is_newest_first_in_base_frame(self):
        retreat = make()
        self.assertEqual(retreat.path(0.0, 0.0, 0.0).shape, (0, 2))
        for x in (0.0, 0.1, 0.2):
            retreat.record(x, 0.0, 0.0)
        np.testing.assert_allclose(retreat.path(0.2, 0.0, math.pi / 2), [[0, 0], [0, 0.1], [0, 0.2]], atol=1e-9)


class StepTest(unittest.TestCase):
    def test_follows_straight_trail_out(self):
        retreat = make()
        for x in np.arange(0.0, 1.61, 0.02):
            retreat.record(float(x), 0.0, 0.0)
        world = slot()
        retreat.plan(local(world, 1.6, 0.0, 0.0), 1.6, 0.0, 0.0)
        retreat.start(1.6, 0.0, 0.0, 0.0)
        (x, y, _), _ = run(retreat, world, (1.6, 0.0, 0.0))
        self.assertLess(x, 0.65)
        self.assertLess(abs(y), 0.02)
        self.assertTrue(retreat.can_rotate(local(world, x, y, 0.0)))

    def test_follows_curved_trail_back(self):
        retreat = make()
        pose = arc_drive(retreat)
        wall = np.c_[np.full(5, pose[0] + 0.35 * math.cos(pose[2])),
                     np.linspace(-0.02, 0.02, 5) + pose[1] + 0.35 * math.sin(pose[2])]
        retreat.plan(local(wall, *pose), *pose)
        retreat.start(*pose, 0.0)
        _, path = run(retreat, wall, pose)
        self.assertGreater(len(path), 10)
        off = max(abs(math.hypot(x, y - 1.0) - 1.0) for x, y in path)
        self.assertLess(off, 0.03)

    def test_stops_for_obstacle_behind(self):
        retreat = make()
        for x in np.arange(0.0, 1.61, 0.02):
            retreat.record(float(x), 0.0, 0.0)
        retreat.plan(local(slot(), 1.6, 0.0, 0.0), 1.6, 0.0, 0.0)
        retreat.start(1.6, 0.0, 0.0, 0.0)
        points = np.vstack([local(slot(), 1.6, 0.0, 0.0), [[-0.23, 0.0]]])
        self.assertIsNone(retreat.step(points, 1.6, 0.0, 0.0, 0.1))
        self.assertEqual(retreat.end_reason, "rear_blocked")

    def test_stops_when_stalled(self):
        retreat = make()
        for x in np.arange(0.0, 1.61, 0.02):
            retreat.record(float(x), 0.0, 0.0)
        points = local(slot(), 1.6, 0.0, 0.0)
        retreat.plan(points, 1.6, 0.0, 0.0)
        retreat.start(1.6, 0.0, 0.0, 0.0)
        self.assertIsNotNone(retreat.step(points, 1.6, 0.0, 0.0, 0.1))
        self.assertEqual(retreat.end_reason, "")             # 倒退中沒有結束原因
        self.assertIsNone(retreat.step(points, 1.6, 0.0, 0.0, 2.0))
        self.assertEqual(retreat.end_reason, "stalled")

    def test_end_reason_arrived_and_timeout(self):
        retreat = make()
        for x in np.arange(0.0, 1.61, 0.02):
            retreat.record(float(x), 0.0, 0.0)
        world = slot()
        retreat.plan(local(world, 1.6, 0.0, 0.0), 1.6, 0.0, 0.0)
        retreat.start(1.6, 0.0, 0.0, 0.0)
        run(retreat, world, (1.6, 0.0, 0.0))
        self.assertEqual(retreat.end_reason, "arrived")
        # 負對照：逾時（車不動、時間又超過期限）要回報 timeout，不是 arrived
        for x in np.arange(0.0, 1.61, 0.02):
            retreat.record(float(x), 0.0, 0.0)
        retreat.plan(local(world, 1.6, 0.0, 0.0), 1.6, 0.0, 0.0)
        retreat.start(1.6, 0.0, 0.0, 0.0)
        self.assertIsNone(retreat.step(local(world, 1.6, 0.0, 0.0), 1.6, 0.0, 0.0, 1000.0))
        self.assertEqual(retreat.end_reason, "timeout")


if __name__ == "__main__":
    unittest.main()
