"""DepthMemory：深度看到足夠多次的格子才記住（D17）。"""
import unittest

import numpy as np

from common.coverage import Grid
from common.obstacles import DepthMemory


def points(*xy):
    return np.array(xy, dtype=float).reshape(-1, 2)


class DepthMemoryTest(unittest.TestCase):
    def setUp(self):
        self.memory = DepthMemory(resolution_m=0.05, min_hits=3, min_interval_s=0.5)

    def test_cell_seen_three_times_is_confirmed_at_cell_centre(self):
        for stamp in (0.0, 1.0, 2.0):
            self.memory.add(points((1.01, -0.49)), stamp)
        np.testing.assert_allclose(self.memory.confirmed(), [[1.025, -0.475]])

    def test_cell_seen_twice_is_not_confirmed(self):
        for stamp in (0.0, 1.0):
            self.memory.add(points((1.01, -0.49)), stamp)
        self.assertEqual(self.memory.confirmed().shape, (0, 2))

    def test_many_points_in_one_frame_count_once(self):
        self.memory.add(points(*[(1.01, -0.49)] * 100), 0.0)
        self.assertEqual(len(self.memory.confirmed()), 0)

    def test_frames_closer_than_min_interval_count_once(self):
        for stamp in (0.0, 0.1, 0.2, 0.3, 0.4):
            self.memory.add(points((1.01, -0.49)), stamp)
        self.assertEqual(len(self.memory.confirmed()), 0)

    def test_different_cells_are_counted_separately(self):
        self.memory.add(points((0.01, 0.01)), 0.0)
        self.memory.add(points((0.06, 0.01)), 1.0)
        self.memory.add(points((0.11, 0.01)), 2.0)
        self.assertEqual(len(self.memory.confirmed()), 0)

    def test_confirmed_cell_stays_after_it_is_no_longer_seen(self):
        for stamp in (0.0, 1.0, 2.0):
            self.memory.add(points((1.01, -0.49)), stamp)
        self.memory.add(points(), 100.0)
        self.assertEqual(len(self.memory.confirmed()), 1)

    def test_merge_marks_confirmed_cells_on_a_copy_of_the_map(self):
        grid = Grid(np.array([[0, -1, 0], [0, 0, 100]], dtype=np.int8), 0.05, -0.05, 0.0)
        for stamp in (0.0, 1.0, 2.0):
            self.memory.add(points((0.01, 0.01), (5.0, 5.0)), stamp)   # 第二點在地圖外
        merged = self.memory.merge(grid)
        np.testing.assert_array_equal(merged.data, [[0, 100, 0], [0, 0, 100]])
        np.testing.assert_array_equal(grid.data, [[0, -1, 0], [0, 0, 100]])
        self.assertEqual((merged.resolution_m, merged.origin_x_m, merged.origin_y_m), (0.05, -0.05, 0.0))


class DepthMemoryViewpointTest(unittest.TestCase):
    """D41：靜止的車重複看到同一個假訊號不算數；從不同位置也看到才確認。"""

    def setUp(self):
        self.memory = DepthMemory(resolution_m=0.05, min_hits=3, min_interval_s=0.5, min_move_m=0.08, min_turn_rad=0.15)
        self.cell = points((1.01, -0.49))

    def test_static_robot_never_confirms(self):
        for k in range(20):                                          # 靜止 10 s、每 0.5 s 一次都看到
            self.memory.add(self.cell, 0.5 * k, (0.0, 0.0, 0.0))
        self.assertEqual(len(self.memory.confirmed()), 0)

    def test_moving_robot_confirms(self):
        for k in range(3):
            self.memory.add(self.cell, 0.6 * k, (0.1 * k, 0.0, 0.0))     # 每次前進 0.1 m
        self.assertEqual(len(self.memory.confirmed()), 1)

    def test_turning_in_place_confirms(self):
        for k in range(3):
            self.memory.add(self.cell, 0.6 * k, (0.0, 0.0, 0.2 * k))     # 每次轉 0.2 rad
        self.assertEqual(len(self.memory.confirmed()), 1)

    def test_small_drift_below_thresholds_does_not_confirm(self):
        for k in range(3):
            self.memory.add(self.cell, 0.6 * k, (0.02 * k, 0.0, 0.03 * k))
        self.assertEqual(len(self.memory.confirmed()), 0)

    def test_without_pose_behaves_like_before(self):
        """負對照：沒給位姿時行為和舊版一樣（3 次就確認），所以只在節點給了位姿時才有新限制。"""
        for k in range(3):
            self.memory.add(self.cell, 0.6 * k)
        self.assertEqual(len(self.memory.confirmed()), 1)

    def test_disabled_thresholds_ignore_pose(self):
        plain = DepthMemory(resolution_m=0.05, min_hits=3, min_interval_s=0.5)
        for k in range(3):
            plain.add(self.cell, 0.6 * k, (0.0, 0.0, 0.0))
        self.assertEqual(len(plain.confirmed()), 1)


class DepthMemoryWindowTest(unittest.TestCase):
    """window()：給局部 costmap 取代式層的格網（D44）。"""

    def setUp(self):
        self.memory = DepthMemory(resolution_m=0.05, min_hits=3, min_interval_s=0.5)

    def _confirm(self, x, y):
        for stamp in (0.0, 1.0, 2.0):
            self.memory.add(points((x, y)), stamp)

    def test_confirmed_cell_is_100_and_everything_else_is_0(self):
        self._confirm(1.01, -0.49)
        grid = self.memory.window(1.0, -0.5, 1.0)
        self.assertEqual(grid.data.shape, (40, 40))
        self.assertEqual(int((grid.data == 100).sum()), 1)
        self.assertEqual(int((grid.data == 0).sum()), 40 * 40 - 1)
        row, col = np.argwhere(grid.data == 100)[0]
        np.testing.assert_allclose([grid.origin_x_m + (col + 0.5) * grid.resolution_m,
                                    grid.origin_y_m + (row + 0.5) * grid.resolution_m], [1.025, -0.475])

    def test_unconfirmed_cell_is_not_marked(self):
        self.memory.add(points((1.01, -0.49)), 0.0)
        self.assertEqual(int((self.memory.window(1.0, -0.5, 1.0).data == 100).sum()), 0)

    def test_cells_outside_the_window_are_left_out(self):
        self._confirm(5.0, 5.0)
        self.assertEqual(int((self.memory.window(0.0, 0.0, 1.0).data == 100).sum()), 0)

    def test_window_is_the_whole_memory_replaced_each_time_not_accumulated(self):
        """取代語意：記憶裡拿掉的格子下一次的視窗就沒有（負對照：累積型會留著）。"""
        self._confirm(0.5, 0.5)
        self.assertEqual(int((self.memory.window(0.0, 0.0, 1.0).data == 100).sum()), 1)
        self.memory._hits.clear()
        self.assertEqual(int((self.memory.window(0.0, 0.0, 1.0).data == 100).sum()), 0)

    def test_origin_is_aligned_to_the_resolution_so_cells_coincide_with_add(self):
        grid = self.memory.window(0.123, 0.456, 1.0)
        for value in (grid.origin_x_m, grid.origin_y_m):
            self.assertAlmostEqual(value / 0.05, round(value / 0.05), places=6)

    def test_empty_memory_gives_an_all_free_grid(self):
        grid = self.memory.window(0.0, 0.0, 0.5)
        self.assertEqual(grid.data.shape, (20, 20))
        self.assertEqual(int(grid.data.max()), 0)


class DepthMemoryClearTest(unittest.TestCase):
    """D43：被看穿的記憶格要清掉；被擋住、沒有資料、還看得到的不能清。相機在 (0,0,0.25) 朝 +x。"""

    ORIGIN = np.array([0.0, 0.0, 0.25])

    def setUp(self):
        self.memory = DepthMemory(resolution_m=0.05, min_hits=3, min_interval_s=0.5, clear_min_misses=3)
        for k in range(3):
            self.memory.add(points((1.01, 0.01)), 0.6 * k)          # 確認 (1.025, 0.025) 這一格
        self.assertEqual(len(self.memory.confirmed()), 1)

    @staticmethod
    def beyond(n=30):
        """視線穿過那一格（在 0.07 與 0.16 m 兩個高度）、打到 2.5 m 處的點（那一格是空的）。"""
        out = []
        for height in (0.07, 0.16):
            d = np.array([1.025, 0.025, height]) - DepthMemoryClearTest.ORIGIN
            d /= np.linalg.norm(d)
            for k in range(n // 2):
                out.append(DepthMemoryClearTest.ORIGIN + d * (2.5 + 0.002 * k))
        return np.array(out)

    @staticmethod
    def on_cell(n=30):
        return np.column_stack([np.full(n, 1.02), np.linspace(0.0, 0.05, n), np.full(n, 0.1)])

    def run_frames(self, cloud, count, t0=10.0):
        removed = 0
        for k in range(count):
            removed += self.memory.clear_seen(self.ORIGIN, cloud, t0 + 0.6 * k)
        return removed

    def test_seen_through_three_times_removes_the_cell(self):
        self.assertEqual(self.run_frames(self.beyond(), 3), 1)
        self.assertEqual(len(self.memory.confirmed()), 0)

    def test_two_misses_are_not_enough(self):
        self.assertEqual(self.run_frames(self.beyond(), 2), 0)
        self.assertEqual(len(self.memory.confirmed()), 1)

    def test_a_hit_resets_the_miss_count(self):
        self.run_frames(self.beyond(), 2)
        self.run_frames(self.on_cell(), 1, t0=20.0)                  # 又看到那裡有東西
        self.run_frames(self.beyond(), 2, t0=30.0)
        self.assertEqual(len(self.memory.confirmed()), 1)

    def test_occluder_in_front_gives_no_evidence(self):
        """負對照：視線被更近的東西擋住（人走過、另一個障礙在前面），不能因為後面有遠處的點就清掉。"""
        rays = [np.array([1.025, 0.025, h]) - self.ORIGIN for h in (0.07, 0.16)]
        occluder = np.array([self.ORIGIN + r / np.linalg.norm(r) * 0.6 for r in rays for _ in range(5)])        # 0.6 m 處、同一視線上
        cloud = np.vstack([self.beyond(), occluder])
        self.assertEqual(self.run_frames(cloud, 5), 0)
        self.assertEqual(len(self.memory.confirmed()), 1)

    def test_no_points_in_view_gives_no_evidence(self):
        """負對照：相機看不到那個方向（深度無效、轉開了），不能清。"""
        away = np.column_stack([np.full(30, -2.0), np.linspace(-1, 1, 30), np.zeros(30)])         # 在相機背後
        self.assertEqual(self.run_frames(away, 5), 0)
        self.assertEqual(len(self.memory.confirmed()), 1)

    def test_too_few_points_beyond_gives_no_evidence(self):
        self.assertEqual(self.run_frames(self.beyond(2), 5), 0)

    def test_cell_out_of_range_is_untouched(self):
        self.memory = DepthMemory(0.05, 3, 0.5, clear_min_misses=3)
        for k in range(3):
            self.memory.add(points((3.51, 0.01)), 0.6 * k)           # 3.5 m 外
        far = np.column_stack([np.full(30, 4.5), np.linspace(-0.1, 0.1, 30), np.zeros(30)])
        self.assertEqual(self.run_frames(far, 5), 0)

    def test_frames_closer_than_min_interval_count_once(self):
        for k in range(10):
            self.memory.clear_seen(self.ORIGIN, self.beyond(), 10.0 + 0.05 * k)
        self.assertEqual(len(self.memory.confirmed()), 1)

    def test_disabled_by_default(self):
        plain = DepthMemory(0.05, 3, 0.5)
        for k in range(3):
            plain.add(points((1.01, 0.01)), 0.6 * k)
        for k in range(10):
            plain.clear_seen(self.ORIGIN, self.beyond(), 10.0 + 0.6 * k)
        self.assertEqual(len(plain.confirmed()), 1)

    def test_removed_cell_can_be_confirmed_again(self):
        self.run_frames(self.beyond(), 3)
        for k in range(3):
            self.memory.add(points((1.01, 0.01)), 40.0 + 0.6 * k)
        self.assertEqual(len(self.memory.confirmed()), 1)

    def test_shorter_obstacle_than_the_upper_ray_still_counts_as_a_hit(self):
        """低矮障礙（只有 0.07 m 高）：視線在 0.07 m 高度碰到就不能清，即使 0.16 m 高度的視線穿過去。"""
        low = np.column_stack([np.full(30, 1.02), np.linspace(0.0, 0.05, 30), np.full(30, 0.07)])
        cloud = np.vstack([low, self.beyond()])
        self.assertEqual(self.run_frames(cloud, 5), 0)


if __name__ == "__main__":
    unittest.main()
