"""ObstaclePadder：只把孤立的小障礙向外加寬（D19）。"""
import unittest
from pathlib import Path

import numpy as np

from common.coverage import Grid
from common.obstacles import FlyingPixelFilter, ObstaclePadder, RotationGate

RES = 0.05


def grid(*blocks, n: int = 60) -> Grid:
    """n×n 空地（3 m 見方），blocks=(x0, x1, y0, y1) 格索引填成占據。"""
    data = np.zeros((n, n), dtype=np.int16)
    for x0, x1, y0, y1 in blocks:
        data[y0:y1, x0:x1] = 100
    return Grid(data, RES, 0.0, 0.0)


class ObstaclePadderTest(unittest.TestCase):
    def setUp(self):
        self.padder = ObstaclePadder(max_size_m=0.8, pad_m=0.1)

    def test_small_isolated_block_grows_by_pad(self):
        out = self.padder.pad(grid((20, 28, 20, 28))).data
        self.assertEqual(out[24, 18], 100)   # 左邊 2 格（0.1 m）
        self.assertEqual(out[24, 29], 100)
        self.assertEqual(out[24, 17], 0)     # 第 3 格不加
        self.assertEqual(out[18, 18], 0)     # 角落超過 0.1 m（圓形加寬）

    def test_long_wall_and_wall_attached_block_are_not_padded(self):
        wall = grid((0, 60, 0, 1), (0, 1, 0, 60), (1, 8, 20, 28), (10, 40, 40, 41))
        np.testing.assert_array_equal(self.padder.pad(wall).data, wall.data)

    def test_input_is_not_modified_and_unknown_stays(self):
        source = grid((20, 28, 20, 28))
        source.data[22:26, 22:26] = -1
        before = source.data.copy()
        out = self.padder.pad(source)
        np.testing.assert_array_equal(source.data, before)
        self.assertEqual(out.data[23, 23], -1)
        self.assertEqual((out.resolution_m, out.origin_x_m, out.origin_y_m), (RES, 0.0, 0.0))


class ObstacleRegridTest(unittest.TestCase):
    """regrid：膨脹帶要用 /team/padded_map 的幾何發布（D39）。幾何不同 StaticLayer 會把 costmap 調整大小並清掉別的層。"""

    def setUp(self):
        self.padder = ObstaclePadder(max_size_m=0.8, pad_m=0.1)

    def test_same_geometry_is_identity(self):
        g = grid((10, 14, 10, 14))
        out = self.padder.regrid(g, g)
        self.assertTrue(np.array_equal(out.data, g.data))
        self.assertEqual((out.origin_x_m, out.origin_y_m, out.resolution_m), (0.0, 0.0, RES))

    def test_output_takes_the_geometry_of_like(self):
        g = grid((10, 14, 10, 14))
        like = Grid(np.zeros((40, 50), dtype=np.int16), RES, 0.1, -0.2)
        out = self.padder.regrid(g, like)
        self.assertEqual(out.data.shape, (40, 50))
        self.assertEqual((out.origin_x_m, out.origin_y_m), (0.1, -0.2))

    def test_shifted_origin_moves_cells_by_world_position(self):
        g = grid((10, 14, 10, 14))                       # 世界座標 x、y 各 0.50–0.70 m
        like = Grid(np.zeros((60, 60), dtype=np.int16), RES, 0.05, 0.0)   # 原點右移一格
        out = self.padder.regrid(g, like)
        self.assertEqual(int(out.data[12, 8]), 0)        # 世界 x=0.45–0.50 m 沒有障礙
        self.assertEqual(int(out.data[12, 9]), 100)      # 世界 x=0.50 m 起：原本第 10 欄，原點右移一格後是第 9 欄
        self.assertEqual(int(out.data[12, 12]), 100)
        self.assertEqual(int(out.data[12, 13]), 0)       # 世界 x=0.70 m 之後沒有
        self.assertEqual(int((out.data == 100).sum()), 16)

    def test_cells_outside_the_source_are_zero(self):
        g = grid((0, 4, 0, 4), n=20)
        like = Grid(np.zeros((30, 30), dtype=np.int16), RES, -0.25, -0.25)
        out = self.padder.regrid(g, like)
        self.assertEqual(int(out.data[0, 0]), 0)         # 來源左下角之外
        self.assertEqual(int(out.data[29, 29]), 0)       # 來源右上角之外
        self.assertEqual(int((out.data == 100).sum()), 16)

    def test_halo_survives_a_geometry_change(self):
        """負對照：只在舊幾何算膨脹帶、不重新對齊，新幾何上就沒有；先對齊再算才有。"""
        old = grid((25, 31, 25, 31))
        halo_old = self.padder.halo(old, 0.25, 0.45, 90, 8.0)
        like = Grid(np.zeros((60, 60), dtype=np.int16), RES, 0.05, 0.0)
        self.assertNotEqual(halo_old.origin_x_m, like.origin_x_m)             # 幾何不同（會觸發調整大小）
        moved = self.padder.halo(self.padder.regrid(old, like), 0.25, 0.45, 90, 8.0)
        self.assertEqual((moved.origin_x_m, moved.origin_y_m), (like.origin_x_m, like.origin_y_m))
        self.assertEqual(int(moved.data[28, 31 + 3]), 90)                    # 在新幾何的高原上


class FlyingPixelFilterTest(unittest.TestCase):
    """深度飛點（D41）：深度不連續處的假點要濾掉，平面、緩坡與空洞旁的真點要留下。"""

    def setUp(self):
        self.f = FlyingPixelFilter(window=3, abs_m=0.10, rel=0.05)

    def test_flat_plane_is_kept(self):
        self.assertTrue(self.f.keep(np.full((20, 30), 1.5)).all())

    def test_gentle_slope_is_kept(self):
        d = 1.0 + 0.002 * np.arange(40, dtype=float)[None, :] * np.ones((10, 1))      # 地面遠處緩緩變深
        self.assertTrue(self.f.keep(d).all())

    def test_isolated_flying_pixel_is_removed_with_its_neighbours_only(self):
        d = np.full((21, 21), 1.0); d[10, 10] = 2.0                                  # 前景平面上一個浮點
        keep = self.f.keep(d)
        self.assertFalse(keep[10, 10])
        self.assertFalse(keep[9:12, 9:12].all())                                      # 鄰域一起被削掉
        self.assertTrue(keep[:7, :].all() and keep[14:, :].all())                     # 遠處不受影響

    def test_step_edge_removes_only_the_two_columns_at_the_edge(self):
        d = np.full((10, 20), 1.0); d[:, 10:] = 2.0
        keep = self.f.keep(d)
        self.assertFalse(keep[:, 9].any() or keep[:, 10].any())
        self.assertTrue(keep[:, :9].all() and keep[:, 11:].all())

    def test_invalid_pixels_are_dropped_but_do_not_count_as_jumps(self):
        """負對照：深度圖到處是無效像素的空洞，洞旁的有效點不能因為洞被當成飛點。"""
        d = np.full((15, 15), 1.5); d[7, 7] = np.nan; d[3, 3] = 0.0
        keep = self.f.keep(d)
        self.assertFalse(keep[7, 7] or keep[3, 3])
        self.assertEqual(int(keep.sum()), 15 * 15 - 2)

    def test_window_must_be_odd(self):
        with self.assertRaises(ValueError):
            FlyingPixelFilter(window=4, abs_m=0.1, rel=0.05)


if __name__ == "__main__":
    unittest.main()


class RotationGateTest(unittest.TestCase):
    """D47：車在轉（含停下 settle_s 內）時不收深度。數字取自第七趟：spin −0.6 rad/s、閘門 0.05 rad/s、0.5 s。"""

    def _gate(self, samples, max_radps=0.05, settle_s=0.5):
        g = RotationGate(max_radps, settle_s)
        for t, w in samples:
            g.add(t, w)
        return g

    def test_still_car_passes(self):
        g = self._gate([(t / 20, 0.0) for t in range(40)])
        self.assertTrue(g.ok(1.9))

    def test_spinning_car_is_blocked_either_direction(self):
        self.assertFalse(self._gate([(t / 20, -0.6) for t in range(40)]).ok(1.9))
        self.assertFalse(self._gate([(t / 20, +0.6) for t in range(40)]).ok(1.9))

    def test_just_stopped_is_blocked_until_settle_passes(self):
        # 依時間順序邊加邊查（實際上 odom 只比深度時間戳早到零點幾秒）
        g = self._gate([(t / 20, -0.6) for t in range(20)] + [(1.0 + t / 20, 0.0) for t in range(1, 7)])
        self.assertFalse(g.ok(1.3))     # 停下 0.35 s：窗 [0.8, 1.3] 內還有 −0.6
        for t in range(7, 12):
            g.add(1.0 + t / 20, 0.0)
        self.assertTrue(g.ok(1.55))     # 停下 0.6 s：窗 [1.05, 1.55] 全是 0

    def test_negative_control_slow_drift_below_threshold_passes(self):
        """負對照：EKF 靜止時的小角速度（< 門檻）不能擋，否則車停著也收不到深度。"""
        self.assertTrue(self._gate([(t / 20, 0.03) for t in range(40)]).ok(1.9))

    def test_disabled_gate_passes_even_when_spinning(self):
        self.assertTrue(self._gate([(t / 20, -0.6) for t in range(40)], max_radps=0.0).ok(1.9))

    def test_no_recent_data_passes_and_reports_it(self):
        g = self._gate([(0.0, -0.6)])
        self.assertFalse(g.has_data(5.0))
        self.assertTrue(g.ok(5.0))
        self.assertTrue(g.has_data(0.5))

    def test_negative_settle_is_rejected(self):
        with self.assertRaises(ValueError):
            RotationGate(0.05, -0.1)


class SelfFilterTest(unittest.TestCase):
    """爪子固定出現在車頭前 0.34–0.38 m、左右 ±0.08 m、高 0.08–0.12 m（2026-12-14 手動示範實測）。"""

    def keep(self, *point):
        from common.obstacles import SelfFilter
        return bool(SelfFilter(0.30, 0.40, 0.10, 0.14).keep(np.array([point], dtype=float))[0])

    def test_claw_is_removed(self):
        for point in ((0.34, -0.08, 0.08), (0.38, 0.08, 0.12), (0.36, 0.0, 0.10)):
            self.assertFalse(self.keep(*point), point)

    def test_target_just_ahead_of_the_claw_is_kept(self):
        self.assertTrue(self.keep(0.42, 0.0, 0.08))      # 爪尖前的鋁罐

    def test_target_beside_the_claw_is_kept(self):
        self.assertTrue(self.keep(0.36, 0.13, 0.08))

    def test_points_above_the_claw_are_kept(self):
        self.assertTrue(self.keep(0.36, 0.0, 0.18))      # 熊貓或牆比爪子高的部分


class SelfFilterRealBoxTest(unittest.TestCase):
    """config/self_filter.yaml 的框要濾掉實車夾爪（第八趟 bag：x 0.257–0.36、中位 0.273，y −0.08～+0.03，z ≤ 0.102 m）。

    原本 min_x 0.30 濾不到 x≈0.27 的那條，倒退時 STVL 把它留在車前（N01 第八趟 23–43 s）。負對照：車外的東西要留著。
    """

    @classmethod
    def setUpClass(cls):
        import yaml
        from common.obstacles import SelfFilter
        root = Path(__file__).resolve().parents[1]
        p = yaml.safe_load((root / "ros2/wildbot_team_ros/config/self_filter.yaml").read_text(encoding="utf-8"))
        p = p["self_filter_node"]["ros__parameters"]
        cls.f = SelfFilter(p["min_x_m"], p["max_x_m"], p["half_width_m"], p["max_z_m"])

    def keep(self, *point):
        return bool(self.f.keep(np.array([point], dtype=float))[0])

    def test_real_gripper_strip_is_removed(self):
        for point in ((0.273, 0.0, 0.08), (0.257, -0.08, 0.03), (0.269, 0.03, 0.102), (0.36, 0.0, 0.10)):
            self.assertFalse(self.keep(*point), point)

    def test_sim_gripper_is_still_removed(self):
        for point in ((0.34, -0.08, 0.08), (0.38, 0.08, 0.12)):
            self.assertFalse(self.keep(*point), point)

    def test_obstacle_ahead_of_the_body_is_kept(self):
        self.assertTrue(self.keep(0.42, 0.0, 0.08))

    def test_low_obstacle_at_the_front_corner_is_kept(self):
        self.assertTrue(self.keep(0.35, 0.18, 0.05))     # 第八趟卡住時角錐底座在車頭左前角外

    def test_points_above_the_gripper_are_kept(self):
        self.assertTrue(self.keep(0.27, 0.0, 0.18))


class GoalSnapperTest(unittest.TestCase):
    """探索目標挪到可停靠格（2026-12-15 實車建圖 run 3：目標格是 100、99、-1）。"""

    def setUp(self):
        from common.obstacles import GoalSnapper
        self.snapper = GoalSnapper(min_clearance_m=0.15, max_radius_m=1.0)

    @staticmethod
    def costmap(blocked=(), unknown=(), n=60, origin=(0.0, 0.0)):
        data = np.zeros((n, n), dtype=np.int16)
        for row, col in blocked:
            data[row, col] = 99
        for row, col in unknown:
            data[row, col] = -1
        return Grid(data, RES, origin[0], origin[1])

    @staticmethod
    def xy(row, col, origin=(0.0, 0.0)):
        return origin[0] + (col + 0.5) * RES, origin[1] + (row + 0.5) * RES

    def test_goal_that_is_already_parkable_is_returned_unchanged(self):
        goal = self.xy(30, 30)
        self.assertEqual(self.snapper.snap(self.costmap(), *goal), goal)

    def test_goal_inside_unknown_moves_to_nearest_known_cell(self):
        unknown = [(r, c) for r in range(28, 33) for c in range(28, 33)]
        x, y = self.snapper.snap(self.costmap(unknown=unknown), *self.xy(30, 30))
        row, col = int((y) / RES), int((x) / RES)
        self.assertTrue(row < 28 or row > 32 or col < 28 or col > 32)
        self.assertLessEqual(np.hypot(row - 30, col - 30) * RES, 0.3)

    def test_goal_on_impassable_cell_moves_clear_of_it_by_min_clearance(self):
        cm = self.costmap(blocked=[(30, 30)])
        x, y = self.snapper.snap(cm, *self.xy(30, 30))
        row, col = int(y / RES), int(x / RES)
        self.assertGreaterEqual(np.hypot(row - 30, col - 30) * RES, 0.15 - 1e-6)

    def test_clearance_is_relaxed_when_nothing_is_clear_enough(self):
        # 窄走廊：只有 28–32 欄可通行（0.25 m 寬），每格離牆都不到 0.15 m
        blocked = [(r, c) for r in range(60) for c in range(60) if c < 28 or c > 32]
        cm = self.costmap(blocked=blocked)
        goal = self.xy(30, 30)
        self.assertEqual(self.snapper.snap(cm, *goal), goal)             # 本來就可通行：不動
        out = self.snapper.snap(cm, *self.xy(30, 20))                    # 在牆裡：挪進走廊
        self.assertIsNotNone(out)
        self.assertIn(int(out[0] / RES), range(28, 33))

    def test_none_when_no_parkable_cell_within_radius(self):
        cm = self.costmap(unknown=[(r, c) for r in range(60) for c in range(60)])
        self.assertIsNone(self.snapper.snap(cm, *self.xy(30, 30)))

    def test_costmap_origin_is_respected_and_input_is_not_modified(self):
        cm = self.costmap(blocked=[(10, 10)], n=20, origin=(1.0, 1.0))
        before = cm.data.copy()
        x, y = self.snapper.snap(cm, *self.xy(10, 10, origin=(1.0, 1.0)))
        self.assertGreaterEqual(np.hypot(x - 1.0 - 10.5 * RES, y - 1.0 - 10.5 * RES), 0.15 - 1e-6)
        np.testing.assert_array_equal(cm.data, before)


class ObstacleHaloTest(unittest.TestCase):
    """halo：只在孤立小障礙外加高成本膨脹帶（D39），牆壁不加，值不超過 98（不到 inscribed）。"""

    def setUp(self):
        self.padder = ObstaclePadder(max_size_m=0.8, pad_m=0.1)

    def test_band_plateau_then_decay_around_small_block(self):
        out = self.padder.halo(grid((25, 31, 25, 31)), 0.25, 0.45, 90, 8.0).data
        self.assertEqual(out[28, 31 + 4], 90)          # 離邊 0.2 m 內是高原
        self.assertTrue(0 < out[28, 31 + 7] < 90)      # 0.35 m 衰減中
        self.assertEqual(out[28, 31 + 12], 0)          # 超過 0.45 m 沒有
        self.assertLessEqual(int(out.max()), 98)

    def test_wall_gets_no_halo(self):
        wall = grid((0, 60, 0, 1), (0, 1, 0, 60), (10, 40, 40, 41))
        self.assertEqual(int(self.padder.halo(wall, 0.25, 0.45, 90, 8.0).data.max()), 0)

    def test_negative_control_block_larger_than_max_size_is_wall_like(self):
        big = grid((10, 40, 10, 40))
        self.assertEqual(int(self.padder.halo(big, 0.25, 0.45, 90, 8.0).data.max()), 0)

    def test_specks_below_min_cells_get_no_halo(self):
        speck = grid((20, 21, 20, 21))
        self.assertEqual(int(self.padder.halo(speck, 0.25, 0.45, 90, 8.0, min_cells=6).data.max()), 0)
        self.assertGreater(int(self.padder.halo(speck, 0.25, 0.45, 90, 8.0, min_cells=1).data.max()), 0)   # 對照：不設門檻就有


class HaloLaserSizeTest(unittest.TestCase):
    """D45：膨脹帶的「小障礙」改看雷射地圖。第六趟東北角錐：雷射切面 0.50×0.35 m，深度把 costmap 連通塊加大到 0.90 m。"""

    def setUp(self):
        self.padder = ObstaclePadder(max_size_m=0.8, pad_m=0.1)
        self.costmap = grid((20, 38, 25, 37))            # costmap 連通塊 0.90×0.60 m（含深度看到的底座）
        self.laser = grid((25, 35, 28, 35))              # 雷射只看到中間 0.50×0.35 m

    def test_cone_grown_by_depth_still_gets_halo_when_laser_says_small(self):
        out = self.padder.halo(self.costmap, 0.35, 0.60, 90, 8.0, 6, size_ref=self.laser).data
        self.assertEqual(out[30, 20 - 3], 90)            # 深度那一側外 0.15 m 有帶
        self.assertEqual(out[30, 38 + 3], 90)

    def test_negative_control_without_size_ref_same_block_is_treated_as_wall(self):
        self.assertEqual(int(self.padder.halo(self.costmap, 0.35, 0.60, 90, 8.0, 6).data.max()), 0)

    def test_block_touching_a_laser_wall_gets_no_halo(self):
        wall_and_cone = grid((0, 60, 0, 2), (20, 30, 2, 12))          # 角錐貼著南牆，costmap 連成一塊
        laser = grid((0, 60, 0, 2), (22, 28, 4, 10))                  # 雷射：牆＋分開的小切面
        self.assertEqual(int(self.padder.halo(wall_and_cone, 0.35, 0.60, 90, 8.0, 6, size_ref=laser).data.max()), 0)

    def test_laser_wall_alone_gets_no_halo(self):
        wall = grid((0, 60, 0, 1), (0, 1, 0, 60), (10, 40, 40, 41))
        self.assertEqual(int(self.padder.halo(wall, 0.35, 0.60, 90, 8.0, 6, size_ref=wall).data.max()), 0)

    def test_depth_only_block_falls_back_to_its_own_size(self):
        empty = grid()
        small = grid((20, 26, 20, 26))
        big = grid((10, 40, 10, 40))
        self.assertGreater(int(self.padder.halo(small, 0.35, 0.60, 90, 8.0, 6, size_ref=empty).data.max()), 0)
        self.assertEqual(int(self.padder.halo(big, 0.35, 0.60, 90, 8.0, 6, size_ref=empty).data.max()), 0)

    def test_size_ref_with_other_geometry_is_rejected(self):
        with self.assertRaises(ValueError):
            self.padder.halo(self.costmap, 0.35, 0.60, 90, 8.0, 6, size_ref=grid(n=40))
