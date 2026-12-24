"""tools/bag_analysis.py 的單元測試（N01）。需要 numpy；缺少時明確失敗。"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import bag_analysis as ba  # noqa: E402
import bag_report as br  # noqa: E402


def series(t, x, y, yaw):
    return ba.PoseSeries(t, x, y, yaw)


class TestPose(unittest.TestCase):
    def test_compose_inverse_roundtrip(self):
        a = (1.0, 2.0, 0.7)
        x, y, th = ba.compose(a, ba.inverse(a))
        self.assertAlmostEqual(x, 0, 6)
        self.assertAlmostEqual(y, 0, 6)
        self.assertAlmostEqual(th, 0, 6)

    def test_yaw_interp_short_arc(self):
        s = series([0, 1], [0, 0], [0, 0], [math.radians(179), math.radians(-179)])
        self.assertAlmostEqual(abs(s.at(0.5)[2]), math.pi, 2)


class TestStall(unittest.TestCase):
    def setUp(self):
        self.ct = np.arange(0, 20, 0.1)

    def test_stall_found(self):
        t = np.arange(0, 20, 0.1)
        x = np.where(t < 8, 0.2 * t, 1.6)          # 8 s 後停住，指令仍 0.2 m/s
        s = ba.find_stalls(self.ct, np.full_like(self.ct, 0.2), np.zeros_like(self.ct), series(t, x, 0 * t, 0 * t))
        self.assertEqual(len(s), 1)
        self.assertGreaterEqual(s[0][0], 7.5)
        self.assertLess(s[0][2], 0.03)

    def test_moving_is_not_stall(self):      # 負對照
        t = np.arange(0, 20, 0.1)
        s = ba.find_stalls(self.ct, np.full_like(self.ct, 0.2), np.zeros_like(self.ct), series(t, 0.2 * t, 0 * t, 0 * t))
        self.assertEqual(s, [])

    def test_no_command_is_not_stall(self):  # 負對照：沒下指令停著是正常
        t = np.arange(0, 20, 0.1)
        s = ba.find_stalls(self.ct, np.zeros_like(self.ct), np.zeros_like(self.ct), series(t, 0 * t, 0 * t, 0 * t))
        self.assertEqual(s, [])

    def test_spin_in_place_is_not_stall(self):  # 負對照：原地轉有轉角
        t = np.arange(0, 20, 0.1)
        s = ba.find_stalls(self.ct, np.zeros_like(self.ct), np.full_like(self.ct, 0.5),
                           series(t, 0 * t, 0 * t, 0.5 * t))
        self.assertEqual(s, [])


class TestJumps(unittest.TestCase):
    """find_jumps 量的是「同一時刻 base_link 在 map 的位置被挪了多少」，不是 map→odom 的平移量（PR #66 留言）。"""

    T = np.arange(0, 10, 0.5)

    def odom_far(self, x=4.0):                  # 車停在離 odom 原點 x m 處
        return series(self.T, np.full_like(self.T, x), 0 * self.T, 0 * self.T)

    def test_jump(self):
        x = np.where(self.T < 5, 0.0, 0.26)
        j = ba.find_jumps(series(self.T, x, 0 * self.T, 0 * self.T), self.odom_far(0.0))
        self.assertEqual(len(j), 1)
        self.assertAlmostEqual(j[0][1], 0.26, 3)

    def test_smooth_drift_no_jump(self):     # 負對照
        self.assertEqual(ba.find_jumps(series(self.T, 0.01 * self.T, 0 * self.T, 0 * self.T), self.odom_far(0.0)), [])

    def test_rotation_about_robot_is_small_jump(self):   # 負對照：map→odom 平移大，但車幾乎沒動
        th = math.radians(3.5)
        px = 4.0                                          # 繞車所在處轉：t = p − R p
        tx, ty = px - px * math.cos(th), -px * math.sin(th)
        late = self.T >= 5
        m2o = series(self.T, np.where(late, tx, 0.0), np.where(late, ty, 0.0), np.where(late, th, 0.0))
        self.assertGreater(math.hypot(tx, ty), 0.2)       # 舊量法會報 > 0.2 m
        self.assertEqual(ba.find_jumps(m2o, self.odom_far(px), min_m=0.10, min_rad=math.radians(5)), [])
        j = ba.find_jumps(m2o, self.odom_far(px))          # 預設門檻 3° 仍會因轉角列出，但位移要接近 0
        self.assertEqual(len(j), 1)
        self.assertLess(j[0][1], 1e-6)
        self.assertAlmostEqual(math.degrees(j[0][2]), 3.5, 3)

    def test_rotation_about_origin_is_not_underestimated(self):   # 正對照：平移量為 0 但車被甩一段弧
        th = math.radians(2.6)
        m2o = series(self.T, 0 * self.T, 0 * self.T, np.where(self.T >= 5, th, 0.0))
        j = ba.find_jumps(m2o, self.odom_far(4.0), min_rad=math.radians(5))
        self.assertEqual(len(j), 1)
        self.assertAlmostEqual(j[0][1], 2 * 4.0 * math.sin(th / 2), 4)   # 0.181 m

    def test_uses_robot_pose_at_same_time(self):          # 車在動時，修正前後要用同一個 odom 位姿
        th = math.radians(5.0)
        odom = series(self.T, 0.5 * self.T, 0 * self.T, 0 * self.T)
        m2o = series(self.T, 0 * self.T, 0 * self.T, np.where(self.T >= 5, th, 0.0))
        (t, d, r), = ba.find_jumps(m2o, odom, min_rad=math.radians(10))
        self.assertAlmostEqual(d, 2 * (0.5 * t) * math.sin(th / 2), 4)

    def test_requires_odom(self):                         # 不靜默退回舊量法
        with self.assertRaises(ValueError):
            ba.find_jumps(series(self.T, 0 * self.T, 0 * self.T, 0 * self.T), None)


class TestCollisionClassification(unittest.TestCase):
    def test_invalid_source_is_false_alarm(self):
        real, why = ba.classify_collision(["invalid source"])
        self.assertFalse(real)
        self.assertIn("資料中斷", why)

    def test_polygon_name_is_real(self):          # 負對照：多邊形名稱才是真的有障礙
        real, why = ba.classify_collision(["FootprintApproach"])
        self.assertTrue(real)
        self.assertIn("FootprintApproach", why)

    def test_mixed_counts_as_real(self):
        self.assertTrue(ba.classify_collision(["invalid source", "FootprintApproach"])[0])


class TestGeometry(unittest.TestCase):
    def test_footprint_distance(self):
        d = ba.footprint_distance([[0.0, 0.0], [0.473, 0.0], [0.373, 0.273]], 0.373, 0.203, 0.173, 0.173)
        self.assertAlmostEqual(d[0], 0.0)
        self.assertAlmostEqual(d[1], 0.1, 6)
        self.assertAlmostEqual(d[2], 0.1, 6)

    def test_wall_angle_axis_aligned_vs_rotated(self):
        g = np.zeros((100, 100), np.int8)
        g[10, 10:90] = 100
        g[90, 10:90] = 100
        g[10:91, 10] = 100
        g[10:91, 89] = 100
        a, r = ba.dominant_wall_angle(g)
        self.assertTrue(min(a, 90 - a) < 2.0 and r > 0.8, (a, r))
        yy, xx = np.mgrid[0:100, 0:100]
        th = math.radians(30)
        u = (xx - 50) * math.cos(th) + (yy - 50) * math.sin(th)
        v = -(xx - 50) * math.sin(th) + (yy - 50) * math.cos(th)
        g2 = np.where((np.abs(np.abs(u) - 30) < 0.7) & (np.abs(v) < 30.7) | (np.abs(np.abs(v) - 30) < 0.7) & (np.abs(u) < 30.7), 100, 0)
        a2, r2 = ba.dominant_wall_angle(g2)
        self.assertAlmostEqual(a2, 30.0, delta=3.0)

    def test_intervals_and_rates(self):
        t = np.arange(10.0)
        m = [0, 1, 1, 1, 0, 0, 1, 1, 1, 1]
        self.assertEqual(ba.intervals(t, m, 2.0), [(1.0, 3.0), (6.0, 9.0)])
        st = np.concatenate([np.arange(0, 5, 0.1), np.arange(8, 10, 0.1)])
        r = ba.rate_stats(st)
        self.assertAlmostEqual(r["hz"], 10.0, delta=0.5)
        self.assertEqual(len(r["gaps"]), 1)


class TestCostmapDrawing(unittest.TestCase):
    def test_rgba_levels(self):
        a = np.array([[-1, 0, 30, 98, 99, 100]])
        c = br.costmap_rgba(a)[0]
        self.assertEqual(c[0, 3], 0.0)           # 未知：透明
        self.assertEqual(c[1, 3], 0.0)           # 0：透明
        self.assertGreater(c[2, 3], 0.0)         # 衰減區有顏色
        self.assertLess(c[2, 3], c[3, 3])        # 越靠近障礙越深
        self.assertLess(c[3, 3], c[4, 3])        # 衰減區比 inscribed 淡
        self.assertLess(c[4, 0], 0.9)            # 99 與 100 是不同的深紅
        self.assertLess(c[5, 0], c[4, 0])

    def test_odom_grid_moves_to_map_and_map_grid_does_not(self):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots()
        ax.set_xlim(-5, 5)
        ax.set_ylim(-5, 5)
        m2o = series([0.0, 10.0], [1.0, 1.0], [2.0, 2.0], [math.pi / 2, math.pi / 2])
        g_odom = (0, np.zeros((2, 2)), 0.05, 0, 0, 0, "odom")
        g_map = (0, np.zeros((2, 2)), 0.05, 0, 0, 0, "map")
        self.assertIsNone(br._grid_transform(ax, g_map, m2o, 1.0))     # 負對照：map 座標的格網不轉
        self.assertIsNone(br._grid_transform(ax, g_odom, None, 1.0))   # 沒有 map→odom 時不轉
        tr = br._grid_transform(ax, g_odom, m2o, 1.0)
        x, y = tr.transform((1.0, 0.0))                                 # odom (1,0) 轉 90° 再平移 (1,2) → map (1,3)
        ex, ey = ax.transData.transform((1.0, 3.0))
        self.assertAlmostEqual(x, ex, places=4)
        self.assertAlmostEqual(y, ey, places=4)
        plt.close(fig)


class TestPlanAt(unittest.TestCase):
    """事件卡與播放器的目標點、規劃路徑取法。"""

    def setUp(self):
        a = np.array([[0.0, 0.0], [1.0, 0.0]])
        b = np.array([[0.0, 0.0], [0.0, 2.0]])
        self.d = {"plan": [(5.0, "map", a), (9.0, "map", b)]}

    def test_latest_plan_before_t_and_goal_is_last_point(self):
        pts, goal, age = br.plan_at(self.d, 10.0, None)
        self.assertEqual(goal.tolist(), [0.0, 2.0])
        self.assertAlmostEqual(age, 1.0)

    def test_future_plan_not_used(self):      # 負對照：t 之後才發的路徑不能出現
        pts, goal, age = br.plan_at(self.d, 6.0, None)
        self.assertEqual(goal.tolist(), [1.0, 0.0])

    def test_before_first_plan_is_none(self):  # 負對照
        self.assertIsNone(br.plan_at(self.d, 4.0, None))

    def test_stale_plan_is_none(self):         # 負對照：太久沒更新不畫
        self.assertIsNone(br.plan_at(self.d, 9.0 + br.PLAN_MAX_AGE_S + 0.1, None))

    def test_odom_frame_plan_is_moved_to_map(self):
        d = {"plan": [(1.0, "odom", np.array([[0.0, 0.0], [1.0, 0.0]]))]}
        m2o = series([0.0, 2.0], [1.0, 1.0], [2.0, 2.0], [0.0, 0.0])
        _, goal, _ = br.plan_at(d, 2.0, m2o)
        self.assertAlmostEqual(goal[0], 2.0)
        self.assertAlmostEqual(goal[1], 2.0)


if __name__ == "__main__":
    unittest.main()
