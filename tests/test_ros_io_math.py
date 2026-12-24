"""ros2/wildbot_team_ros/wildbot_team_ros/_ros_io_math.py 的測試：RosIO、ArmSkills 用的純 Python 計算（M05）。

RosIO、ArmSkills、MissionNode 本身要 ROS 2，在模擬驗收（M05）；這裡只測不需要 ROS 的部分。
執行（repo 根目錄）：python -m unittest discover -s tests -v
"""
import math
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros._ros_io_math import (  # noqa: E402
    approach_margins, every_period, joints_settled,
    box_xyxy, choose_pair_key, gripper_is_empty, nearest_distance, occupied_cells, pair_detections, reject_target, sector_min, trim_cache, yaw_from_quaternion,
    PAIR_CACHE_SIZE,
)


def scan(n=360):
    """每 1° 一條，從 −180° 開始。"""
    return dict(angle_min=-math.pi, angle_increment=2 * math.pi / n, range_min=0.05, range_max=10.0)


class SectorMinTest(unittest.TestCase):
    def test_front_and_rear(self):
        ranges = [5.0] * 360
        ranges[180] = 1.0     # 0°（正前方）
        ranges[0] = 0.7       # −180°（正後方）
        ranges[90] = 0.3      # −90°（右側），兩個扇區都不含
        s = scan()
        self.assertEqual(sector_min(ranges, **s, center=0.0, half_width=math.radians(20)), 1.0)
        self.assertEqual(sector_min(ranges, **s, center=math.pi, half_width=math.radians(20)), 0.7)

    def test_rear_sector_wraps_around_pi(self):
        ranges = [5.0] * 360
        ranges[359] = 0.6     # +179°
        self.assertEqual(sector_min(ranges, **scan(), center=math.pi, half_width=math.radians(5)), 0.6)

    def test_edge_of_sector(self):
        ranges = [5.0] * 360
        ranges[180 + 20] = 0.9   # +20°：在 ±20° 內
        ranges[180 - 21] = 0.4   # −21°：在外面
        self.assertEqual(sector_min(ranges, **scan(), center=0.0, half_width=math.radians(20.0001)), 0.9)

    def test_invalid_readings_ignored(self):
        ranges = [math.inf] * 360
        ranges[180] = math.nan
        ranges[181] = 0.01       # 小於 range_min
        ranges[179] = 12.0       # 大於 range_max
        self.assertEqual(sector_min(ranges, **scan(), center=0.0, half_width=math.radians(20)), math.inf)


class OccupiedCellsTest(unittest.TestCase):
    def test_cells_and_distance(self):
        # 3×2 格、解析度 0.1、原點 (1, 2)；第 0 列第 2 格（100）與第 1 列第 0 格（70）佔據，−1 未知與 50 不算
        data = [0, -1, 100,
                70, 50, 0]
        cells = occupied_cells(data, 3, 2, 0.1, 1.0, 2.0)
        self.assertEqual(len(cells), 2)
        self.assertAlmostEqual(cells[0][0], 1.25)
        self.assertAlmostEqual(cells[0][1], 2.05)
        self.assertAlmostEqual(cells[1][0], 1.05)
        self.assertAlmostEqual(cells[1][1], 2.15)
        self.assertAlmostEqual(nearest_distance(cells, 1.45, 2.05), 0.2)   # 離第一格 0.2、第二格 0.41
        self.assertEqual(nearest_distance([], 0.0, 0.0), math.inf)


class RejectTargetTest(unittest.TestCase):
    """起始區與車前貼地假罐子的排除（M02，組員 A 2026-12-21）。參數照 mission_field.yaml：home 0.5、近 0.6、z 0。"""
    ARGS = ((0.0, 0.0), 0.5, 0.6, 0.0)

    def test_in_home_rejected_far_from_home_kept(self):
        self.assertTrue(reject_target((1.0, 0.0, 0.05), (0.3, 0.3), *self.ARGS))
        self.assertTrue(reject_target(None, (0.5, 0.0), *self.ARGS))          # 邊界算區內（同 TargetMemory）
        self.assertFalse(reject_target((1.0, 0.0, 0.05), (0.51, 0.0), *self.ARGS))

    def test_near_low_fake_rejected(self):
        # 實車假罐子：0.5 m、z −0.01～−0.03（bag field_task1_20261221_124515）
        for z in (-0.01, -0.02, -0.03):
            self.assertTrue(reject_target((0.5, 0.0, z), (2.0, 2.0), *self.ARGS))

    def test_near_real_can_kept(self):
        # 負對照：近處真罐子 z ≥ 0.04（同一批 bag），夾著的罐子 0.3 m、z 0.11–0.13
        for xyz in ((0.5, 0.0, 0.04), (0.5, 0.0, 0.07), (0.3, 0.0, 0.12)):
            self.assertFalse(reject_target(xyz, (2.0, 2.0), *self.ARGS))

    def test_far_low_can_kept(self):
        # 負對照：2 m 外的真罐子也會讀到負高度，不能擋
        self.assertFalse(reject_target((2.1, 0.0, -0.01), (2.0, 2.0), *self.ARGS))
        self.assertFalse(reject_target((0.6, 0.0, -0.02), (2.0, 2.0), *self.ARGS))   # 0.6 不算近（用 <）

    def test_disabled_and_unknown(self):
        self.assertFalse(reject_target((0.5, 0.0, -0.02), (0.0, 0.0), None, 0.5, 0.0, 0.0))   # 模擬：全停用
        self.assertFalse(reject_target(None, None, *self.ARGS))                           # 座標都不知道


class PairDetectionsTest(unittest.TestCase):
    def test_rejected_point_drops_box(self):
        boxes = [("0", "coke_can", 0.9, (1, 2, 3, 4)), ("1", "coke_can", 0.8, (5, 6, 7, 8)),
                 ("2", "coke_can", 0.7, (9, 9, 9, 9))]
        out = pair_detections(boxes, {"0": None, "1": (0.3, 0.4, 0.05)})
        self.assertEqual([o[1] for o in out], [0.8, 0.7])    # 被排除的框整個不見；沒有 3D 點的仍保留
        self.assertIsNone(out[1][3])

    def test_pairs_by_id_and_distance_is_planar(self):
        boxes = [("0", "purple_panda_figure", 0.9, (1, 2, 3, 4)), ("1", "red_bar", 0.8, (5, 6, 7, 8))]
        out = pair_detections(boxes, {"1": (0.3, 0.4, 2.0)})
        self.assertEqual(out[0], ("purple_panda_figure", 0.9, (1, 2, 3, 4), None))
        self.assertEqual(out[1][:3], ("red_bar", 0.8, (5, 6, 7, 8)))
        self.assertAlmostEqual(out[1][3], 0.5)   # z 不算進距離

    def test_choose_newest_with_points(self):
        self.assertEqual(choose_pair_key(["a", "b"], {"a": {}, "b": {}}), ("b", True))

    def test_late_points_still_used(self):
        # 2026-12-18 S13：3D 點每次都比下一張框晚到，仍要用框和點都到的那張，不能一直沒有距離
        self.assertEqual(choose_pair_key(["a", "b", "c"], {"a": {}, "b": {}}), ("b", True))

    def test_no_points_falls_back_to_newest_boxes(self):
        self.assertEqual(choose_pair_key(["a", "b"], {}), ("b", False))

    def test_empty_cache(self):
        self.assertEqual(choose_pair_key([], {"a": {}}), (None, False))


def replay_real_timing(keep, lag_boxes, frames=120, point_every=4):
    """照 RosIO._pair 的順序重播：框每張都到，3D 點每 point_every 張框有一則、晚 lag_boxes 張框才到。
    回傳每次挑選的結果 (key, 有沒有 3D 點)。"""
    boxes, points, chosen = {}, {}, []
    late = {}   # 到達時刻（第幾張框之後）→ 那則 3D 點的 key
    for i in range(frames):
        if i % point_every == 0:
            late[i + lag_boxes] = i
        boxes.pop(i, None)
        boxes[i] = []
        for cache in (boxes, points):
            trim_cache(cache, keep)
        chosen.append(choose_pair_key(list(boxes), points))
        if i in late:
            points[late[i]] = {}
            for cache in (boxes, points):
                trim_cache(cache, keep)
            chosen.append(choose_pair_key(list(boxes), points))
    return chosen


class PairCacheTest(unittest.TestCase):
    """2026-12-18 M02 實車：框約 30 Hz、3D 點約 7 Hz，3D 點到時已經又收到 5–13 張更新的框。"""

    def test_trim_keeps_newest(self):
        cache = {k: None for k in "abcdef"}
        trim_cache(cache, 3)
        self.assertEqual(list(cache), ["d", "e", "f"])

    def test_old_cache_size_never_pairs_on_real_timing(self):
        # 負對照：改前只留 5 張，3D 點晚 8 張框到時，那張框已被丟掉，永遠沒有距離
        self.assertFalse(any(has for _, has in replay_real_timing(keep=5, lag_boxes=8)))

    def test_real_timing_gets_distance(self):
        for lag in (5, 8, 13):
            with self.subTest(lag=lag):
                chosen = replay_real_timing(keep=PAIR_CACHE_SIZE, lag_boxes=lag)
                self.assertTrue(any(has for _, has in chosen))
                # 第一則 3D 點到了之後，每次挑選都有距離（不會掉回沒有距離）
                first = next(n for n, (_, has) in enumerate(chosen) if has)
                self.assertTrue(all(has for _, has in chosen[first:]))

    def test_paired_frame_is_at_most_lag_old(self):
        # 用的是框和點都到的那張：最多比最新的框舊 lag + point_every 張，不會拿更舊的
        boxes_seen = 0
        for key, has in replay_real_timing(keep=PAIR_CACHE_SIZE, lag_boxes=13):
            if isinstance(key, int):
                boxes_seen = max(boxes_seen, key)
            if has:
                self.assertLessEqual(boxes_seen - key, 13 + 4)

    def test_box_from_center_size(self):
        self.assertEqual(box_xyxy(100, 50, 20, 10), (90, 45, 110, 55))


class MiscTest(unittest.TestCase):
    def test_yaw(self):
        for yaw in (0.0, 1.0, -2.5, math.pi / 2):
            q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
            self.assertAlmostEqual(yaw_from_quaternion(*q), yaw)

    def test_gripper_empty(self):
        closed = math.radians(240)
        margin = math.radians(5)
        self.assertTrue(gripper_is_empty(math.radians(237), closed, margin))
        self.assertFalse(gripper_is_empty(math.radians(220), closed, margin))   # 負對照：夾到東西停在半途


if __name__ == "__main__":
    unittest.main()


class JointsSettledTest(unittest.TestCase):
    """ArmSkills hold（M01）：三軸停住才改送當前角度。"""

    TOL = math.radians(0.25)

    def test_still_after_enough_samples(self):
        s = [[1.0, 2.0, 3.0]] * 4
        self.assertTrue(joints_settled(s, self.TOL, 3))

    def test_one_tick_jitter_counts_as_still(self):
        tick = math.radians(0.24)
        s = [[1.0, 2.0, 3.0], [1.0 + tick, 2.0, 3.0], [1.0, 2.0, 3.0 + tick], [1.0, 2.0, 3.0]]
        self.assertTrue(joints_settled(s, self.TOL, 3))

    def test_moving_joint_is_not_settled(self):
        # 負對照：夾爪還在每筆合 1°，不能當成停住
        s = [[1.0, 2.0, 3.0 - math.radians(i)] for i in range(5)]
        self.assertFalse(joints_settled(s, self.TOL, 3))

    def test_only_recent_samples_matter(self):
        s = [[0.0, 0.0, 0.0], [0.5, 0.0, 0.0]] + [[1.0, 2.0, 3.0]] * 4
        self.assertTrue(joints_settled(s, self.TOL, 3))

    def test_not_enough_samples(self):
        self.assertFalse(joints_settled([[1.0, 2.0, 3.0]] * 3, self.TOL, 3))
        self.assertFalse(joints_settled([], self.TOL, 3))

    def test_every_period_keeps_newest_in_time_order(self):
        samples = list(range(10))
        self.assertEqual(every_period(samples, 0.2, 15.0), [0, 3, 6, 9])
        self.assertEqual(every_period(samples, 0.0, 15.0), samples)


class ApproachMarginsTest(unittest.TestCase):
    """夾取方向的餘裕（M02）：目標在原點，0.6 m 走到 0.36 m；車身前 0.2、後 0.2、半寬 0.17，夾爪到 0.37、半寬 0.1。"""

    def margins(self, cells, yaw=0.0, start=0.6):
        return approach_margins(cells, (0.0, 0.0), yaw, start, 0.36, 0.2, 0.2, 0.17, 0.37, 0.1)

    def test_side_wall_hits_body_not_gripper(self):
        body, gripper = self.margins([(-0.3, 0.15)])      # 車身會掃過，夾爪掃不到
        self.assertEqual(body, 0.0)
        self.assertAlmostEqual(gripper, 0.05)

    def test_same_wall_from_perpendicular_direction_is_clear(self):
        # 負對照：同一格，改成朝 +y 靠近就離開車身（車在 y < 0 那側）
        body, _ = self.margins([(-0.3, 0.15)], yaw=math.pi / 2)
        self.assertGreater(body, 0.25)

    def test_behind_target_and_empty_map(self):
        body, gripper = self.margins([(0.11, 0.0)])
        self.assertAlmostEqual(body, 0.27)
        self.assertAlmostEqual(gripper, 0.10)
        self.assertEqual(self.margins([]), (math.inf, math.inf))

    def test_start_closer_than_reach_checks_final_pose(self):
        self.assertEqual(self.margins([(-0.3, 0.1)], start=0.1)[0], 0.0)
