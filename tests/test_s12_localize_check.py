"""tools/s12_localize_check.py 的換算與判定（S12 驗收腳本；真值只做驗收，D12）。不需要 ROS。"""
import math
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
from s12_localize_check import (Row, TruthBlock, TruthTarget, assign, evaluate, exit_code,  # noqa: E402
                                is_still, newest_after, parse_truth, placement_passes, rotate, to_base)

# base_link ← 光學座標（水平相機）：光學 z（前）→ base x、光學 x（右）→ base −y、光學 y（下）→ base −z
LEVEL = (-0.5, 0.5, -0.5, 0.5)
CAMERA = (0.1235, 0.0011, 0.2926)


def close(a, b, tol=1e-6):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def tilted_down(deg):
    """水平相機再往下俯 deg 度（繞相機的光學 x 軸）。"""
    h = math.radians(deg) / 2
    down = (-math.sin(h), 0.0, 0.0, math.cos(h))  # 繞光學 x 轉 −deg：z 往 +y（往下）
    # q = LEVEL ⊗ down
    ax, ay, az, aw = LEVEL
    bx, by, bz, bw = down
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


class ParseTruthTest(unittest.TestCase):
    def test_blocks_and_incomplete_block_dropped(self):
        text = (
            "S12_TRUTH begin seq=1 unix=100\n"
            "S12_TRUTH name=Panda_LocalTest x=0.1000 y=0.2000 z=0.9000 size_x=0.07 size_y=0.11 size_z=0.06\n"
            "S12_TRUTH name=Panda_LocalTest_1_orange x=-0.3 y=0.2 z=1.4 size_x=0.07 size_y=0.11 size_z=0.06\n"
            "S12_TRUTH end\n"
            "S12_TRUTH begin seq=2 unix=105\n"
            "S12_TRUTH end\n"
            "S12_TRUTH begin seq=3 unix=110\n"
            "S12_TRUTH name=Panda_LocalTest x=0.1 y=0.2 z=0.9 size_x=0.07 size_y=0.11 size_z=0.06\n")
        blocks = parse_truth(text)
        self.assertEqual([b.seq for b in blocks], [1, 2])
        self.assertEqual(len(blocks[0].targets), 2)
        self.assertEqual(blocks[0].targets[0].name, "Panda_LocalTest")
        self.assertTrue(close(blocks[0].targets[0].optical, (0.1, 0.2, 0.9)))
        self.assertTrue(close(blocks[0].targets[1].size, (0.07, 0.11, 0.06)))
        self.assertEqual(blocks[1].targets, [])


class NewestAfterTest(unittest.TestCase):
    def test_only_blocks_newer_than_last_count(self):
        blocks = [TruthBlock(9, 100), TruthBlock(10, 105)]
        self.assertEqual(newest_after(blocks, 10, 105), None)   # 開始前按過的不算
        self.assertEqual(newest_after(blocks, 9, 100).seq, 10)
        self.assertEqual(newest_after([], 0, 0), None)

    def test_replay_restarts_seq_but_later_time_counts(self):
        blocks = [TruthBlock(10, 105), TruthBlock(1, 200)]
        self.assertEqual(newest_after(blocks, 10, 105).seq, 1)


class TransformTest(unittest.TestCase):
    def test_level_camera_axes(self):
        self.assertTrue(close(rotate(LEVEL, (0, 0, 1)), (1, 0, 0)))
        self.assertTrue(close(rotate(LEVEL, (1, 0, 0)), (0, -1, 0)))
        self.assertTrue(close(rotate(LEVEL, (0, 1, 0)), (0, 0, -1)))

    def test_translation_added_after_rotation(self):
        self.assertTrue(close(to_base(CAMERA, LEVEL, (0, 0, 1)), (1.1235, 0.0011, 0.2926)))

    def test_tilted_camera_axis_points_down(self):
        forward = rotate(tilted_down(16), (0, 0, 1))
        self.assertTrue(close(forward, (math.cos(math.radians(16)), 0, -math.sin(math.radians(16)))))


class AssignTest(unittest.TestCase):
    def test_nearest_within_gate_and_unmatched_counted(self):
        truths = {"a": (1.0, 0.0, 0.0), "b": (1.0, 0.3, 0.0)}
        points = [(1.02, 0.01, 0.05), (1.0, 0.27, 0.0), (2.0, 0.0, 0.0)]
        matched, unmatched = assign(points, truths, gate_m=0.25)
        self.assertEqual(len(matched["a"]), 1)
        self.assertEqual(len(matched["b"]), 1)
        self.assertEqual(unmatched, 1)


def block_with(name, optical, size=(0.08, 0.11, 0.08)):
    return TruthBlock(1, 100, [TruthTarget(name, optical, size)])


class EvaluateTest(unittest.TestCase):
    def setUp(self):
        self.q = tilted_down(16)
        self.block = block_with("Panda_LocalTest", (0.1, 0.25, 0.9))
        self.center = to_base(CAMERA, self.q, self.block.targets[0].optical)

    def test_small_offset_passes(self):
        pts = [(self.center[0] + 0.03, self.center[1], self.center[2])] * 6
        rows, unmatched = evaluate(self.block, CAMERA, self.q, pts)
        self.assertEqual(unmatched, 0)
        self.assertAlmostEqual(rows[0].error_m, 0.03, places=6)
        self.assertTrue(rows[0].in_range)
        self.assertTrue(placement_passes(rows))

    def test_negative_control_large_offset_fails(self):
        pts = [(self.center[0] - 0.07, self.center[1], self.center[2])] * 6
        rows, _ = evaluate(self.block, CAMERA, self.q, pts)
        self.assertAlmostEqual(rows[0].error_m, 0.07, places=6)
        self.assertFalse(placement_passes(rows))

    def test_surface_point_is_judged_against_center(self):
        # 偵測點在朝相機的表面（中心往相機退一個半徑 0.04）：中心誤差 0.04、表面誤差 ≈ 0
        dx, dy = self.center[0] - CAMERA[0], self.center[1] - CAMERA[1]
        d = math.hypot(dx, dy)
        surface = (self.center[0] - dx / d * 0.04, self.center[1] - dy / d * 0.04, self.center[2])
        rows, _ = evaluate(self.block, CAMERA, self.q, [surface] * 6)
        self.assertAlmostEqual(rows[0].error_m, 0.04, places=6)
        self.assertAlmostEqual(rows[0].surface_error_m, 0.0, places=6)

    def test_too_few_detections_has_no_error(self):
        rows, _ = evaluate(self.block, CAMERA, self.q, [self.center] * 4)
        self.assertIsNone(rows[0].error_m)
        self.assertFalse(placement_passes(rows))

    def test_out_of_range_target_not_counted(self):
        far = block_with("Panda_LocalTest", (0.0, 0.4, 1.8))
        c = to_base(CAMERA, self.q, far.targets[0].optical)
        rows, _ = evaluate(far, CAMERA, self.q, [c] * 6)
        self.assertFalse(rows[0].in_range)
        self.assertFalse(placement_passes(rows))


class StillTest(unittest.TestCase):
    def test_jitter_within_limits_is_still(self):
        self.assertTrue(is_still([(1.0, 2.0, 0.5), (1.003, 2.0, 0.5), (1.0, 2.004, 0.503)]))

    def test_moving_or_turning_or_no_data_is_not_still(self):
        self.assertFalse(is_still([(1.0, 2.0, 0.5), (1.02, 2.0, 0.5)]))
        self.assertFalse(is_still([(1.0, 2.0, 0.5), (1.0, 2.0, 0.52)]))
        self.assertFalse(is_still([(1.0, 2.0, 0.5)]))

    def test_yaw_wraps_around_pi(self):
        self.assertTrue(is_still([(0.0, 0.0, math.pi - 0.002), (0.0, 0.0, -math.pi + 0.002)]))


class JudgeTest(unittest.TestCase):
    def test_placement_ignores_out_of_range_rows(self):
        good = Row("a", 0.8, 10, 0.02, None, True)
        far_bad = Row("b", 1.9, 10, 0.2, None, False)
        self.assertTrue(placement_passes([good, far_bad]))
        self.assertFalse(placement_passes([good, Row("c", 1.0, 10, 0.06, None, True)]))
        self.assertFalse(placement_passes([]))

    def test_exit_code_needs_ten_all_passing(self):
        self.assertEqual(exit_code([True] * 10), 0)
        self.assertEqual(exit_code([True] * 9), 1)
        self.assertEqual(exit_code([True] * 9 + [False]), 1)


if __name__ == "__main__":
    unittest.main()
