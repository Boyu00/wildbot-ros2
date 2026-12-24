"""common/world.py（TargetMemory）的單元測試。執行：python -m unittest discover -s tests -v"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.types import Pose2D  # noqa: E402
from common.world import TargetMemory, TargetStatus  # noqa: E402

HOME = Pose2D(0.0, 0.0, 0.0)


def memory() -> TargetMemory:
    return TargetMemory(merge_radius_m=0.15, home=HOME, home_radius_m=0.5)


class TargetMemoryTest(unittest.TestCase):
    def test_close_points_merge_into_one_target(self):
        m = memory()
        m.update("coke_can", [Pose2D(2.0, 1.0, 0.0)], 1.0)
        m.update("coke_can", [Pose2D(2.1, 1.0, 0.0)], 2.0)
        seen = m.targets(TargetStatus.SEEN)
        self.assertEqual(len(seen), 1)
        self.assertEqual(seen[0].hits, 2)
        self.assertAlmostEqual(seen[0].position.x, 2.05)
        self.assertEqual(seen[0].last_seen_s, 2.0)

    def test_negative_control_targets_0_2_m_apart_do_not_merge(self):
        # D50 負對照：相距 0.2 m 的兩個目標不可合併（分兩次看到）
        m = memory()
        m.update("coke_can", [Pose2D(2.0, 1.0, 0.0)], 1.0)
        m.update("coke_can", [Pose2D(2.2, 1.0, 0.0)], 2.0)
        self.assertEqual(len(m.targets(TargetStatus.SEEN)), 2)

    def test_negative_control_same_frame_0_2_m_apart(self):
        m = memory()
        m.update("coke_can", [Pose2D(2.0, 1.0, 0.0), Pose2D(2.0, 1.2, 0.0)], 1.0)
        self.assertEqual(len(m.targets(TargetStatus.SEEN)), 2)

    def test_same_frame_points_never_share_a_target(self):
        # 兩個點都在既有目標 0.15 m 內，但同一幀是兩個物體：只能一個合併、另一個新建
        m = memory()
        m.update("coke_can", [Pose2D(2.0, 1.0, 0.0)], 1.0)
        m.update("coke_can", [Pose2D(2.05, 1.0, 0.0), Pose2D(1.9, 1.0, 0.0)], 2.0)
        seen = m.targets(TargetStatus.SEEN)
        self.assertEqual(len(seen), 2)
        self.assertEqual(seen[0].hits, 2)  # 較近的 2.05 合併進第一個目標

    def test_different_labels_never_merge(self):
        m = memory()
        m.update("coke_can", [Pose2D(2.0, 1.0, 0.0)], 1.0)
        m.update("red_bar", [Pose2D(2.0, 1.0, 0.0)], 1.0)
        self.assertEqual(len(m.targets(TargetStatus.SEEN)), 2)

    def test_points_in_home_do_not_create_targets(self):
        m = memory()
        m.update("coke_can", [Pose2D(0.3, 0.0, 0.0)], 1.0)
        self.assertEqual(m.targets(TargetStatus.SEEN), [])

    def test_held_target_points_are_ignored(self):
        # 2026-12-20 實車：夾著的罐子全程被偵測到，跟著車移動建成 SEEN，放下後又被選去夾。
        # 夾著時把爪上罐子的位置當 ignore_near 傳入：離它 merge_radius_m（0.15）內的點不建、不合併
        m = memory()
        held = Pose2D(1.24, 2.87, 0.0)
        m.update("coke_can", [Pose2D(1.30, 2.90, 0.0), Pose2D(3.0, 1.0, 0.0)], 1.0, ignore_near=held)
        self.assertEqual([(t.position.x, t.position.y) for t in m.targets(TargetStatus.SEEN)], [(3.0, 1.0)])

    def test_negative_control_point_outside_ignore_radius_is_kept(self):
        # 負對照：離爪上罐子 0.2 m（> 0.15）的點照常建立；不傳 ignore_near 時同一個點也照常建立
        m = memory()
        m.update("coke_can", [Pose2D(1.44, 2.87, 0.0)], 1.0, ignore_near=Pose2D(1.24, 2.87, 0.0))
        self.assertEqual(len(m.targets(TargetStatus.SEEN)), 1)
        m2 = memory()
        m2.update("coke_can", [Pose2D(1.30, 2.90, 0.0)], 1.0)
        self.assertEqual(len(m2.targets(TargetStatus.SEEN)), 1)

    def test_delivered_target_is_kept_but_not_seen(self):
        m = memory()
        m.update("coke_can", [Pose2D(2.0, 1.0, 0.0)], 1.0)
        tid = m.targets(TargetStatus.SEEN)[0].id
        m.mark(tid, TargetStatus.TAKEN)
        m.mark(tid, TargetStatus.DELIVERED)
        self.assertEqual(m.targets(TargetStatus.SEEN), [])
        self.assertEqual([t.id for t in m.targets(TargetStatus.DELIVERED)], [tid])

    def test_gone_target_is_not_reused(self):
        # 對手車拿走的罐子標成 GONE；同一位置再看到時建立新目標
        m = memory()
        m.update("coke_can", [Pose2D(2.0, 1.0, 0.0)], 1.0)
        tid = m.targets(TargetStatus.SEEN)[0].id
        m.mark(tid, TargetStatus.GONE)
        m.update("coke_can", [Pose2D(2.0, 1.0, 0.0)], 5.0)
        seen = m.targets(TargetStatus.SEEN)
        self.assertEqual(len(seen), 1)
        self.assertNotEqual(seen[0].id, tid)

    def test_mark_unknown_id_raises(self):
        with self.assertRaises(KeyError):
            memory().mark(42, TargetStatus.TAKEN)

    def test_position_follows_a_moved_target(self):
        m = memory()
        for k in range(30):
            m.update("coke_can", [Pose2D(2.0, 1.0, 0.0)], float(k))
        for k in range(30, 60):  # 目標被推了 0.1 m
            m.update("coke_can", [Pose2D(2.1, 1.0, 0.0)], float(k))
        t = m.targets(TargetStatus.SEEN)[0]
        self.assertLess(abs(t.position.x - 2.1), 0.01)


if __name__ == "__main__":
    unittest.main()
