"""BridgeCrossing（S04、S20）單元測試：不需要 ROS、Unity 或實車。"""
import json
import math
import unittest
from pathlib import Path

from common.behaviors.bridge import BridgeCrossing, BridgeParams
from common.types import BehaviorStatus, Observation, Pose2D

# 和模擬航點一樣沿 −y 過橋
ENTRY = Pose2D(0.45, 1.5, -math.pi / 2)
EXIT = Pose2D(0.45, -1.5, -math.pi / 2)
DOWN = -math.pi / 2


def params(**override) -> BridgeParams:
    values = dict(align_tolerance_rad=0.05, cross_speed_mps=0.2, heading_kp=1.5,
                  max_heading_error_rad=0.5, timeout_s=60.0,
                  min_turn_radps=0.2, rail_width_m=0.645, rail_width_tolerance_m=0.08, lookahead_m=0.5,
                  stop_front_m=0.45)
    values.update(override)
    return BridgeParams(**values)


def obs(stamp_s: float, x: float, y: float, yaw: float) -> Observation:
    return Observation(stamp_s=stamp_s, pose=Pose2D(x, y, yaw), front_min_m=5.0, rear_min_m=5.0)


def crossing(**override) -> BridgeCrossing:
    behavior = BridgeCrossing(params(**override))
    behavior.reset(ENTRY, EXIT)
    return behavior


class NearestEndsTest(unittest.TestCase):
    def test_start_near_first_end_keeps_the_configured_direction(self):
        self.assertEqual(BridgeCrossing.nearest_ends(Pose2D(1.5, 1.65, math.pi), ENTRY, EXIT), (ENTRY, EXIT))

    def test_start_near_second_end_enters_there_and_faces_back(self):
        entry, exit = BridgeCrossing.nearest_ends(Pose2D(1.5, -1.65, math.pi), ENTRY, EXIT)
        self.assertEqual((entry.x, entry.y), (EXIT.x, EXIT.y))
        self.assertEqual((exit.x, exit.y), (ENTRY.x, ENTRY.y))
        self.assertAlmostEqual(entry.yaw, math.pi / 2)
        self.assertAlmostEqual(exit.yaw, math.pi / 2)


class AlignTest(unittest.TestCase):
    def test_turns_in_place_towards_bridge_direction(self):
        cmd, status = crossing().step(obs(0.0, 0.45, 1.5, DOWN + 0.4))
        self.assertIs(status, BehaviorStatus.RUNNING)
        self.assertEqual(cmd.v_mps, 0.0)
        self.assertAlmostEqual(cmd.w_radps, -0.6)

    def test_turns_the_short_way_across_pi(self):
        behavior = BridgeCrossing(params())
        behavior.reset(Pose2D(0.0, 0.0, 0.0), Pose2D(-3.0, 0.0, 0.0))   # 橋方向 π
        cmd, _ = behavior.step(obs(0.0, 0.0, 0.0, -math.pi + 0.2))
        self.assertAlmostEqual(cmd.w_radps, -0.3)

    def test_large_error_while_aligning_is_not_a_failure(self):
        _, status = crossing().step(obs(0.0, 0.45, 1.5, DOWN + 2.0))
        self.assertIs(status, BehaviorStatus.RUNNING)


class CrossTest(unittest.TestCase):
    def test_drives_forward_with_heading_correction(self):
        behavior = crossing()
        cmd, _ = behavior.step(obs(0.0, 0.45, 1.5, DOWN))
        self.assertAlmostEqual(cmd.v_mps, 0.2)
        cmd, status = behavior.step(obs(0.1, 0.45, 1.4, DOWN - 0.2))
        self.assertIs(status, BehaviorStatus.RUNNING)
        self.assertAlmostEqual(cmd.v_mps, 0.2)
        self.assertAlmostEqual(cmd.w_radps, 0.3)
        self.assertFalse(cmd.contact_mode)

    def test_succeeds_only_after_passing_exit(self):
        behavior = crossing()
        behavior.step(obs(0.0, 0.45, 1.5, DOWN))
        _, status = behavior.step(obs(1.0, 0.45, -1.45, DOWN))
        self.assertIs(status, BehaviorStatus.RUNNING)
        cmd, status = behavior.step(obs(1.1, 0.6, -1.51, DOWN))   # 偏一點也算越過
        self.assertIs(status, BehaviorStatus.SUCCEEDED)
        self.assertEqual((cmd.v_mps, cmd.w_radps), (0.0, 0.0))

    def test_fails_when_heading_error_too_large(self):
        behavior = crossing()
        behavior.step(obs(0.0, 0.45, 1.5, DOWN))
        cmd, status = behavior.step(obs(0.1, 0.45, 1.4, DOWN + 0.6))
        self.assertIs(status, BehaviorStatus.FAILED)
        self.assertEqual((cmd.v_mps, cmd.w_radps), (0.0, 0.0))

    def test_fails_after_timeout_counted_from_first_step(self):
        behavior = crossing(timeout_s=10.0)
        behavior.step(obs(100.0, 0.45, 1.5, DOWN + 1.0))
        _, status = behavior.step(obs(109.9, 0.45, 1.5, DOWN))
        self.assertIs(status, BehaviorStatus.RUNNING)
        cmd, status = behavior.step(obs(110.1, 0.45, 1.0, DOWN))
        self.assertIs(status, BehaviorStatus.FAILED)
        self.assertEqual(cmd.v_mps, 0.0)

    def test_reset_starts_over(self):
        behavior = crossing(timeout_s=10.0)
        behavior.step(obs(0.0, 0.45, 1.5, DOWN))
        behavior.reset(ENTRY, EXIT)
        cmd, status = behavior.step(obs(50.0, 0.45, 1.5, DOWN + 0.4))
        self.assertIs(status, BehaviorStatus.RUNNING)
        self.assertEqual(cmd.v_mps, 0.0)   # 重新對正


class ClosedLoopTest(unittest.TestCase):
    def test_unicycle_reaches_exit_from_misaligned_start(self):
        behavior = crossing()
        x, y, yaw, t, dt = 0.45, 1.5, DOWN + 0.26, 0.0, 0.1
        status = BehaviorStatus.RUNNING
        while status is BehaviorStatus.RUNNING and t < 60.0:
            cmd, status = behavior.step(obs(t, x, y, yaw))
            x += cmd.v_mps * math.cos(yaw) * dt
            y += cmd.v_mps * math.sin(yaw) * dt
            yaw += cmd.w_radps * dt
            t += dt
        self.assertIs(status, BehaviorStatus.SUCCEEDED)
        self.assertLessEqual(y, EXIT.y)
        self.assertLess(abs(x - EXIT.x), 0.02)


def wall_scan(*lines) -> dict:
    """車座標的線段 ((x0, y0), (x1, y1)) → 2° 一束的掃描。"""
    angles = [math.radians(a) for a in range(-90, 91, 2)]
    ranges = []
    for angle in angles:
        best = math.inf
        ux, uy = math.cos(angle), math.sin(angle)
        for (x0, y0), (x1, y1) in lines:
            den = ux * (y1 - y0) - uy * (x1 - x0)
            if abs(den) < 1e-12:
                continue
            r = (x0 * (y1 - y0) - y0 * (x1 - x0)) / den
            s = (x0 * uy - y0 * ux) / den
            if r > 0 and 0.0 <= s <= 1.0:
                best = min(best, r)
        ranges.append(best)
    return dict(ranges_m=ranges, angles_rad=angles)


def rails(left=0.32, right=-0.32) -> dict:
    return wall_scan(((0.9, left), (1.5, left)), ((0.9, right), (1.5, right)))


def seen(stamp_s: float, pose: Pose2D, scan: dict) -> Observation:
    return Observation(stamp_s=stamp_s, pose=pose, front_min_m=5.0, rear_min_m=5.0, **scan)


class MinTurnTest(unittest.TestCase):
    def test_in_place_turn_is_never_slower_than_min_turn(self):
        cmd, _ = crossing().step(obs(0.0, 0.45, 1.5, DOWN + 0.07))     # kp × 0.07 = 0.105
        self.assertEqual((cmd.v_mps, cmd.w_radps), (0.0, -0.2))

    def test_no_minimum_while_driving(self):
        behavior = crossing()
        behavior.step(obs(0.0, 0.45, 1.5, DOWN))
        cmd, _ = behavior.step(obs(0.1, 0.45, 1.45, DOWN + 0.02))
        self.assertGreater(cmd.v_mps, 0.0)
        self.assertAlmostEqual(cmd.w_radps, -0.03)


class RailCorrectionTest(unittest.TestCase):
    def test_real_unity_scans_cancel_localization_heading_bias(self):
        """今天 bag 的入口掃描：定位航向偏 ±6° 時，指令要和沒偏一樣。"""
        for name, end in (("north", (ENTRY, EXIT)), ("south", BridgeCrossing.nearest_ends(EXIT, ENTRY, EXIT))):
            data = json.loads((Path(__file__).parent / "data" / f"bridge_scan_{name}.json").read_text(encoding="utf-8"))
            scan = dict(ranges_m=[math.inf if r is None else r for r in data["ranges_m"]],
                        angles_rad=[data["angle_min_rad"] + i * data["angle_increment_rad"]
                                    for i in range(len(data["ranges_m"]))])
            yaw = math.radians(data["odom_yaw_deg"])
            commands = []
            for bias in (0.0, math.radians(6.0), math.radians(-6.0)):
                behavior = BridgeCrossing(params())
                behavior.reset(*end)
                cmd, _ = behavior.step(seen(0.0, Pose2D(end[0].x, end[0].y, yaw + bias), scan))
                commands.append(cmd.w_radps)
            with self.subTest(name):
                self.assertAlmostEqual(commands[0], commands[1], places=6)
                self.assertAlmostEqual(commands[0], commands[2], places=6)

    def test_steers_towards_the_centreline_between_the_rails(self):
        behavior = crossing()
        cmd, _ = behavior.step(seen(0.0, ENTRY, rails(left=0.45, right=-0.19)))   # 中線在左 0.13
        self.assertGreater(cmd.w_radps, 0.0)

    def test_keeps_the_correction_after_the_rails_disappear(self):
        behavior = crossing()
        behavior.step(seen(0.0, ENTRY, rails()))                                  # 車在中線上、朝橋軸
        for i in range(1, 6):                                                     # 之後朝左偏 0.2 rad 開 0.5 m
            x, y = 0.45 + 0.1 * i * math.sin(0.2), 1.5 - 0.1 * i * math.cos(0.2)
            behavior.step(obs(0.1 * i, x, y, DOWN + 0.2))
        cmd, _ = behavior.step(obs(0.6, x, y, DOWN))                              # 車頭轉正後，仍要往右修回中線
        self.assertLess(cmd.w_radps, 0.0)

    def test_heading_bias_does_not_create_a_phantom_offset(self):
        """航向偏 0.1 rad 但位置沒跟著轉（imu_heading 里程就是這樣）：直直開不該一直修。"""
        behavior = crossing()
        behavior.step(seen(0.0, Pose2D(0.45, 1.5, DOWN + 0.1), rails()))
        for i in range(1, 16):
            cmd, _ = behavior.step(obs(0.1 * i, 0.45, 1.5 - 0.1 * i, DOWN + 0.1))
        self.assertGreater(cmd.v_mps, 0.0)
        self.assertAlmostEqual(cmd.w_radps, 0.0, places=6)

    def test_ignores_things_that_are_not_the_two_rails(self):
        plain, _ = crossing().step(obs(0.0, 0.45, 1.5, DOWN + 0.3))
        cases = {"前方橫向的牆": wall_scan(((1.0, -0.6), (1.0, 0.6))),
                 "只有一側": wall_scan(((0.9, 0.32), (1.5, 0.32))),
                 "間距不對": rails(left=0.55, right=-0.55)}
        for name, scan in cases.items():
            with self.subTest(name):
                cmd, _ = crossing().step(seen(0.0, Pose2D(0.45, 1.5, DOWN + 0.3), scan))
                self.assertEqual(cmd, plain)


class InvalidInputTest(unittest.TestCase):
    def test_rejects_bad_params(self):
        for override in (dict(align_tolerance_rad=0.0), dict(cross_speed_mps=-0.1),
                         dict(heading_kp=0.0), dict(timeout_s=0.0),
                         dict(max_heading_error_rad=0.05), dict(cross_speed_mps=float("nan"))):
            with self.subTest(**override), self.assertRaises(ValueError):
                BridgeCrossing(params(**override))

    def test_rejects_zero_length_bridge(self):
        with self.assertRaises(ValueError):
            BridgeCrossing(params()).reset(ENTRY, ENTRY)

    def test_step_before_reset_raises(self):
        with self.assertRaises(RuntimeError):
            BridgeCrossing(params()).step(obs(0.0, 0.0, 0.0, 0.0))


class WallAheadTest(unittest.TestCase):
    """下橋後沿橋方向的位置估計落後（實測 0.12–0.19 m），出口附近改看前方距離，避免頂到牆。"""

    def _status(self, y: float, front_min_m: float) -> BehaviorStatus:
        behavior = crossing()
        behavior.step(obs(0.0, 0.45, 1.5, DOWN))
        seen = obs(1.0, 0.45, y, DOWN)
        seen.front_min_m = front_min_m
        return behavior.step(seen)[1]

    def test_wall_close_near_the_exit_counts_as_crossed(self):
        self.assertIs(self._status(y=-1.2, front_min_m=0.44), BehaviorStatus.SUCCEEDED)

    def test_wall_still_far_near_the_exit_keeps_driving(self):
        self.assertIs(self._status(y=-1.2, front_min_m=0.6), BehaviorStatus.RUNNING)

    def test_close_return_in_the_middle_of_the_bridge_is_ignored(self):
        self.assertIs(self._status(y=0.0, front_min_m=0.3), BehaviorStatus.RUNNING)


class EntryShiftTest(unittest.TestCase):
    """入口橫向修正（2026-12-21 teleop1 第 1 趟：Nav2 停在入口偏 12 cm，上坡貼到護欄）。"""

    SHIFT = dict(entry_offset_tolerance_m=0.03, entry_shift_angle_rad=math.radians(45), entry_shift_speed_mps=0.1,
                 entry_shift_max_tries=2.0)

    def simulate(self, x, y, yaw, rear_m=5.0, use_odom=True, **override):
        """單輪車模型；odom 與 map 同一座標（只看行為）。回傳 (狀態, 最後 x, 第一次前進時的 x, 修正次數, 指令紀錄)。"""
        behavior = crossing(**{**self.SHIFT, **override})
        t, dt, status, first_forward_x, cmds = 0.0, 0.1, BehaviorStatus.RUNNING, None, []
        while status is BehaviorStatus.RUNNING and t < 120.0:
            pose = Pose2D(x, y, yaw)
            o = Observation(stamp_s=t, pose=pose, front_min_m=5.0, rear_min_m=rear_m,
                            odom_pose=pose if use_odom else None)
            cmd, status = behavior.step(o)
            cmds.append(cmd)
            if cmd.v_mps > 0 and first_forward_x is None:
                first_forward_x = x
            x += cmd.v_mps * math.cos(yaw) * dt
            y += cmd.v_mps * math.sin(yaw) * dt
            yaw += cmd.w_radps * dt
            t += dt
        return status, x, first_forward_x, behavior.entry_shifts, cmds

    def test_off_by_default_never_reverses(self):
        behavior = crossing()
        cmd, _ = behavior.step(obs(0.0, ENTRY.x + 0.12, ENTRY.y, DOWN))
        self.assertGreaterEqual(cmd.v_mps, 0.0)
        self.assertEqual(behavior.entry_shifts, 0)

    def test_offset_within_tolerance_goes_straight_to_align(self):
        status, _, first_x, shifts, cmds = self.simulate(ENTRY.x + 0.02, ENTRY.y, DOWN)
        self.assertIs(status, BehaviorStatus.SUCCEEDED)
        self.assertEqual(shifts, 0)
        self.assertTrue(all(c.v_mps >= 0 for c in cmds))

    def test_shifts_back_onto_line_before_climbing_both_sides(self):
        # 沿 −y 過橋時 +x 是右邊、−x 是左邊；兩邊都要回到線上
        for dx in (0.12, -0.12):
            with self.subTest(dx=dx):
                status, _, first_x, shifts, cmds = self.simulate(ENTRY.x + dx, ENTRY.y, DOWN)
                self.assertIs(status, BehaviorStatus.SUCCEEDED)
                self.assertGreaterEqual(shifts, 1)
                self.assertTrue(any(c.v_mps < 0 for c in cmds))          # 有倒車
                self.assertLess(abs(first_x - ENTRY.x), 0.03)           # 開始前進前已回到線上

    def test_reversing_moves_away_from_the_bridge(self):
        behavior = crossing(**self.SHIFT)
        x, y, yaw, t = ENTRY.x + 0.12, ENTRY.y, DOWN, 0.0
        for _ in range(300):
            pose = Pose2D(x, y, yaw)
            cmd, _ = behavior.step(Observation(stamp_s=t, pose=pose, front_min_m=5.0, rear_min_m=5.0, odom_pose=pose))
            if cmd.v_mps > 0:
                break
            x += cmd.v_mps * math.cos(yaw) * 0.1
            y += cmd.v_mps * math.sin(yaw) * 0.1
            yaw += cmd.w_radps * 0.1
            t += 0.1
        self.assertGreater(y, ENTRY.y)                                   # 沿 −y 過橋：倒車後 y 變大＝離橋更遠

    def test_rear_obstacle_stops_reversing_and_gives_up_after_max_tries(self):
        status, _, _, shifts, cmds = self.simulate(ENTRY.x + 0.12, ENTRY.y, DOWN, rear_m=0.30)
        self.assertEqual(shifts, 2)
        self.assertTrue(all(c.v_mps >= 0 for c in cmds))                # 後面太近，一次都沒倒
        self.assertIs(status, BehaviorStatus.SUCCEEDED)                 # 次數用完照常上橋（靠前進中的橫向修正）

    def test_works_without_odom_pose(self):
        status, _, first_x, shifts, _ = self.simulate(ENTRY.x + 0.12, ENTRY.y, DOWN, use_odom=False)
        self.assertIs(status, BehaviorStatus.SUCCEEDED)
        self.assertGreaterEqual(shifts, 1)
        self.assertLess(abs(first_x - ENTRY.x), 0.03)

    def test_timeout_restarts_after_shift(self):
        # 修正約 10 s；timeout 12 s 若從第一步算，過橋（3 m / 0.2）來不及；修正後重新計時就來得及
        status, *_ = self.simulate(ENTRY.x + 0.12, ENTRY.y, DOWN, timeout_s=20.0)
        self.assertIs(status, BehaviorStatus.SUCCEEDED)

    def test_rejects_shift_angle_of_90_degrees(self):
        with self.assertRaises(ValueError):
            BridgeCrossing(params(entry_shift_angle_rad=math.pi / 2))


if __name__ == "__main__":
    unittest.main()


class NoRailTrackingTest(unittest.TestCase):
    """N04：實車雷射（高 30 cm）看不到 25 cm 的護欄，橋上沒有擬合。改用死區補償與定位位姿的橫向偏移（2026-12-20 實測）。"""

    def _aligned(self, **override):
        behavior = crossing(**override)
        behavior.step(obs(0.0, 0.45, 1.5, DOWN))          # 對正完成，進直行
        return behavior

    def test_default_params_keep_old_behaviour(self):
        cmd, _ = self._aligned().step(obs(0.1, 0.45, 1.4, DOWN + 0.06))   # 誤差 0.06 rad、kp 1.5 → −0.09
        self.assertAlmostEqual(cmd.w_radps, -0.09)

    def test_small_heading_error_gets_minimum_turn_rate_when_enabled(self):
        cmd, _ = self._aligned(min_track_radps=0.3).step(obs(0.1, 0.45, 1.4, DOWN + 0.06))
        self.assertAlmostEqual(cmd.w_radps, -0.3)
        self.assertGreater(cmd.v_mps, 0.0)

    def test_error_inside_deadband_is_left_alone(self):
        cmd, _ = self._aligned(min_track_radps=0.3).step(obs(0.1, 0.45, 1.4, DOWN + 0.02))
        self.assertAlmostEqual(cmd.w_radps, -0.03)

    def test_left_of_centreline_steers_back_when_pose_offset_enabled(self):
        # 向南走，車在中線的「左邊」＝東邊（x 較大）；要往右（西）轉＝角速度為負
        behavior = self._aligned(pose_offset_weight=1.0)
        cmd, _ = behavior.step(obs(0.1, 0.45 + 0.10, 1.4, DOWN))
        self.assertLess(cmd.w_radps, -0.05)

    def test_right_of_centreline_steers_left(self):
        behavior = self._aligned(pose_offset_weight=1.0)
        cmd, _ = behavior.step(obs(0.1, 0.45 - 0.10, 1.4, DOWN))
        self.assertGreater(cmd.w_radps, 0.05)

    def test_pose_offset_off_by_default(self):
        cmd, _ = self._aligned().step(obs(0.1, 0.55, 1.4, DOWN))
        self.assertAlmostEqual(cmd.w_radps, 0.0)

    def test_negative_new_params_rejected(self):
        for name in ("min_track_radps", "pose_offset_weight"):
            with self.assertRaises(ValueError):
                BridgeCrossing(params(**{name: -0.1}))


class ImuHeadingHoldTest(unittest.TestCase):
    """N04：直行中以里程計（EKF 融合 IMU）的朝向保持方向，對正完成那刻對齊到定位朝向；定位的朝向跳動不再影響。"""

    @staticmethod
    def _obs(stamp, x, y, yaw, odom_yaw):
        o = obs(stamp, x, y, yaw)
        o.odom_yaw_rad = odom_yaw
        return o

    def _aligned(self, **override):
        behavior = crossing(imu_heading=1.0, **override)
        behavior.step(self._obs(0.0, 0.45, 1.5, DOWN, 1.0))     # 對正完成：定位朝向 DOWN 對應里程計 1.0
        return behavior

    def test_amcl_yaw_jump_is_ignored(self):
        cmd, _ = self._aligned().step(self._obs(0.1, 0.45, 1.4, DOWN + 0.25, 1.0))
        self.assertAlmostEqual(cmd.w_radps, 0.0)

    def test_odom_yaw_drift_is_corrected(self):
        cmd, _ = self._aligned().step(self._obs(0.1, 0.45, 1.4, DOWN, 1.06))     # 里程計說車頭偏了 +0.06
        self.assertAlmostEqual(cmd.w_radps, -0.09)

    def test_works_across_angle_wrap(self):
        behavior = crossing(imu_heading=1.0)
        behavior.step(self._obs(0.0, 0.45, 1.5, DOWN, 3.10))
        cmd, _ = behavior.step(self._obs(0.1, 0.45, 1.4, DOWN, -3.10 + 0.0))     # 3.10→−3.10 只差 0.083 rad（跨 π）
        self.assertAlmostEqual(cmd.w_radps, -1.5 * (2 * math.pi - 6.2), places=3)

    def test_falls_back_to_pose_yaw_without_odom_yaw(self):
        behavior = crossing(imu_heading=1.0)
        behavior.step(obs(0.0, 0.45, 1.5, DOWN))
        cmd, _ = behavior.step(obs(0.1, 0.45, 1.4, DOWN + 0.06))
        self.assertAlmostEqual(cmd.w_radps, -0.09)

    def test_off_by_default_uses_pose_yaw(self):
        behavior = crossing()
        behavior.step(self._obs(0.0, 0.45, 1.5, DOWN, 1.0))
        cmd, _ = behavior.step(self._obs(0.1, 0.45, 1.4, DOWN + 0.25, 1.0))
        self.assertAlmostEqual(cmd.w_radps, -0.375)


class ImuBlendTest(unittest.TestCase):
    def test_sustained_amcl_disagreement_is_slowly_followed(self):
        behavior = crossing(imu_heading=1.0)
        o = obs(0.0, 0.45, 1.5, DOWN); o.odom_yaw_rad = 1.0
        behavior.step(o)
        first = None
        for i in range(1, 200):          # 定位朝向持續比里程計說的多 0.1 rad（里程計飄了）
            o = obs(0.1 * i, 0.45, 1.5 - 0.02 * i, DOWN + 0.1); o.odom_yaw_rad = 1.0
            cmd, _ = behavior.step(o)
            first = cmd.w_radps if first is None else first
        self.assertAlmostEqual(cmd.w_radps, 0.0, delta=0.02)     # 最後幾乎完全信定位
        self.assertLess(abs(first), 0.01)                        # 剛開始幾乎不受影響


class NoRailFitTest(unittest.TestCase):
    """N04 第三趟（2026-12-20）：實車雷射看不到護欄，但停在入口時擬合到 62 次「護欄」（誤判），把橋軸與橫向基準固定成錯的。"""

    def test_rails_in_scan_are_ignored_when_fit_disabled(self):
        behavior = crossing(rail_fit=0.0)
        behavior.step(obs(0.0, 0.45, 1.5, DOWN))
        for i in range(1, 30):
            behavior.step(seen(0.1 * i, Pose2D(0.45, 1.5, DOWN), rails()))
        self.assertEqual(behavior._fits, 0)

    def test_rails_are_fit_by_default(self):
        behavior = crossing()
        behavior.step(obs(0.0, 0.45, 1.5, DOWN))
        behavior.step(seen(0.1, Pose2D(0.45, 1.5, DOWN), rails()))
        self.assertGreater(behavior._fits, 0)

    def test_pose_offset_still_applies_after_fake_rails_when_fit_disabled(self):
        behavior = crossing(rail_fit=0.0, pose_offset_weight=1.0)
        behavior.step(obs(0.0, 0.45, 1.5, DOWN))
        for i in range(1, 30):
            behavior.step(seen(0.1 * i, Pose2D(0.45, 1.5, DOWN), rails()))
        cmd, _ = behavior.step(seen(3.1, Pose2D(0.55, 1.4, DOWN), rails()))     # 向南走，x 較大＝左邊
        self.assertLess(cmd.w_radps, -0.05)

    def test_track_rate_is_capped(self):
        behavior = crossing(max_track_radps=0.5, heading_kp=3.0)
        behavior.step(obs(0.0, 0.45, 1.5, DOWN))
        cmd, _ = behavior.step(obs(0.1, 0.45, 1.4, DOWN + 0.4))
        self.assertAlmostEqual(cmd.w_radps, -0.5)
