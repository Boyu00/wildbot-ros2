"""common/behaviors/target_approach.py 的單元測試。

除了逐步檢查，還有一個閉迴路測試：用簡單的差速車運動學與針孔相機產生偵測框，
確認從不同起點都能對位到 SUCCEEDED。這只驗證控制邏輯，不取代 Unity（S13）與實車（M02）實測。
"""
import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.behaviors.target_approach import ApproachParams, TargetApproach  # noqa: E402
from common.types import BehaviorStatus, Detection, Observation, Pose2D  # noqa: E402

W = 640
# blind_forward_m = 0：只測對位；盲走另外測
PARAMS = ApproachParams(target_labels=["coke_can"], grasp_distance_m=0.25,
                        center_tolerance=0.05, lost_timeout_s=2.0, blind_forward_m=0.0,
                        min_turn_radps=0.1)
BLIND = replace(PARAMS, grasp_distance_m=0.45, blind_forward_m=0.25)


def obs(t, dets, pose=Pose2D(0.0, 0.0, 0.0), odom=None):
    return Observation(stamp_s=t, pose=pose, front_min_m=9.0, rear_min_m=9.0,
                       detections=dets, image_width=W, odom_pose=odom)


def det(center_x, distance, label="coke_can", width=40.0):
    return Detection(label, 0.9, (center_x - width / 2, 200.0, center_x + width / 2, 260.0), distance)


class StepTest(unittest.TestCase):
    def setUp(self):
        self.ta = TargetApproach(PARAMS)
        self.ta.reset(Pose2D(1.0, 0.0, 0.0))

    def test_target_on_right_turns_right(self):
        cmd, st = self.ta.step(obs(0.0, [det(500, 1.0)]))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        self.assertLess(cmd.w_radps, 0)

    def test_target_on_left_turns_left(self):
        cmd, _ = self.ta.step(obs(0.0, [det(100, 1.0)]))
        self.assertGreater(cmd.w_radps, 0)

    def test_centered_and_far_drives_forward(self):
        cmd, st = self.ta.step(obs(0.0, [det(320, 1.0)]))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        self.assertGreater(cmd.v_mps, 0)
        self.assertAlmostEqual(cmd.w_radps, 0.0)

    def test_far_off_center_does_not_drive_forward(self):
        cmd, _ = self.ta.step(obs(0.0, [det(600, 1.0)]))
        self.assertEqual(cmd.v_mps, 0.0)

    def test_seen_without_distance_fails_after_timeout(self):
        # 看得到、置中，但一直沒有深度（例如模擬 S16 還沒好）：不前進，超過 lost_timeout_s 就 FAILED
        cmd, st = self.ta.step(obs(0.0, [det(320, None)]))
        self.assertEqual((cmd.v_mps, st), (0.0, BehaviorStatus.RUNNING))
        _, st = self.ta.step(obs(1.9, [det(320, None)]))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        cmd, st = self.ta.step(obs(2.1, [det(320, None)]))
        self.assertEqual(st, BehaviorStatus.FAILED)
        self.assertEqual((cmd.v_mps, cmd.w_radps), (0.0, 0.0))

    def test_distance_arriving_restarts_no_distance_timer(self):
        # 負對照：中間有一次有距離，計時從那次重算，不會 FAILED
        self.ta.step(obs(0.0, [det(320, None)]))
        self.ta.step(obs(1.5, [det(320, 1.0)]))
        _, st = self.ta.step(obs(3.0, [det(320, None)]))
        self.assertEqual(st, BehaviorStatus.RUNNING)

    def test_search_turn_stops_when_facing_remembered_target(self):
        # 看不到目標時轉向記住的位置；方位差很小就不轉，不會以 min_turn_radps 左右擺動
        cmd, _ = self.ta.step(obs(0.0, [], Pose2D(0.0, 0.0, 0.02)))
        self.assertEqual(cmd.w_radps, 0.0)
        cmd, _ = self.ta.step(obs(0.1, [], Pose2D(0.0, 0.0, -0.3)))
        self.assertGreater(cmd.w_radps, 0.0)

    def test_centered_and_close_succeeds(self):
        cmd, st = self.ta.step(obs(0.0, [det(325, 0.24)]))
        self.assertEqual(st, BehaviorStatus.SUCCEEDED)
        self.assertEqual((cmd.v_mps, cmd.w_radps), (0.0, 0.0))

    def test_close_but_not_centered_keeps_turning(self):
        cmd, st = self.ta.step(obs(0.0, [det(420, 0.2)]))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        self.assertEqual(cmd.v_mps, 0.0)
        self.assertLess(cmd.w_radps, 0)

    def test_no_depth_only_turns(self):
        cmd, st = self.ta.step(obs(0.0, [det(320, None)]))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        self.assertEqual(cmd.v_mps, 0.0)

    def test_missing_distance_uses_last_range_minus_odometry(self):
        # 量到 1.0 m 後一幀沒有距離：用 1.0 − 走過的 0.1 m 繼續前進，不停下
        self.ta.step(obs(0.0, [det(320, 1.0)]))
        cmd, st = self.ta.step(obs(0.1, [det(320, None)], Pose2D(0.1, 0.0, 0.0)))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        self.assertGreater(cmd.v_mps, 0.0)
        # 估計已到 grasp_distance_m（1.0 − 0.8 = 0.2 ≤ 0.25）：停下等量到的距離，不 SUCCEEDED
        cmd, st = self.ta.step(obs(0.2, [det(320, None)], Pose2D(0.8, 0.0, 0.0)))
        self.assertEqual((cmd.v_mps, st), (0.0, BehaviorStatus.RUNNING))
        _, st = self.ta.step(obs(0.3, [det(320, 0.2)], Pose2D(0.8, 0.0, 0.0)))
        self.assertEqual(st, BehaviorStatus.SUCCEEDED)

    def test_reset_forgets_last_range(self):
        # 負對照：reset 後沒有量過距離，沒有距離時不前進
        self.ta.step(obs(0.0, [det(320, 1.0)]))
        self.ta.reset(Pose2D(1.5, 0.0, 0.0))
        cmd, _ = self.ta.step(obs(0.1, [det(320, None)]))
        self.assertEqual(cmd.v_mps, 0.0)

    def test_other_labels_are_ignored(self):
        cmd, st = self.ta.step(obs(0.0, [det(320, 0.2, label="red_bar")]))
        self.assertEqual(st, BehaviorStatus.RUNNING)  # 沒看到 coke_can，不能算成功

    def test_picks_nearest_target(self):
        cmd, _ = self.ta.step(obs(0.0, [det(100, 2.0), det(500, 0.8)]))
        self.assertLess(cmd.w_radps, 0)  # 跟著右邊較近的那個

    def test_lost_after_timeout(self):
        self.ta.step(obs(0.0, [det(320, 1.0)]))
        _, st = self.ta.step(obs(1.9, []))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        cmd, st = self.ta.step(obs(2.1, []))
        self.assertEqual(st, BehaviorStatus.FAILED)
        self.assertEqual((cmd.v_mps, cmd.w_radps), (0.0, 0.0))

    def test_lost_timer_starts_at_first_step(self):
        _, st = self.ta.step(obs(100.0, []))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        _, st = self.ta.step(obs(102.5, []))
        self.assertEqual(st, BehaviorStatus.FAILED)

    def test_unseen_target_turns_towards_remembered_position(self):
        self.ta.reset(Pose2D(0.0, 1.0, 0.0))  # 目標在車子左邊
        cmd, _ = self.ta.step(obs(0.0, []))
        self.assertGreater(cmd.w_radps, 0)
        self.assertEqual(cmd.v_mps, 0.0)

    def test_reset_clears_lost_timer(self):
        self.ta.step(obs(0.0, []))
        self.ta.reset(Pose2D(1.0, 0.0, 0.0))
        _, st = self.ta.step(obs(5.0, []))
        self.assertEqual(st, BehaviorStatus.RUNNING)

    def test_small_turn_is_raised_to_min_turn(self):
        # 誤差 0.08（剛超出 0.05 的容許值）：比例控制只給 0.08 rad/s，要提高到 min_turn_radps 0.1
        cmd, _ = self.ta.step(obs(0.0, [det(320 + 0.08 * 320, 1.0)]))
        self.assertAlmostEqual(cmd.w_radps, -0.1)

    def test_invalid_min_turn_raises(self):
        with self.assertRaises(ValueError):
            TargetApproach(replace(PARAMS, min_turn_radps=1.0))

    def test_accepts_any_of_target_labels(self):
        ta = TargetApproach(replace(PARAMS, target_labels=["purple_panda_figure", "black_bear"]))
        ta.reset(Pose2D(1.0, 0.0, 0.0))
        cmd, _ = ta.step(obs(0.0, [det(320, 1.0, label="black_bear")]))
        self.assertGreater(cmd.v_mps, 0)

    def test_empty_labels_or_negative_blind_raise(self):
        with self.assertRaises(ValueError):
            TargetApproach(replace(PARAMS, target_labels=[]))
        with self.assertRaises(ValueError):
            TargetApproach(replace(PARAMS, blind_forward_m=-0.1))

    def test_step_before_reset_raises(self):
        with self.assertRaises(RuntimeError):
            TargetApproach(PARAMS).step(obs(0.0, []))


class BlindForwardTest(unittest.TestCase):
    def setUp(self):
        self.ta = TargetApproach(BLIND)
        self.ta.reset(Pose2D(1.0, 0.0, 0.0))

    def align(self):
        cmd, st = self.ta.step(obs(0.0, [det(322, 0.44)], Pose2D(0.0, 0.0, 0.0)))
        self.assertEqual(st, BehaviorStatus.RUNNING)  # 對位完成，進入盲走（還沒成功）
        self.assertGreater(cmd.v_mps, 0)
        self.assertEqual(cmd.w_radps, 0.0)

    def test_drives_straight_without_detections_then_succeeds(self):
        self.align()
        cmd, st = self.ta.step(obs(1.0, [], Pose2D(0.1, 0.0, 0.0)))   # 目標被擋住，不算失去目標
        self.assertEqual(st, BehaviorStatus.RUNNING)
        self.assertEqual((cmd.w_radps > 0, cmd.v_mps > 0), (False, True))
        cmd, st = self.ta.step(obs(2.0, [det(100, 1.0)], Pose2D(0.25, 0.0, 0.0)))  # 盲走時不理會偵測
        self.assertEqual(st, BehaviorStatus.SUCCEEDED)
        self.assertEqual((cmd.v_mps, cmd.w_radps), (0.0, 0.0))

    def test_blocked_blind_walk_times_out(self):
        self.align()
        _, st = self.ta.step(obs(5.0, [], Pose2D(0.05, 0.0, 0.0)))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        cmd, st = self.ta.step(obs(12.0, [], Pose2D(0.05, 0.0, 0.0)))  # 0.25 / 0.05 × 2 + 1 = 11 s
        self.assertEqual(st, BehaviorStatus.FAILED)
        self.assertEqual((cmd.v_mps, cmd.w_radps), (0.0, 0.0))

    def test_blind_walk_counts_odometry_not_map_jumps(self):
        # 實車 2026-12-20 field_task1 第一次夾取（bag field_task1_20261220_091204，22.0–24.2 s）：
        # map 位姿 (0.910, 0.470) → (0.985, 0.587) 走了 0.139 m（含 AMCL 修正 5.3 cm），odom 只走 1.078 → 1.180。
        ta = TargetApproach(replace(BLIND, blind_forward_m=0.14))
        ta.reset(Pose2D(1.4, 0.8, 0.0))
        _, st = ta.step(obs(22.0, [det(322, 0.44)], Pose2D(0.910, 0.470, 0.4), Pose2D(1.078, -0.028, 0.0)))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        cmd, st = ta.step(obs(24.2, [], Pose2D(0.985, 0.587, 0.4), Pose2D(1.180, -0.013, 0.0)))
        self.assertEqual(st, BehaviorStatus.RUNNING)   # odom 才 0.10 m，還要繼續走
        self.assertGreater(cmd.v_mps, 0.0)
        _, st = ta.step(obs(25.0, [], Pose2D(0.985, 0.587, 0.4), Pose2D(1.220, -0.010, 0.0)))
        self.assertEqual(st, BehaviorStatus.SUCCEEDED)  # odom 0.142 m ≥ 0.14

    def test_blind_walk_without_odometry_uses_map_pose(self):
        # 負對照：沒有 odom_pose（模擬、TF 查不到）時照舊用 map 位姿。同一組 map 數字走了 0.139 m，
        # 門檻取 0.13（bag 每 0.5 s 取樣，實車停下時 map 位移已達 0.14）：map 跳動直接算成前進而結束盲走
        ta = TargetApproach(replace(BLIND, blind_forward_m=0.13))
        ta.reset(Pose2D(1.4, 0.8, 0.0))
        ta.step(obs(22.0, [det(322, 0.44)], Pose2D(0.910, 0.470, 0.4)))
        _, st = ta.step(obs(24.2, [], Pose2D(0.985, 0.587, 0.4)))
        self.assertEqual(st, BehaviorStatus.SUCCEEDED)  # map 跳動被算成前進：舊行為，模擬沒有 AMCL 修正所以不受影響

    def test_missing_distance_estimate_uses_odometry(self):
        # 沒有距離的那幀：估計值用 odom 走的 0.1 m，不理會 map 位姿跳 0.5 m
        ta = TargetApproach(PARAMS)
        ta.reset(Pose2D(1.0, 0.0, 0.0))
        ta.step(obs(0.0, [det(320, 1.0)], Pose2D(0.0, 0.0, 0.0), Pose2D(5.0, 5.0, 0.0)))
        cmd, st = ta.step(obs(0.1, [det(320, None)], Pose2D(0.6, 0.0, 0.0), Pose2D(5.1, 5.0, 0.0)))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        self.assertGreater(cmd.v_mps, 0.0)   # 估計 0.9 m > 0.25：繼續前進（用 map 會估成 0.4 m）
        cmd, st = ta.step(obs(0.2, [det(320, None)], Pose2D(0.6, 0.0, 0.0), Pose2D(5.8, 5.0, 0.0)))
        self.assertEqual((cmd.v_mps, st), (0.0, BehaviorStatus.RUNNING))   # odom 走 0.8 m：估計 0.2 m，停下等量測

    def test_reset_leaves_blind_walk(self):
        self.align()
        self.ta.reset(Pose2D(1.0, 0.0, 0.0))
        cmd, _ = self.ta.step(obs(1.0, [], Pose2D(0.0, 0.0, 0.0)))
        self.assertEqual(cmd.v_mps, 0.0)  # 回到對位：看不到目標時只轉不走


class ClosedLoopTest(unittest.TestCase):
    """差速車＋針孔相機（640 寬、水平視角 70°），10 Hz。"""

    FX = (W / 2) / math.tan(math.radians(35))

    def simulate(self, start: Pose2D, target=(1.5, 0.0), max_steps=600, params=PARAMS, deadband_radps=0.0,
                 occluded_within_m=0.0, range_every=1):
        """deadband_radps：模擬實車馬達死區，|w| 小於這個值時車子不轉。
        occluded_within_m：目標比這個距離近時被夾爪擋住、偵測不到（Unity 實測現象）。
        range_every：每幾幀才有距離（Unity 實測約一半的影像配不到深度 → 2）。
        self.stopped_far 記錄目標還遠（> grasp_distance_m + 0.1）時停下不前進的步數。"""
        self.stopped_far = 0
        ta = TargetApproach(params)
        ta.reset(Pose2D(target[0], target[1], 0.0))
        x, y, yaw = start.x, start.y, start.yaw
        dt = 0.1
        for k in range(max_steps):
            dx, dy = target[0] - x, target[1] - y
            # 目標在相機座標：前方距離 z、向右的橫向距離 lateral
            z = dx * math.cos(yaw) + dy * math.sin(yaw)
            lateral = dx * math.sin(yaw) - dy * math.cos(yaw)
            dets = []
            if z > max(0.05, occluded_within_m):
                u = W / 2 + self.FX * lateral / z
                if 0 <= u <= W:
                    dets = [det(u, z if k % range_every == 0 else None)]
            cmd, st = ta.step(obs(k * dt, dets, Pose2D(x, y, yaw)))
            if dets and cmd.v_mps == 0.0 and z > params.grasp_distance_m + 0.1:
                self.stopped_far += 1
            if st is not BehaviorStatus.RUNNING:
                return st, z, lateral
            yaw += (cmd.w_radps if abs(cmd.w_radps) >= deadband_radps else 0.0) * dt
            x += cmd.v_mps * math.cos(yaw) * dt
            y += cmd.v_mps * math.sin(yaw) * dt
        return BehaviorStatus.RUNNING, None, None

    def test_converges_from_several_starts(self):
        starts = [Pose2D(0.0, 0.0, 0.0), Pose2D(0.0, 0.3, -0.3), Pose2D(0.2, -0.4, 0.5),
                  Pose2D(0.0, 0.0, math.radians(60))]  # 最後一個：一開始目標在視野外
        for s in starts:
            with self.subTest(start=s):
                st, z, lateral = self.simulate(s)
                self.assertEqual(st, BehaviorStatus.SUCCEEDED)
                self.assertLessEqual(z, PARAMS.grasp_distance_m)
                self.assertLess(abs(lateral), 0.03)

    def test_half_frames_without_distance_do_not_stop_the_robot(self):
        # 正對目標、一半的幀沒有距離：一路前進不停（只有第一幀前沒量過距離），最後成功
        st, z, _ = self.simulate(Pose2D(0.0, 0.0, 0.0), range_every=2)
        self.assertEqual(st, BehaviorStatus.SUCCEEDED)
        self.assertLessEqual(z, PARAMS.grasp_distance_m)
        self.assertEqual(self.stopped_far, 0)

    def test_motor_deadband_needs_min_turn(self):
        # 負對照：馬達死區 0.15 rad/s、min_turn_radps 關掉（0）時，車子停在差一點置中的地方，永遠不會成功
        no_min = replace(PARAMS, min_turn_radps=0.0)
        st, _, _ = self.simulate(Pose2D(0.0, 0.3, -0.3), params=no_min, deadband_radps=0.15)
        self.assertEqual(st, BehaviorStatus.RUNNING)
        # min_turn_radps 高於死區時可以完成對位
        with_min = replace(PARAMS, min_turn_radps=0.2)
        for s in (Pose2D(0.0, 0.3, -0.3), Pose2D(0.0, 0.0, math.radians(30))):
            with self.subTest(start=s):
                st, z, lateral = self.simulate(s, params=with_min, deadband_radps=0.15)
                self.assertEqual(st, BehaviorStatus.SUCCEEDED)
                self.assertLess(abs(lateral), 0.03)

    def test_blind_forward_finishes_behind_gripper_occlusion(self):
        # 目標在 0.35 m 內被夾爪擋住：0.45 m 對位完成，盲走 0.25 m，最後停在約 0.20 m
        for s in (Pose2D(0.0, 0.3, -0.3), Pose2D(0.0, 0.0, math.radians(30))):
            with self.subTest(start=s):
                st, z, lateral = self.simulate(s, params=BLIND, occluded_within_m=0.35)
                self.assertEqual(st, BehaviorStatus.SUCCEEDED)
                self.assertAlmostEqual(z, 0.20, delta=0.02)
                self.assertLess(abs(lateral), 0.03)

    def test_negative_control_without_blind_walk_occlusion_fails(self):
        # 負對照：不盲走、要靠近到 0.25 m 才算對位完成，但 0.35 m 內就看不到 → 永遠到不了，最後 FAILED
        st, _, _ = self.simulate(Pose2D(0.0, 0.3, -0.3), params=PARAMS, occluded_within_m=0.35)
        self.assertEqual(st, BehaviorStatus.FAILED)

    def test_target_behind_robot_is_lost(self):
        st, _, _ = self.simulate(Pose2D(2.5, 0.0, 0.0), max_steps=100)
        # 目標在正後方：要轉約 2.5 rad 才進入 ±35° 視野，以 0.6 rad/s 上限約需 4.2 s，
        # 超過 lost_timeout_s（2 s），所以是 FAILED（MissionNode 交給 RECOVERY）。
        self.assertEqual(st, BehaviorStatus.FAILED)


if __name__ == "__main__":
    unittest.main()
