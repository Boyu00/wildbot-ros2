"""common/behaviors/door.py 的單元測試。

除了逐步檢查各階段，還有一個閉迴路測試：用差速車運動學與針孔相機產生門把框，
確認從不同起點（太遠、太近、偏一邊）都能對位到放手臂的位置並走完開門流程。
這只驗證控制邏輯，不取代 Unity（S09）與實車（M04）實測。
"""
import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from common.behaviors.door import (ABOVE_HANDLE, HOME, PRESS_HANDLE,  # noqa: E402
                                   DoorOpening, DoorParams)
from common.types import BehaviorStatus, Detection, Observation, Pose2D  # noqa: E402

W = 640
PARAMS = DoorParams(handle_label="red_bar", press_distance_m=0.40, distance_tolerance_m=0.02,
                    center_tolerance=0.05, aim_x=0.0, lost_timeout_s=2.0, min_turn_radps=0.0,
                    arm_settle_s=1.0, creep_max_m=0.0, push_speed_mps=0.1, push_time_s=2.0, timeout_s=60.0)
DT = 0.1


def obs(t, dets, pose=Pose2D(0.0, 0.0, 0.0)):
    return Observation(stamp_s=t, pose=pose, front_min_m=0.5, rear_min_m=9.0,
                       detections=dets, image_width=W)


def det(center_x, distance, label="red_bar", width=60.0):
    return Detection(label, 0.9, (center_x - width / 2, 200.0, center_x + width / 2, 230.0), distance)


def run_until_phase_change(door, t, dets, max_ticks=10):
    """送同一組偵測直到 arm_pose 出現，回傳 (cmd, status, t)。"""
    for _ in range(max_ticks):
        cmd, st = door.step(obs(t, dets))
        t += DT
        if cmd.arm_pose is not None or st is not BehaviorStatus.RUNNING:
            return cmd, st, t
    raise AssertionError("沒有離開對位階段")


class ParamsTest(unittest.TestCase):
    def test_rejects_bad_params(self):
        for bad in (dict(press_distance_m=0.0), dict(distance_tolerance_m=0.5), dict(aim_x=1.5),
                    dict(handle_label=""), dict(arm_settle_s=-1.0), dict(min_turn_radps=2.0),
                    dict(push_time_s=0.0), dict(creep_max_m=-0.1), dict(retreat_s=-1.0)):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                DoorOpening(replace(PARAMS, **bad))


class MissionConfigTest(unittest.TestCase):
    def test_mission_yaml_door_params_sim_loads(self):
        # MissionNode 用 DoorParams(**yaml) 建 DoorOpening；欄位名稱或數值錯了要在這裡就失敗
        import yaml
        path = Path(__file__).resolve().parents[1] / "ros2" / "wildbot_team_ros" / "config" / "mission.yaml"
        params = yaml.safe_load(path.read_text(encoding="utf-8"))["mission_node"]["ros__parameters"]
        text = params["door_params_sim"]
        self.assertTrue(text, "mission.yaml 的 door_params_sim 還沒填（S09）")
        DoorOpening(DoorParams(**yaml.safe_load(text)))


class AlignTest(unittest.TestCase):
    def setUp(self):
        self.door = DoorOpening(PARAMS)

    def test_handle_on_right_turns_right(self):
        cmd, st = self.door.step(obs(0.0, [det(500, 0.6)]))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        self.assertLess(cmd.w_radps, 0)
        self.assertIsNone(cmd.arm_pose)

    def test_far_and_centered_drives_forward(self):
        cmd, _ = self.door.step(obs(0.0, [det(320, 0.8)]))
        self.assertGreater(cmd.v_mps, 0)
        self.assertEqual(cmd.w_radps, 0.0)

    def test_too_close_backs_up(self):
        # 太近時夾爪會撞到門把球端（S06 實測），要後退
        cmd, _ = self.door.step(obs(0.0, [det(320, 0.30)]))
        self.assertLess(cmd.v_mps, 0)
        self.assertFalse(cmd.contact_mode)

    def test_slightly_far_and_nearly_centered_still_moves(self):
        # S09 m6b（Unity）：距離 0.423（超出容差 3 mm）、水平誤差 0.045 時算出 0.014 m/s，車動不了卡 34 s
        cmd, _ = self.door.step(obs(0.0, [det(320 + 0.045 * W / 2, 0.423)]))
        self.assertGreaterEqual(cmd.v_mps, 0.02)

    def test_slightly_close_and_nearly_centered_backs_at_min_speed(self):
        cmd, _ = self.door.step(obs(0.0, [det(320 - 0.045 * W / 2, 0.377)]))
        self.assertLessEqual(cmd.v_mps, -0.02)

    def test_far_off_center_only_turns(self):
        cmd, _ = self.door.step(obs(0.0, [det(620, 0.8)]))
        self.assertEqual(cmd.v_mps, 0.0)
        self.assertNotEqual(cmd.w_radps, 0.0)

    def test_aim_x_shifts_setpoint(self):
        # aim_x = 0.3：框中心在影像右邊 0.3 才算對準；框在正中間時要左轉
        door = DoorOpening(replace(PARAMS, aim_x=0.3))
        cmd, _ = door.step(obs(0.0, [det(320, 0.4)]))
        self.assertGreater(cmd.w_radps, 0)
        cmd, _, _ = run_until_phase_change(door, 0.1, [det(320 + 0.3 * 320, 0.4)])
        self.assertEqual(cmd.arm_pose, ABOVE_HANDLE)

    def test_min_turn_applied(self):
        door = DoorOpening(replace(PARAMS, min_turn_radps=0.2))
        cmd, _ = door.step(obs(0.0, [det(345, 0.4)]))   # 誤差 0.078 → 增益算出 0.078 rad/s
        self.assertAlmostEqual(cmd.w_radps, -0.2)

    def test_needs_consecutive_ticks_in_range(self):
        cmd, _ = self.door.step(obs(0.0, [det(320, 0.40)]))
        self.assertIsNone(cmd.arm_pose)
        self.assertEqual((cmd.v_mps, cmd.w_radps), (0.0, 0.0))
        self.door.step(obs(0.1, [det(320, 0.45)]))   # 中途跑出容許範圍，重新計數
        self.door.step(obs(0.2, [det(320, 0.40)]))
        cmd, _ = self.door.step(obs(0.3, [det(320, 0.40)]))
        self.assertIsNone(cmd.arm_pose)
        cmd, _ = self.door.step(obs(0.4, [det(320, 0.40)]))
        self.assertEqual(cmd.arm_pose, ABOVE_HANDLE)

    def test_ignores_other_labels(self):
        cmd, _ = self.door.step(obs(0.0, [det(500, 0.4, label="purple_panda_figure")]))
        self.assertEqual((cmd.v_mps, cmd.w_radps), (0.0, 0.0))

    def test_picks_nearest_handle(self):
        cmd, _ = self.door.step(obs(0.0, [det(100, 1.5), det(500, 0.6)]))
        self.assertLess(cmd.w_radps, 0)

    def test_lost_handle_fails_after_timeout(self):
        cmd, st = self.door.step(obs(0.0, []))
        self.assertEqual((cmd.v_mps, cmd.w_radps, st), (0.0, 0.0, BehaviorStatus.RUNNING))
        _, st = self.door.step(obs(1.9, []))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        cmd, st = self.door.step(obs(2.1, []))
        self.assertEqual(st, BehaviorStatus.FAILED)
        self.assertIsNone(cmd.arm_pose)   # 手臂沒動過，不用收

    def test_seen_without_distance_only_turns_then_fails(self):
        cmd, st = self.door.step(obs(0.0, [det(500, None)]))
        self.assertEqual(cmd.v_mps, 0.0)
        self.assertLess(cmd.w_radps, 0)
        _, st = self.door.step(obs(2.1, [det(320, None)]))
        self.assertEqual(st, BehaviorStatus.FAILED)

    def test_rejects_zero_image_width(self):
        with self.assertRaises(ValueError):
            self.door.step(Observation(0.0, Pose2D(0, 0, 0), 1.0, 1.0))


class SequenceTest(unittest.TestCase):
    def test_full_sequence(self):
        door = DoorOpening(PARAMS)
        aligned = [det(320, 0.40)]
        cmd, st, t = run_until_phase_change(door, 0.0, aligned)
        self.assertEqual((cmd.arm_pose, st), (ABOVE_HANDLE, BehaviorStatus.RUNNING))

        held = ABOVE_HANDLE   # 手臂目前的姿態（arm_pose 是 None 時維持上一個）
        seen, sent = [], []
        while True:
            cmd, st = door.step(obs(t, []))   # 手臂放下後看不到門把也不影響
            if cmd.arm_pose is not None:
                held = cmd.arm_pose
                sent.append(cmd.arm_pose)
            seen.append((held, cmd.v_mps, cmd.contact_mode, cmd.arm_pose))
            t += DT
            if st is not BehaviorStatus.RUNNING:
                break
        self.assertEqual(st, BehaviorStatus.SUCCEEDED)
        self.assertEqual((cmd.v_mps, cmd.w_radps, cmd.contact_mode), (0.0, 0.0, False))
        # 每個姿態只在換階段時送一次：PRESS_HANDLE → HOME（放開門把）→ HOME（後退後再確認一次）
        self.assertEqual(sent, [PRESS_HANDLE, HOME, HOME])

        press_i = next(i for i, s in enumerate(seen) if s[3] == PRESS_HANDLE)
        lift_i = next(i for i, s in enumerate(seen) if s[3] == HOME)
        # 停在 ABOVE_HANDLE 的時間 ≈ arm_settle_s，期間不動
        above = seen[:press_i]
        self.assertTrue(all(s[1] == 0.0 and not s[2] for s in above))
        # seen 從進入 ABOVE 的下一次 step 開始（RosIO 已等手臂做完），從那裡起算剛好 arm_settle_s
        self.assertAlmostEqual(len(above) * DT, PARAMS.arm_settle_s, places=5)
        # 前推只在壓住門把時，contact_mode=True，總時間 ≈ push_time_s
        pushing = [s for s in seen if s[1] > 0]
        self.assertTrue(all(s[0] == PRESS_HANDLE and s[2] for s in pushing))
        self.assertAlmostEqual(len(pushing) * DT, PARAMS.push_time_s, delta=DT + 1e-9)
        self.assertTrue(all(s[1] == PARAMS.push_speed_mps for s in pushing))
        # 前推前先壓住等 arm_settle_s（含換姿態那一次）
        first_push = next(i for i, s in enumerate(seen) if s[1] > 0)
        self.assertAlmostEqual((first_push - press_i) * DT, PARAMS.arm_settle_s + DT, delta=DT + 1e-9)
        self.assertTrue(all(s[1] == 0.0 for s in seen[press_i:first_push]))
        # 推完收到 HOME、停住等 arm_settle_s，再後退約 2 s，最後停住再等 arm_settle_s
        after = seen[lift_i:]
        first_back = next(i for i, s in enumerate(after) if s[1] < 0)
        retreat = [s for s in after if s[1] < 0]
        self.assertAlmostEqual(first_back * DT, PARAMS.arm_settle_s + DT, delta=DT + 1e-9)
        self.assertTrue(all(s[1] == 0.0 for s in after[:first_back]))
        self.assertTrue(all(s[0] == HOME and not s[2] for s in retreat))
        self.assertAlmostEqual(len(retreat) * DT, 2.0, delta=DT + 1e-9)
        self.assertTrue(all(s[1] == 0.0 for s in after[first_back + len(retreat):]))

    def test_retreat_not_blocked_by_arm_retry(self):
        # 推完 HOME 被門擋住時，RosIO 會在下一次帶 arm_pose 的 send 重送並阻塞、不送底盤速度（M05）。
        # 後退期間 arm_pose 必須是 None，後退速度才送得出去（Unity 2026-12-11 第四輪實測）。
        door = DoorOpening(PARAMS)
        _, _, t = run_until_phase_change(door, 0.0, [det(320, 0.40)])
        backing = []
        st = BehaviorStatus.RUNNING
        while st is BehaviorStatus.RUNNING:
            cmd, st = door.step(obs(t, []))
            if cmd.v_mps < 0:
                backing.append(cmd)
            if cmd.v_mps != 0 or cmd.contact_mode:
                self.assertIsNone(cmd.arm_pose, "動底盤的那一次不可帶 arm_pose")
            t += DT
        self.assertTrue(backing)

    def test_arm_move_time_not_counted_in_settle(self):
        # RosIO.send 換姿態時會阻塞到手臂做完（Unity 約 5 s），下一次 step 的時間戳會跳很多；
        # arm_settle_s 要從手臂做完之後才開始算，不能被移動時間吃掉
        door = DoorOpening(PARAMS)
        cmd, _, t = run_until_phase_change(door, 0.0, [det(320, 0.40)])
        self.assertEqual(cmd.arm_pose, ABOVE_HANDLE)
        t += 5.0                                    # 手臂移動 5 s
        cmd, _ = door.step(obs(t, []))
        self.assertEqual((cmd.arm_pose, cmd.v_mps), (None, 0.0))   # 剛到位，還要再等 arm_settle_s
        cmd, _ = door.step(obs(t + PARAMS.arm_settle_s - 0.05, []))
        self.assertEqual((cmd.arm_pose, cmd.v_mps), (None, 0.0))
        cmd, _ = door.step(obs(t + PARAMS.arm_settle_s, []))
        self.assertEqual(cmd.arm_pose, PRESS_HANDLE)
        t += PARAMS.arm_settle_s + 5.0               # 壓把也移動 5 s
        cmd, _ = door.step(obs(t, []))
        self.assertEqual((cmd.arm_pose, cmd.v_mps), (None, 0.0))
        cmd, _ = door.step(obs(t + PARAMS.arm_settle_s, []))
        self.assertEqual((cmd.arm_pose, cmd.v_mps, cmd.contact_mode), (None, PARAMS.push_speed_mps, True))

    def test_push_phase_does_not_need_camera(self):
        door = DoorOpening(PARAMS)
        _, _, t = run_until_phase_change(door, 0.0, [det(320, 0.40)])
        cmd, st = door.step(Observation(t, Pose2D(0, 0, 0), 0.3, 9.0))   # image_width = 0
        self.assertEqual(st, BehaviorStatus.RUNNING)

    def test_timeout_after_arm_down_returns_home(self):
        door = DoorOpening(replace(PARAMS, timeout_s=3.0))
        _, _, t = run_until_phase_change(door, 0.0, [det(320, 0.40)])
        cmd = st = None
        while st is not BehaviorStatus.FAILED:
            cmd, st = door.step(obs(t, []))
            t += DT
            self.assertLess(t, 5.0)
        self.assertEqual(cmd.arm_pose, HOME)
        self.assertEqual((cmd.v_mps, cmd.contact_mode), (0.0, False))

    def test_timeout_while_aligning(self):
        door = DoorOpening(replace(PARAMS, timeout_s=1.0))
        t, st = 0.0, BehaviorStatus.RUNNING
        while st is BehaviorStatus.RUNNING:
            _, st = door.step(obs(t, [det(500, 0.8)]))   # 一直看得到但對不準（不會走到）
            t += DT
            self.assertLess(t, 2.0)
        self.assertEqual(st, BehaviorStatus.FAILED)

    def test_reset_restarts(self):
        door = DoorOpening(PARAMS)
        run_until_phase_change(door, 0.0, [det(320, 0.40)])
        door.reset()
        cmd, st = door.step(obs(100.0, [det(500, 0.8)]))
        self.assertIsNone(cmd.arm_pose)
        self.assertEqual(st, BehaviorStatus.RUNNING)


class CreepTest(unittest.TestCase):
    """放下 ABOVE_HANDLE 後慢慢前進，用 front_min_m 判斷碰到門把（Unity 2026-12-10 實測後加入）。"""

    def setUp(self):
        self.p = replace(PARAMS, creep_max_m=0.15)
        self.door = DoorOpening(self.p)
        _, _, t = run_until_phase_change(self.door, 0.0, [det(320, 0.40)])
        for _ in range(int(self.p.arm_settle_s / DT)):   # ABOVE 等 arm_settle_s
            cmd, _ = self.door.step(self.obs(t, 0.33))
            self.assertEqual((cmd.arm_pose, cmd.v_mps), (None, 0.0))
            t += DT
        self.t = t

    def obs(self, t, front):
        o = obs(t, [])
        o.front_min_m = front
        return o

    def test_creeps_with_arm_above_in_contact_mode(self):
        cmd, st = self.door.step(self.obs(self.t, 0.33))
        self.assertEqual(st, BehaviorStatus.RUNNING)
        self.assertIsNone(cmd.arm_pose)     # 維持 ABOVE_HANDLE，不重送
        self.assertGreater(cmd.v_mps, 0)
        self.assertTrue(cmd.contact_mode)   # 門前很近，SafetyGate 不可擋

    def test_stall_backs_off_then_presses(self):
        t, front = self.t, 0.33
        while front > 0.21:                 # 每次 step 前進 3 mm，直到 0.21 m 被頂住
            cmd, _ = self.door.step(self.obs(t, front))
            self.assertGreater(cmd.v_mps, 0)
            front -= 0.003
            t += DT
        moving = []
        for _ in range(40):
            cmd, _ = self.door.step(self.obs(t, front))   # 被頂住：front 不再下降
            moving.append(cmd)
            t += DT
            if cmd.arm_pose == PRESS_HANDLE:
                break
        self.assertEqual(moving[-1].arm_pose, PRESS_HANDLE)
        backoff = [c for c in moving if c.v_mps < 0]
        self.assertTrue(backoff, "碰到後要先後退")
        self.assertTrue(all(c.arm_pose is None and not c.contact_mode for c in backoff))
        # 不進展約 _STALL_S（1 s）才判斷碰到；後退約 0.8 s
        forward_after_stall = [c for c in moving if c.v_mps > 0]
        self.assertAlmostEqual(len(forward_after_stall) * DT, 1.0, delta=2 * DT)
        self.assertAlmostEqual(len(backoff) * DT, 0.8, delta=2 * DT)

    def test_slow_progress_is_not_contact(self):
        # 每秒只前進 7 mm（> 5 mm）不算碰到
        t, front = self.t, 0.33
        for _ in range(50):
            cmd, _ = self.door.step(self.obs(t, front))
            self.assertGreater(cmd.v_mps, 0)
            front -= 0.0007
            t += DT

    def test_creep_limit_goes_to_press_without_backoff(self):
        t, front = self.t, 0.33
        cmd = None
        while front > 0.33 - self.p.creep_max_m - 0.01:
            cmd, _ = self.door.step(self.obs(t, front))
            if cmd.arm_pose == PRESS_HANDLE:
                break
            front -= 0.005
            t += DT
        self.assertEqual(cmd.arm_pose, PRESS_HANDLE)
        self.assertAlmostEqual(0.33 - front, self.p.creep_max_m, delta=0.006)

    def test_no_scan_fails_and_retracts(self):
        cmd, st = self.door.step(self.obs(self.t, math.inf))
        self.assertEqual((cmd.arm_pose, st), (HOME, BehaviorStatus.FAILED))


class PressRetryTest(unittest.TestCase):
    """前推時車沒前進＝門把沒壓下，抬起重壓；推完可設定不後退（S09 2026-12-17 Unity 實測後加入）。

    底盤用一維運動學模擬：odom x 依送出的 v 積分；被擋住的那幾次前推，PRESS_HANDLE 時前進速度歸零
    （stall_after_s 之後歸零，模擬 Unity a2：前 1 s 還會前進 0.07 m 才卡住）。
    """

    P = replace(PARAMS, push_time_s=6.0, creep_max_m=0.15)

    def drive(self, params, blocked_pushes=0, stall_after_s=0.0, max_s=200.0):
        door = DoorOpening(params)
        _, _, t = run_until_phase_change(door, 0.0, [det(320, 0.40)])
        held, x, push_no, push_t0 = ABOVE_HANDLE, 0.0, 0, None
        sent, log = [], []
        while t < max_s:
            o = Observation(stamp_s=t, pose=Pose2D(x, 0.0, 0.0), front_min_m=0.30, rear_min_m=9.0,
                            detections=[], image_width=W)
            cmd, st = door.step(o)
            if cmd.arm_pose is not None:
                held = cmd.arm_pose
                sent.append(cmd.arm_pose)
                if cmd.arm_pose == PRESS_HANDLE:
                    push_no += 1
                    push_t0 = None
            log.append((held, cmd.v_mps, cmd.contact_mode, push_no))
            v = cmd.v_mps
            if held == PRESS_HANDLE and v > 0:
                push_t0 = t if push_t0 is None else push_t0
                if push_no <= blocked_pushes and t - push_t0 >= stall_after_s:
                    v = 0.0   # 門還鎖著，車被擋住
            x += v * DT
            t += DT
            if st is not BehaviorStatus.RUNNING:
                return st, cmd, sent, log
        self.fail("沒有結束")

    def test_press_ok_path_unchanged_with_retreat(self):
        st, cmd, sent, log = self.drive(self.P)
        self.assertEqual(st, BehaviorStatus.SUCCEEDED)
        self.assertEqual(sent, [PRESS_HANDLE, HOME, HOME])   # 沒有重壓（ABOVE_HANDLE 沒再送）
        pushing = [s for s in log if s[0] == PRESS_HANDLE and s[1] > 0]
        self.assertAlmostEqual(len(pushing) * DT, self.P.push_time_s, delta=DT + 1e-9)
        retreat = [s for s in log if s[0] == HOME and s[1] < 0]
        self.assertAlmostEqual(len(retreat) * DT, 2.0, delta=DT + 1e-9)

    def test_retreat_zero_never_backs_after_push(self):
        st, cmd, sent, log = self.drive(replace(self.P, retreat_s=0.0))
        self.assertEqual(st, BehaviorStatus.SUCCEEDED)
        self.assertEqual(sent, [PRESS_HANDLE, HOME, HOME])   # 第二次 HOME（RETRACT）保留
        first_push = next(i for i, s in enumerate(log) if s[0] == PRESS_HANDLE and s[1] > 0)
        self.assertTrue(all(s[1] >= 0.0 for s in log[first_push:]), "推完不可後退")
        after = [s for s in log[first_push:] if s[0] == HOME]
        self.assertTrue(after and all(s[1] == 0.0 and not s[2] for s in after))

    def test_blocked_push_releases_backs_off_and_presses_again(self):
        st, cmd, sent, log = self.drive(self.P, blocked_pushes=1)
        self.assertEqual(st, BehaviorStatus.SUCCEEDED)
        self.assertEqual(sent, [PRESS_HANDLE, ABOVE_HANDLE, PRESS_HANDLE, HOME, HOME])
        # 第一次前推約 _PUSH_CHECK_S（2 s）就放棄，不推滿 push_time_s
        first = [s for s in log if s[3] == 1 and s[0] == PRESS_HANDLE and s[1] > 0]
        self.assertAlmostEqual(len(first) * DT, 2.0, delta=2 * DT)
        # 抬起後：先後退（手臂不在 PRESS、不開 contact_mode），再以 contact_mode 慢慢貼近
        released = [s for s in log if s[3] == 1 and s[0] == ABOVE_HANDLE]
        back = [s for s in released if s[1] < 0]
        self.assertTrue(back and all(not s[2] for s in back))
        i_back = released.index(back[0])
        self.assertTrue(any(s[1] > 0 and s[2] for s in released[i_back:]), "後退後要重新貼近")
        second = [s for s in log if s[3] == 2 and s[0] == PRESS_HANDLE and s[1] > 0]
        self.assertAlmostEqual(len(second) * DT, self.P.push_time_s, delta=DT + 1e-9)

    def test_push_that_stalls_after_one_second_is_retried(self):
        # Unity a2：前 1 s 前進約 0.07 m 後卡住；只看前推第 1–2 s 的位移才抓得到
        st, _, sent, _ = self.drive(self.P, blocked_pushes=1, stall_after_s=0.8)
        self.assertEqual(st, BehaviorStatus.SUCCEEDED)
        self.assertEqual(sent.count(PRESS_HANDLE), 2)

    def test_three_blocked_pushes_fail_with_arm_home(self):
        st, cmd, sent, log = self.drive(self.P, blocked_pushes=3)
        self.assertEqual(st, BehaviorStatus.FAILED)
        self.assertEqual(cmd.arm_pose, HOME)
        self.assertEqual((cmd.v_mps, cmd.contact_mode), (0.0, False))
        self.assertEqual(sent, [PRESS_HANDLE, ABOVE_HANDLE, PRESS_HANDLE, ABOVE_HANDLE, PRESS_HANDLE, HOME])

    def test_door_stops_car_late_in_push_is_not_a_retry(self):
        # 對照組：前 2 s 正常前進、之後門推到底車停住（Unity 約 4 s 後），不算壓把失敗
        p = replace(self.P, push_time_s=6.0)
        door = DoorOpening(p)
        _, _, t = run_until_phase_change(door, 0.0, [det(320, 0.40)])
        x, held, sent, push_t0 = 0.0, ABOVE_HANDLE, [], None
        st = BehaviorStatus.RUNNING
        while st is BehaviorStatus.RUNNING:
            cmd, st = door.step(Observation(stamp_s=t, pose=Pose2D(x, 0.0, 0.0), front_min_m=0.30,
                                            rear_min_m=9.0, image_width=W))
            if cmd.arm_pose is not None:
                held = cmd.arm_pose
                sent.append(cmd.arm_pose)
            if held == PRESS_HANDLE and cmd.v_mps > 0:
                push_t0 = t if push_t0 is None else push_t0
                if t - push_t0 < 2.5:
                    x += cmd.v_mps * DT
            t += DT
            self.assertLess(t, 200.0)
        self.assertEqual(st, BehaviorStatus.SUCCEEDED)
        self.assertNotIn(ABOVE_HANDLE, sent)


class ClosedLoopTest(unittest.TestCase):
    """門在 x = 1.0 m 的牆上，門把在 (1.0, 0.0)；相機在 base_link、水平視角 75°（只驗證控制邏輯）。"""

    HANDLE = (1.0, 0.0)
    HFOV = math.radians(75.0)

    def sense(self, pose, t):
        dx, dy = self.HANDLE[0] - pose.x, self.HANDLE[1] - pose.y
        bearing = math.atan2(dy, dx) - pose.yaw
        bearing = math.atan2(math.sin(bearing), math.cos(bearing))
        if abs(bearing) > self.HFOV / 2:
            return obs(t, [], pose)
        f = (W / 2) / math.tan(self.HFOV / 2)
        cx = W / 2 - f * math.tan(bearing)   # 左邊（bearing > 0）在影像左邊
        return obs(t, [det(cx, math.hypot(dx, dy))], pose)

    def run_from(self, pose):
        door = DoorOpening(PARAMS)
        t = 0.0
        for _ in range(600):
            cmd, st = door.step(self.sense(pose, t))
            if cmd.arm_pose is not None or st is not BehaviorStatus.RUNNING:
                return pose, cmd, st
            yaw = pose.yaw + cmd.w_radps * DT
            pose = Pose2D(pose.x + cmd.v_mps * DT * math.cos(yaw), pose.y + cmd.v_mps * DT * math.sin(yaw), yaw)
            t += DT
        self.fail("對位逾時")

    def test_converges_from_various_starts(self):
        starts = [Pose2D(0.2, 0.0, 0.0),            # 太遠
                  Pose2D(0.75, 0.0, 0.0),           # 太近（夾爪會撞球）
                  Pose2D(0.3, 0.1, 0.0),            # 偏左、朝前
                  Pose2D(0.4, -0.1, math.radians(-20))]
        for start in starts:
            with self.subTest(start=start):
                pose, cmd, st = self.run_from(start)
                self.assertEqual((cmd.arm_pose, st), (ABOVE_HANDLE, BehaviorStatus.RUNNING))
                dist = math.hypot(self.HANDLE[0] - pose.x, self.HANDLE[1] - pose.y)
                self.assertLessEqual(abs(dist - PARAMS.press_distance_m), PARAMS.distance_tolerance_m)
                bearing = math.atan2(self.HANDLE[1] - pose.y, self.HANDLE[0] - pose.x) - pose.yaw
                # center_tolerance 0.05 ＝ 16 px，f ≈ 417 px → 約 ±2.2°
                self.assertLess(abs(math.degrees(bearing)), 2.3)


if __name__ == "__main__":
    unittest.main()
