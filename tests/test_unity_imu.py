"""S15：模擬 IMU 換算、雜訊模型與開迴路 odom 的測試（unity_codec.py，純 Python）。

不需要 ROS 或 Unity。執行（repo 根目錄）：python -m unittest discover -s tests -v
"""
import math
import statistics
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros.unity_codec import (  # noqa: E402
    CommandedOdometry, ImuHeadingOdometry, ImuNoiseModel, UnityCodec, UnityImu)


def scan_msg(imu=None):
    msg = {
        "angleStartDegrees": -180.0, "angleStepDegrees": 90.0,
        "minRange": 0.05, "maxRange": 10.0,
        "ranges": [1.0, 1.0, 1.0, 1.0], "hits": [True] * 4,
        "odomAvailable": False,
    }
    if imu is not None:
        gyro, accel, window = imu
        msg.update(imuAvailable=True, imuGyroX=gyro[0], imuGyroY=gyro[1], imuGyroZ=gyro[2],
                   imuAccelX=accel[0], imuAccelY=accel[1], imuAccelZ=accel[2],
                   imuWindowSeconds=window)
    return msg


class ImuHeadingOdometryTest(unittest.TestCase):
    ROOT_TO_BASE = (-0.114, 0.334)  # Unity 根物件原點 → base_link（車體座標）

    @staticmethod
    def base_of(root, yaw, offset):
        c, s = math.cos(yaw), math.sin(yaw)
        return (root[0] + c * offset[0] - s * offset[1], root[1] + s * offset[0] + c * offset[1])

    def run_poses(self, steps):
        """steps：(根物件真實位置, Unity 里程航向, IMU 轉角)；回傳每步的結果。"""
        odom = ImuHeadingOdometry(self.ROOT_TO_BASE)
        out = []
        for root, unity_yaw, turned in steps:
            x, y = self.base_of(root, unity_yaw, self.ROOT_TO_BASE)
            out.append(odom.step((x, y, unity_yaw), turned))
        return out

    def assertPose(self, pose, root, yaw):
        x, y = self.base_of(root, yaw, self.ROOT_TO_BASE)
        self.assertAlmostEqual(pose[0], x)
        self.assertAlmostEqual(pose[1], y)
        self.assertAlmostEqual(pose[2], yaw)

    def test_first_step_starts_from_unity_pose(self):
        odom = ImuHeadingOdometry(self.ROOT_TO_BASE)
        self.assertEqual(odom.step((1.0, 2.0, 0.5), 0.3), (1.0, 2.0, 0.5))

    def test_push_unseen_by_unity_odom_turns_heading_and_the_lever_arm(self):
        # 車被牆推開繞根物件轉了 90°：Unity 里程航向沒變，base_link 實際已經換了位置
        out = self.run_poses([((0.0, 0.0), 0.0, 0.0), ((0.0, 0.0), 0.0, math.pi / 2)])
        self.assertPose(out[-1], (0.0, 0.0), math.pi / 2)

    def test_world_frame_translation_is_not_rotated_again(self):
        # Unity 位置由世界座標速度積分，航向差 90° 之後往 +y 走 1 m，就是 +y 走 1 m
        out = self.run_poses([((0.0, 0.0), 0.0, 0.0), ((0.0, 0.0), 0.0, math.pi / 2),
                              ((0.0, 1.0), 0.0, 0.0)])
        self.assertPose(out[-1], (0.0, 1.0), math.pi / 2)

    def test_agrees_with_unity_when_there_is_no_slip(self):
        out = self.run_poses([((0.0, 0.0), 0.0, 0.0), ((0.1, 0.0), 0.1, 0.1), ((0.2, 0.01), 0.2, 0.1)])
        self.assertPose(out[-1], (0.2, 0.01), 0.2)

    def test_reset_starts_again_from_unity_pose(self):
        odom = ImuHeadingOdometry(self.ROOT_TO_BASE)
        odom.step((0.0, 0.0, 0.0), 0.0)
        odom.reset()
        self.assertEqual(odom.step((3.0, 4.0, 1.0), 0.2), (3.0, 4.0, 1.0))


class ImuParseTest(unittest.TestCase):
    def setUp(self):
        self.codec = UnityCodec(0.947, 1.502)

    def test_turning_right_in_unity_is_negative_ros_yaw_rate(self):
        # Unity 繞 +y 轉＝由上往下看順時針（往右）；與 LiDAR 偏航換算（Unity a → ROS −a）一致。
        imu = self.codec.parse_scan(scan_msg(((0.0, 0.5, 0.0), (0.0, 9.81, 0.0), 0.1))).imu
        self.assertAlmostEqual(imu.angular_velocity_radps[2], -0.5)
        self.assertAlmostEqual(imu.angular_velocity_radps[0], 0.0)
        self.assertAlmostEqual(imu.angular_velocity_radps[1], 0.0)

    def test_turning_left_is_positive(self):
        imu = self.codec.parse_scan(scan_msg(((0.0, -0.3, 0.0), (0.0, 9.81, 0.0), 0.1))).imu
        self.assertAlmostEqual(imu.angular_velocity_radps[2], 0.3)

    def test_roll_and_pitch_axes(self):
        # Unity 繞 +z（車頭）左手轉 → ROS 繞 x 為負；繞 +x（右方）→ ROS 繞 y（左方）為正。
        imu = self.codec.parse_scan(scan_msg(((0.2, 0.0, 0.1), (0.0, 9.81, 0.0), 0.1))).imu
        self.assertAlmostEqual(imu.angular_velocity_radps[0], -0.1)
        self.assertAlmostEqual(imu.angular_velocity_radps[1], 0.2)

    def test_gravity_reads_up_and_forward_accel_is_x(self):
        imu = self.codec.parse_scan(scan_msg(((0.0, 0.0, 0.0), (-0.4, 9.81, 1.5), 0.1))).imu
        ax, ay, az = imu.linear_acceleration_mps2
        self.assertAlmostEqual(ax, 1.5)    # Unity +z（前）→ ROS +x
        self.assertAlmostEqual(ay, 0.4)    # Unity −x（左）→ ROS +y
        self.assertAlmostEqual(az, 9.81)   # 靜止時比力朝上
        self.assertAlmostEqual(imu.window_s, 0.1)

    def test_missing_imu_fields_give_none(self):
        self.assertIsNone(self.codec.parse_scan(scan_msg()).imu)

    def test_bad_window_rejected(self):
        with self.assertRaises(ValueError):
            self.codec.parse_scan(scan_msg(((0.0, 0.0, 0.0), (0.0, 9.81, 0.0), 0.0)))

    def test_non_finite_rejected(self):
        with self.assertRaises(ValueError):
            self.codec.parse_scan(scan_msg(((math.nan, 0.0, 0.0), (0.0, 9.81, 0.0), 0.1)))


class SentVelocityTest(unittest.TestCase):
    def setUp(self):
        self.codec = UnityCodec(0.947, 1.502)

    def test_within_limits_unchanged(self):
        v, w = self.codec.sent_velocity(0.3, -0.5)
        self.assertAlmostEqual(v, 0.3)
        self.assertAlmostEqual(w, -0.5)

    def test_saturation_matches_wheel_command(self):
        # 超出滿速時左右輪等比例縮小：送出的車速要和 wheel_command 的輪速一致、轉彎半徑不變。
        v, w = self.codec.sent_velocity(0.947, 1.502)
        self.assertAlmostEqual(v, 0.947 / 2)
        self.assertAlmostEqual(w, 1.502 / 2)
        self.assertAlmostEqual(v / w, 0.947 / 1.502)
        wheels = self.codec.wheel_command(0.947, 1.502)["msg"]["data"]
        forward = (wheels[0] + wheels[1]) / 2 / 500.0
        self.assertAlmostEqual(forward * 0.947, v)

    def test_uncalibrated_refuses(self):
        with self.assertRaises(ValueError):
            UnityCodec(0.0, 1.5).sent_velocity(0.1, 0.0)


class ImuNoiseModelTest(unittest.TestCase):
    IDEAL = UnityImu((0.0, 0.0, 0.3), (0.0, 0.0, 9.81), 0.1)

    def test_zero_noise_is_identity(self):
        out = ImuNoiseModel(0.0, 0.0, 0.0, 0.0, seed=1).apply(self.IDEAL)
        self.assertEqual(out, self.IDEAL)

    def test_bias_is_fixed_and_noise_matches_std(self):
        model = ImuNoiseModel(0.005, 0.002, 0.05, 0.1, seed=7)
        samples = [model.apply(self.IDEAL) for _ in range(4000)]
        wz = [s.angular_velocity_radps[2] for s in samples]
        az = [s.linear_acceleration_mps2[2] for s in samples]
        # 平均＝真值＋固定零偏（4000 筆平均的誤差約 0.005/63 ≈ 8e-5）
        self.assertAlmostEqual(statistics.fmean(wz), 0.3 + model.gyro_bias_radps[2], delta=3e-4)
        self.assertAlmostEqual(statistics.fmean(az), 9.81 + model.accel_bias_mps2[2], delta=3e-3)
        self.assertAlmostEqual(statistics.pstdev(wz), 0.005, delta=0.0005)
        self.assertAlmostEqual(statistics.pstdev(az), 0.05, delta=0.005)

    def test_seed_reproducible_and_different_seeds_differ(self):
        a = ImuNoiseModel(0.005, 0.002, 0.05, 0.1, seed=3)
        b = ImuNoiseModel(0.005, 0.002, 0.05, 0.1, seed=3)
        c = ImuNoiseModel(0.005, 0.002, 0.05, 0.1, seed=4)
        self.assertEqual(a.gyro_bias_radps, b.gyro_bias_radps)
        self.assertEqual(a.apply(self.IDEAL), b.apply(self.IDEAL))
        self.assertNotEqual(a.gyro_bias_radps, c.gyro_bias_radps)

    def test_negative_std_rejected(self):
        with self.assertRaises(ValueError):
            ImuNoiseModel(-0.1, 0.0, 0.0, 0.0)

    def test_window_preserved(self):
        out = ImuNoiseModel(0.005, 0.002, 0.05, 0.1, seed=1).apply(self.IDEAL)
        self.assertEqual(out.window_s, 0.1)


class CommandedOdometryTest(unittest.TestCase):
    def test_straight_line(self):
        odom = CommandedOdometry()
        odom.set_command(0.3, 0.0)
        for _ in range(10):
            odom.step(0.1)
        x, y, yaw = odom.pose
        self.assertAlmostEqual(x, 0.3)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(yaw, 0.0)

    def test_full_turn_in_place_returns_to_start(self):
        odom = CommandedOdometry()
        odom.set_command(0.0, 0.3)
        steps = 100
        for _ in range(steps):
            odom.step(2 * math.pi / 0.3 / steps)
        x, y, yaw = odom.pose
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(math.sin(yaw), 0.0, places=9)
        self.assertAlmostEqual(math.cos(yaw), 1.0, places=9)

    def test_quarter_circle_arc_is_exact(self):
        # 半徑 1 m 左轉四分之一圈：(0,0,0) → (1,1,π/2)，不論分幾步。
        for steps in (1, 7):
            odom = CommandedOdometry()
            odom.set_command(0.5, 0.5)
            for _ in range(steps):
                odom.step(math.pi / 2 / 0.5 / steps)
            x, y, yaw = odom.pose
            self.assertAlmostEqual(x, 1.0)
            self.assertAlmostEqual(y, 1.0)
            self.assertAlmostEqual(yaw, math.pi / 2)

    def test_keeps_counting_when_blocked(self):
        # 開迴路：不知道車被擋住，照指令累加（實車上游 odom 的行為，決策 D03）。
        odom = CommandedOdometry()
        odom.set_command(0.2, 0.0)
        odom.step(5.0)
        self.assertAlmostEqual(odom.pose[0], 1.0)

    def test_zero_command_holds_pose(self):
        odom = CommandedOdometry()
        odom.set_command(0.2, 0.1)
        odom.step(1.0)
        before = odom.pose
        odom.set_command(0.0, 0.0)
        odom.step(3.0)
        self.assertEqual(odom.pose, before)

    def test_invalid_inputs_rejected(self):
        odom = CommandedOdometry()
        with self.assertRaises(ValueError):
            odom.step(-0.1)
        with self.assertRaises(ValueError):
            odom.set_command(math.inf, 0.0)


if __name__ == "__main__":
    unittest.main()
