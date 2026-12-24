"""ros2/wildbot_team_ros/wildbot_team_ros/unity_codec.py 的測試（S01）。

不需要 ROS 或 Unity：unity_codec.py 是純 Python。
最後一組測試檢查 repo 的 configs/arm_sim_mapping.yaml；換算值在 Unity 實測填入前會明確失敗。

執行（repo 根目錄）：python -m unittest discover -s tests -v
"""
import math
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros.unity_codec import (  # noqa: E402
    UNITY_WHEEL_FULL_SCALE, ArmSimMapping, UnityCodec)

DEG = math.pi / 180.0


def unity_scan(ranges, hits=None, start=-180.0, step=None, odom=None):
    step = step if step is not None else 360.0 / len(ranges)
    msg = {
        "angleStartDegrees": start, "angleStepDegrees": step,
        "minRange": 0.05, "maxRange": 10.0,
        "ranges": list(ranges), "hits": list(hits) if hits is not None else [True] * len(ranges),
        # 真值欄位：故意放不同的數字，確認換算不會用到它們（決策 D12）
        "scannerX": 99.0, "scannerZ": -99.0, "scannerForwardX": 1.0, "scannerForwardZ": 0.0,
        "odomAvailable": odom is not None,
    }
    if odom is not None:
        msg.update(odomX=odom[0], odomZ=odom[1], odomForwardX=odom[2], odomForwardZ=odom[3])
    return msg


def ros_angle_of(scan, index):
    return scan.angle_min_rad + index * scan.angle_increment_rad


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class WheelCommandTest(unittest.TestCase):
    def setUp(self):
        self.codec = UnityCodec(full_scale_linear_mps=0.5, full_scale_angular_radps=2.0)

    def test_message_shape_matches_unity_script(self):
        cmd = self.codec.wheel_command(0.0, 0.0)
        self.assertEqual(cmd["topic"], "/wheel_speed")
        self.assertEqual(len(cmd["msg"]["data"]), 4)

    def test_straight_forward_scales_all_wheels_equally(self):
        data = self.codec.wheel_command(0.25, 0.0)["msg"]["data"]
        self.assertEqual(data, [0.5 * UNITY_WHEEL_FULL_SCALE] * 4)

    def test_positive_angular_turns_left(self):
        # ROS 逆時針為正（往左轉）→ 右輪比左輪快；Unity 的 left 是 data[0]、data[2]
        data = self.codec.wheel_command(0.0, 1.0)["msg"]["data"]
        left, right = data[0], data[1]
        self.assertLess(left, 0.0)
        self.assertGreater(right, 0.0)
        self.assertAlmostEqual(left, -right)
        self.assertAlmostEqual(right, 0.5 * UNITY_WHEEL_FULL_SCALE)

    def test_saturation_keeps_turn_ratio(self):
        data = self.codec.wheel_command(0.5, 2.0)["msg"]["data"]
        self.assertLessEqual(max(abs(v) for v in data), UNITY_WHEEL_FULL_SCALE + 1e-9)
        # 不夾限時 left = 1-1 = 0、right = 1+1 = 2；等比例縮小後 left 0、right 500
        self.assertAlmostEqual(data[0], 0.0)
        self.assertAlmostEqual(data[1], UNITY_WHEEL_FULL_SCALE)

    def test_non_finite_speed_rejected(self):
        with self.assertRaises(ValueError):
            self.codec.wheel_command(math.nan, 0.0)
        with self.assertRaises(ValueError):
            self.codec.wheel_command(0.0, math.inf)

    def test_uncalibrated_codec_refuses(self):
        with self.assertRaises(ValueError):
            UnityCodec(0.0, 2.0).wheel_command(0.1, 0.0)
        with self.assertRaises(ValueError):
            UnityCodec(0.5, 0.0).wheel_command(0.1, 0.0)


class ScanTest(unittest.TestCase):
    def setUp(self):
        self.codec = UnityCodec(0.5, 2.0)

    def test_angles_increase_and_cover_full_circle(self):
        scan = self.codec.parse_scan(unity_scan([5.0] * 180))
        self.assertAlmostEqual(scan.angle_increment_rad, 2.0 * DEG)
        self.assertEqual(len(scan.ranges_m), 180)
        last = ros_angle_of(scan, 179)
        self.assertAlmostEqual(last - scan.angle_min_rad, 358.0 * DEG)

    def test_obstacle_on_unity_right_appears_at_ros_minus_90(self):
        # Unity 射線 i 的偏航角 = -180 + 2i（順時針為正）；+90° 是車的右邊
        ranges = [5.0] * 180
        right_index = (90 + 180) // 2
        ranges[right_index] = 1.0
        scan = self.codec.parse_scan(unity_scan(ranges))
        k = scan.ranges_m.index(1.0)
        self.assertAlmostEqual(wrap(ros_angle_of(scan, k)), -90.0 * DEG)

    def test_obstacle_on_unity_left_appears_at_ros_plus_90(self):
        ranges = [5.0] * 180
        ranges[(-90 + 180) // 2] = 2.0
        scan = self.codec.parse_scan(unity_scan(ranges))
        k = scan.ranges_m.index(2.0)
        self.assertAlmostEqual(wrap(ros_angle_of(scan, k)), 90.0 * DEG)

    def test_front_stays_front(self):
        ranges = [5.0] * 180
        ranges[180 // 2] = 0.7  # Unity 偏航角 0°
        scan = self.codec.parse_scan(unity_scan(ranges))
        k = scan.ranges_m.index(0.7)
        self.assertAlmostEqual(wrap(ros_angle_of(scan, k)), 0.0)

    def test_asymmetric_start_angle(self):
        # 只掃前方半圈：Unity 偏航角 -90..+90、步距 1°；Unity -90（左）要在 ROS +90
        ranges = [5.0] * 181
        ranges[0] = 1.5
        scan = self.codec.parse_scan(unity_scan(ranges, start=-90.0, step=1.0))
        self.assertAlmostEqual(scan.angle_min_rad, -90.0 * DEG)
        k = scan.ranges_m.index(1.5)
        self.assertAlmostEqual(ros_angle_of(scan, k), 90.0 * DEG)

    def test_misses_become_inf(self):
        ranges = [10.0] * 4
        scan = self.codec.parse_scan(unity_scan(ranges, hits=[True, False, True, False], step=90.0))
        self.assertEqual(sum(math.isinf(r) for r in scan.ranges_m), 2)
        self.assertEqual(sum(r == 10.0 for r in scan.ranges_m), 2)

    def test_length_mismatch_rejected(self):
        with self.assertRaises(ValueError):
            self.codec.parse_scan(unity_scan([1.0, 2.0], hits=[True]))

    def test_no_odom_when_unavailable(self):
        self.assertIsNone(self.codec.parse_scan(unity_scan([1.0] * 4)).odom_pose)


class OdomTest(unittest.TestCase):
    def test_axes_convert_to_ros(self):
        codec = UnityCodec(0.5, 2.0, laser_x_m=0.0)
        # Unity：位置 x=1（右）、z=2（前），前方向量朝 Unity +z
        x, y, yaw = codec.parse_scan(unity_scan([1.0] * 4, odom=(1.0, 2.0, 0.0, 1.0))).odom_pose
        self.assertAlmostEqual(x, 2.0)
        self.assertAlmostEqual(y, -1.0)
        self.assertAlmostEqual(yaw, 0.0)

    def test_facing_unity_left_is_positive_yaw(self):
        codec = UnityCodec(0.5, 2.0)
        # 前方向量朝 Unity -x（左邊）→ ROS +y → yaw = +90°
        _, _, yaw = codec.parse_scan(unity_scan([1.0] * 4, odom=(0.0, 0.0, -1.0, 0.0))).odom_pose
        self.assertAlmostEqual(yaw, 90.0 * DEG)

    def test_diagonal_heading(self):
        codec = UnityCodec(0.5, 2.0, laser_x_m=0.2)
        s = math.sqrt(0.5)
        # 前方向量朝 Unity (+x, +z) = ROS 前右 → yaw = -45°；雷射在 ROS (1, 0)
        x, y, yaw = codec.parse_scan(unity_scan([1.0] * 4, odom=(0.0, 1.0, s, s))).odom_pose
        self.assertAlmostEqual(yaw, -45.0 * DEG)
        self.assertAlmostEqual(x, 1.0 - 0.2 * s)
        self.assertAlmostEqual(y, 0.2 * s)

    def test_laser_offset_moves_base_behind_laser(self):
        codec = UnityCodec(0.5, 2.0, laser_x_m=0.1)
        # 車朝 ROS +y（yaw 90°），雷射在 (0, 1) → base_link 在 (0, 0.9)
        x, y, yaw = codec.parse_scan(unity_scan([1.0] * 4, odom=(-1.0, 0.0, -1.0, 0.0))).odom_pose
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 0.9)
        self.assertAlmostEqual(yaw, 90.0 * DEG)

    def test_ground_truth_fields_are_not_used(self):
        codec = UnityCodec(0.5, 2.0)
        msg = unity_scan([1.0] * 4, odom=(0.0, 0.0, 0.0, 1.0))
        before = codec.parse_scan(msg).odom_pose
        msg.update(scannerX=-5.0, scannerZ=7.0, scannerForwardX=0.0, scannerForwardZ=-1.0)
        self.assertEqual(codec.parse_scan(msg).odom_pose, before)


def mapping_joints():
    return [
        {"name": "arm_1_joint", "unity_axis": "axis1", "real_zero_deg": 120.0, "sign": 1},
        {"name": "arm_2_joint", "unity_axis": "axis2", "real_zero_deg": 90.0, "sign": -1},
        {"name": "gripper_joint", "unity_axis": "gripper", "real_zero_deg": 200.0, "sign": 1},
    ]


class ArmSimMappingTest(unittest.TestCase):
    def setUp(self):
        self.mapping = ArmSimMapping(mapping_joints())

    def test_to_unity_applies_zero_and_sign(self):
        offsets = self.mapping.to_unity([150.0 * DEG, 60.0 * DEG, 200.0 * DEG])
        self.assertAlmostEqual(offsets["axis1"], 30.0)
        self.assertAlmostEqual(offsets["axis2"], 30.0)   # -(60 - 90)
        self.assertAlmostEqual(offsets["gripper"], 0.0)

    def test_round_trip_through_unity_result(self):
        positions = [100.0 * DEG, 130.0 * DEG, 180.0 * DEG]
        offsets = self.mapping.to_unity(positions)
        # Unity 回報絕對角度：基準任意（這裡 base=10°），到位時 after == target
        base = 10.0
        result = {
            "targetDegrees": [base + offsets["axis1"], base + offsets["axis2"],
                              base + offsets["gripper"], base - offsets["gripper"]],
        }
        result["afterDegrees"] = list(result["targetDegrees"])
        back = self.mapping.from_unity_result(result, offsets)
        for got, want in zip(back, positions):
            self.assertAlmostEqual(got, want)

    def test_unreached_joint_is_reported_as_reached_angle(self):
        offsets = self.mapping.to_unity([150.0 * DEG, 90.0 * DEG, 200.0 * DEG])
        result = {"targetDegrees": [30.0, 0.0, 0.0, 0.0],
                  "afterDegrees": [20.0, 0.0, 0.0, 0.0]}  # arm_1 差 10° 沒到
        back = self.mapping.from_unity_result(result, offsets)
        self.assertAlmostEqual(back[0], 140.0 * DEG)

    def test_offset_beyond_unity_limit_rejected(self):
        with self.assertRaises(ValueError):
            self.mapping.to_unity([280.0 * DEG, 90.0 * DEG, 200.0 * DEG])  # 偏移 160°

    def test_unmeasured_values_rejected(self):
        joints = mapping_joints()
        joints[1]["real_zero_deg"] = None
        with self.assertRaises(ValueError):
            ArmSimMapping(joints)

    def test_bad_sign_rejected(self):
        joints = mapping_joints()
        joints[0]["sign"] = 2
        with self.assertRaises(ValueError):
            ArmSimMapping(joints)

    def test_duplicate_axis_rejected(self):
        joints = mapping_joints()
        joints[1]["unity_axis"] = "axis1"
        with self.assertRaises(ValueError):
            ArmSimMapping(joints)

    def test_from_yaml(self):
        text = "joints:\n" + "".join(
            f"  - name: {j['name']}\n    unity_axis: {j['unity_axis']}\n"
            f"    real_zero_deg: {j['real_zero_deg']}\n    sign: {j['sign']}\n"
            for j in mapping_joints())
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "m.yaml"
            path.write_text(text, encoding="utf-8")
            mapping = ArmSimMapping.from_yaml(str(path))
        self.assertEqual(mapping.joint_names, ["arm_1_joint", "arm_2_joint", "gripper_joint"])
        self.assertEqual(mapping.gripper_joint, "gripper_joint")


class RepoArmSimMappingConfigTest(unittest.TestCase):
    """repo 的 configs/arm_sim_mapping.yaml：S01 在 Unity 實測填值前會失敗（不靜默略過）。"""

    def test_repo_config_is_measured_and_loads(self):
        path = REPO / "configs" / "arm_sim_mapping.yaml"
        try:
            mapping = ArmSimMapping.from_yaml(str(path))
        except ValueError as error:
            self.fail(f"{path.relative_to(REPO)} 尚未完成 Unity 實測（S01）：{error}")
        # 名稱要和決策 D14 的實車關節一致，ArmSkills 送來的目標才會被接受
        self.assertEqual(sorted(mapping.joint_names),
                         ["arm_1_joint", "arm_2_joint", "gripper_joint"])


if __name__ == "__main__":
    unittest.main()
