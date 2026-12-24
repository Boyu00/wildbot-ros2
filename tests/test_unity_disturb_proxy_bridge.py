"""S21：擾動代理的里程誤差經正式的橋接換算後，要像實車輪式里程（需要 cv2，在 ROS 容器內跑）。"""
import math
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "tools"), str(REPO), str(REPO / "ros2" / "wildbot_team_ros")]
from unity_disturb_proxy import Levels, OdomError  # noqa: E402
from wildbot_team_ros.unity_codec import ImuHeadingOdometry, UnityCodec  # noqa: E402

LASER_X, ROOT_TO_BASE = 0.084, (-0.114, 0.334)
DT, BIAS = 0.1, 0.05


def unity_msg(x, y, yaw, w):
    """ROS 位姿（車體中心）→ Unity LiDAR 訊息：odomX/Z 是雷射位置，Unity 是左手座標、順時針為正。"""
    laser_x, laser_y = x + LASER_X * math.cos(yaw), y + LASER_X * math.sin(yaw)
    return {"ranges": [1.0], "angleStartDegrees": 0.0, "angleStepDegrees": 1.0, "minRange": 0.1,
            "maxRange": 10.0, "odomAvailable": True, "odomX": -laser_y, "odomZ": laser_x,
            "odomForwardX": -math.sin(yaw), "odomForwardZ": math.cos(yaw),
            "imuAvailable": True, "imuWindowSeconds": DT, "imuGyroX": 0.0, "imuGyroY": -w, "imuGyroZ": 0.0,
            "imuAccelX": 0.0, "imuAccelY": 9.81, "imuAccelZ": 0.0}


def drive(commands, **levels):
    """照 (v, w, 步數) 開，回傳橋接節點會發布的 odom 位姿序列。"""
    error = OdomError(Levels(**levels), LASER_X)
    codec = UnityCodec(1.0, 1.0, LASER_X)
    heading = ImuHeadingOdometry(ROOT_TO_BASE)
    x = y = yaw = 0.0
    poses = []
    steps = [(0.0, 0.0)] + [(v, w) for v, w, n in commands for _ in range(n)]
    for v, w in steps:
        yaw += w * DT
        x += v * DT * math.cos(yaw)
        y += v * DT * math.sin(yaw)
        scan = codec.parse_scan(error.apply(unity_msg(x, y, yaw, w)))
        poses.append(heading.step(scan.odom_pose, scan.imu.angular_velocity_radps[2] * DT))
    return poses


class OdomThroughBridgeTest(unittest.TestCase):
    def test_turning_in_place_does_not_move_the_car(self):
        poses = drive([(0.0, 1.0, 63)], gyro_bias_radps=BIAS)
        self.assertLess(max(math.hypot(x, y) for x, y, _ in poses), 1e-6)

    def test_travel_direction_follows_the_reported_heading(self):
        poses = drive([(0.0, 1.0, 31), (0.2, 0.0, 50), (0.0, -1.0, 20), (0.2, 0.3, 40)],
                      gyro_bias_radps=BIAS)
        for (x0, y0, _), (x1, y1, yaw) in zip(poses, poses[1:]):
            sideways = -math.sin(yaw) * (x1 - x0) + math.cos(yaw) * (y1 - y0)
            self.assertLess(abs(sideways), 1e-6)

    def test_heading_drifts_by_the_injected_bias(self):
        poses = drive([(0.0, 0.0, 100)], gyro_bias_radps=BIAS)
        self.assertAlmostEqual(abs(poses[-1][2]), BIAS * 10.0, delta=BIAS * DT * 2)

    def test_without_errors_the_bridge_sees_the_true_path(self):
        x, y, yaw = drive([(0.0, 1.0, 16), (0.2, 0.0, 50)])[-1]
        self.assertAlmostEqual(yaw, 1.6)
        self.assertAlmostEqual(x, math.cos(1.6), places=6)
        self.assertAlmostEqual(y, math.sin(1.6), places=6)


if __name__ == "__main__":
    unittest.main()
