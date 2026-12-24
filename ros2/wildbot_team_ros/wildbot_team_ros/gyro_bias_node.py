"""GyroBiasNode（S22；負責：B）：/imu/data_raw 扣掉開機靜止時量到的陀螺零偏，發布 /imu/data。

量到之前不發布 /imu/data（寧可讓下游發現沒有 IMU，也不默默送未校正的值）。
靜止的判定：沒有非零的 /base_controller/cmd_vel，而且陀螺讀值安靜、平均夠小。
"""
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from wildbot_team_ros.gyro_bias import GyroBiasEstimator


class GyroBiasNode(Node):
    def __init__(self) -> None:
        super().__init__("gyro_bias_node")
        self._estimator = GyroBiasEstimator(
            min_samples=self.declare_parameter("min_samples", 100).value,     # 10 Hz 時 10 s
            max_std_radps=self.declare_parameter("max_std_radps", 0.02).value,
            max_bias_radps=self.declare_parameter("max_bias_radps", 0.1).value,
            settle_s=self.declare_parameter("settle_s", 1.0).value)
        self._announced = False
        self._pub = self.create_publisher(Imu, "/imu/data", 10)
        self.create_subscription(Imu, "/imu/data_raw", self._on_imu, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, "/base_controller/cmd_vel", self._on_cmd, 10)

    def _on_cmd(self, msg: TwistStamped) -> None:
        if msg.twist.linear.x != 0.0 or msg.twist.angular.z != 0.0:
            self._estimator.moving(time.monotonic())

    def _on_imu(self, msg: Imu) -> None:
        w = msg.angular_velocity
        self._estimator.add(time.monotonic(), (w.x, w.y, w.z))
        bias = self._estimator.bias
        if bias is None:
            self.get_logger().info("量陀螺零偏中，車子保持靜止（量完才發布 /imu/data）", throttle_duration_sec=5.0)
            return
        if not self._announced:
            self._announced = True
            self.get_logger().info(f"陀螺零偏 x={bias[0]:+.4f} y={bias[1]:+.4f} z={bias[2]:+.4f} rad/s")
        w.x, w.y, w.z = w.x - bias[0], w.y - bias[1], w.z - bias[2]
        self._pub.publish(msg)


def main() -> None:
    rclpy.init()
    try:
        rclpy.spin(GyroBiasNode())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
