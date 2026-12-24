"""把 /scan 重取樣成固定點數後發布 /team/scan，供 slam_toolbox 讀（N01；負責：B）。/scan 本身不變。"""
from __future__ import annotations

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from wildbot_team_ros._scan_resample import resample_ranges


class ScanResampleNode(Node):
    def __init__(self) -> None:
        super().__init__("scan_resample_node")
        self._beams = self.declare_parameter("beams", 450).value
        self._pub = self.create_publisher(LaserScan, "/team/scan", qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)

    def _on_scan(self, msg: LaserScan) -> None:
        msg.ranges = resample_ranges(msg.ranges, msg.angle_min, msg.angle_increment,
                                     msg.range_min, msg.range_max, self._beams)
        msg.intensities = []
        msg.angle_min = 0.0
        msg.angle_increment = 2.0 * math.pi / self._beams
        msg.angle_max = msg.angle_increment * (self._beams - 1)   # 不含 2π
        self._pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = ScanResampleNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
