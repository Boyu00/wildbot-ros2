"""陀螺零偏校正（選用，預設不啟動；S22）：/imu/data_raw → /imu/data。

啟動時車子要靜止約 10 s。實車使用時把 IMU 驅動改發到 /imu/data_raw（E07），EKF 設定不用改。
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        Node(package="wildbot_team_ros", executable="gyro_bias_node", name="gyro_bias_node", output="screen"),
    ])
