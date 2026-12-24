"""餵已知零偏的合成 IMU 資料給 /imu/data_raw → /imu/data 的校正節點，量輸出還剩多少零偏（S22 項目 5）。

用法（ROS 2 容器內）：
  ros2 launch wildbot_team_ros imu_filter.launch.py        # 另一個終端機
  python3 tools/imu_filter_check.py                        # 約 70 s
發布 /imu/data_raw（10 Hz，同 CMP10A），讀 /imu/data。橋接節點或 IMU 驅動不可同時在跑。
"""
from __future__ import annotations

import random
import statistics
import sys

RATE_HZ = 10.0
BIAS = 0.02                 # rad/s，z 軸；與擾動代理 harsh 的陀螺零偏同級
GYRO_NOISE = 0.0045         # rad/s 標準差（2026-12-13 模擬量到 0.0046）
ACCEL_NOISE = 0.02          # m/s² 標準差
GRAVITY = 9.81
# (名稱, 秒, 真實 z 角速度)。慢轉低於濾波器的 0.2 rad/s 靜止門檻
PHASES = (("靜止", 30.0, 0.0), ("快轉", 10.0, 0.5), ("靜止二", 10.0, 0.0), ("慢轉", 10.0, 0.1))
_TAIL_S = 5.0               # 每段只看最後幾秒
_STILL_LIMIT = 0.2 * BIAS   # 設計的通過條件：殘留零偏 ≤ 原來 20%


def synth(seed: int = 0) -> list[tuple[str, float, float]]:
    """(段落, 量到的 wz, 量到的 az)，每筆間隔 1／RATE_HZ 秒。"""
    rng = random.Random(seed)
    return [(name, rate + BIAS + rng.gauss(0.0, GYRO_NOISE), GRAVITY + rng.gauss(0.0, ACCEL_NOISE))
            for name, seconds, rate in PHASES for _ in range(int(seconds * RATE_HZ))]


def judge(outputs: list[tuple[str, float]]) -> list[tuple[str, float, bool]]:
    """(段落, 輸出 wz) → 每段 (段落, 最後 5 s 平均誤差, 通過)。"""
    results = []
    for name, _, rate in PHASES:
        values = [w for n, w in outputs if n == name]
        if not values:
            raise ValueError(f"「{name}」沒有收到任何輸出")
        error = statistics.mean(values[-int(_TAIL_S * RATE_HZ):]) - rate
        results.append((name, error, abs(error) <= _STILL_LIMIT))
    return results


def main() -> int:
    import time

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    rclpy.init()
    node = rclpy.create_node("imu_filter_check")
    pub = node.create_publisher(Imu, "/imu/data_raw", 10)
    outputs: list[tuple[str, float]] = []
    phase = [""]
    node.create_subscription(Imu, "/imu/data", lambda m: outputs.append((phase[0], m.angular_velocity.z)),
                             qos_profile_sensor_data)
    deadline = time.monotonic() + 10.0
    while pub.get_subscription_count() == 0:
        if time.monotonic() > deadline:
            print("10 s 內沒有節點訂閱 /imu/data_raw：濾波節點有啟動嗎？", file=sys.stderr)
            return 1
        rclpy.spin_once(node, timeout_sec=0.1)
    next_time = time.monotonic()
    for name, wz, az in synth():
        phase[0] = name
        msg = Imu()
        msg.header.frame_id = "imu_link"
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.angular_velocity.z = wz
        msg.linear_acceleration.z = az
        pub.publish(msg)
        next_time += 1.0 / RATE_HZ
        while time.monotonic() < next_time:
            rclpy.spin_once(node, timeout_sec=0.005)
    node.destroy_node()
    rclpy.shutdown()
    results = judge(outputs)
    print(f"注入零偏 {BIAS} rad/s，收到 {len(outputs)} 筆")
    for name, error, ok in results:
        print(f"{name}：最後 {_TAIL_S:.0f} s 平均誤差 {error:+.4f} rad/s　{'通過' if ok else '未通過'}")
    return 0 if all(ok for _, _, ok in results) else 1


if __name__ == "__main__":
    sys.exit(main())
