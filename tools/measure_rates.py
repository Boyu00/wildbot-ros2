"""量各 topic 的頻率與延遲（不發任何指令，車不會動）。

    python3 tools/measure_rates.py [秒數，預設 60]

延遲＝收到時間 − header.stamp。stamp 由各驅動蓋上，之前的感測、序列傳輸時間不含在內。
「節點處理」＝同一個 stamp 的輸出收到時間 − 輸入收到時間。
"""
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
TOPICS = [("/scan", LaserScan), ("/team/scan", LaserScan), ("/imu/data", Imu), ("/base_controller/odom", Odometry),
          ("/odometry/filtered", Odometry), ("/tf odom→base_link", TFMessage), ("/map", OccupancyGrid),
          ("/team/padded_map", OccupancyGrid)]
PAIRS = [("/scan", "/team/scan"), ("/map", "/team/padded_map")]


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    rclpy.init()
    node = rclpy.create_node("measure_rates")
    rows = {name: [] for name, _ in TOPICS}      # (收到時間, stamp)

    def record(name):
        def callback(msg):
            now = node.get_clock().now().nanoseconds * 1e-9
            if name.startswith("/tf"):
                for t in msg.transforms:
                    if t.header.frame_id == "odom" and t.child_frame_id == "base_link":
                        rows[name].append((now, seconds(t.header.stamp)))
            else:
                rows[name].append((now, seconds(msg.header.stamp)))
        return callback

    for name, kind in TOPICS:
        qos = LATCHED if kind is OccupancyGrid else qos_profile_sensor_data
        node.create_subscription(kind, name.split()[0], record(name), qos)
    end = time.monotonic() + duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    print(f"量測 {duration:.0f} s")
    print("| topic | 筆數 | 頻率 Hz | 間隔 中位／最大 ms | 延遲 中位／95%／最大 ms |")
    print("| --- | --- | --- | --- | --- |")
    for name, data in rows.items():
        if len(data) < 2:
            print(f"| {name} | {len(data)} | － | － | － |")
            continue
        recv, stamp = np.array(data).T
        gap, lag = np.diff(recv) * 1000, (recv - stamp) * 1000
        print(f"| {name} | {len(data)} | {(len(data) - 1) / (recv[-1] - recv[0]):.2f} | "
              f"{np.median(gap):.0f}／{gap.max():.0f} | {np.median(lag):.1f}／{np.percentile(lag, 95):.1f}／{lag.max():.1f} |")
    for a, b in PAIRS:
        first = {s: r for r, s in rows[a]}
        d = np.array([(r - first[s]) * 1000 for r, s in rows[b] if s in first])
        if len(d):
            print(f"節點處理 {a} → {b}：{len(d)} 筆，中位 {np.median(d):.1f} ms、最大 {d.max():.1f} ms")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
