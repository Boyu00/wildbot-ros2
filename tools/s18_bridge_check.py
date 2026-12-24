"""S18：在 Unity 實測 UnityBridgeNode 是否照實車行為（只用於模擬）。

    python3 tools/s18_bridge_check.py --scan-only   # 只量 /scan，不動車
    python3 tools/s18_bridge_check.py               # /scan＋速度上限＋逾時停車（車前後各要 ≥ 1.2 m 空地）

量三件事：
1. /scan：frame_id、射線數、角度範圍，10 s 內的頻率（header 時間戳與收到時間各算一次）。
2. 速度上限：送 linear.x=±1.0 m/s（大於 configs/safety.yaml 的 max_v_mps），
   用 odom 的**位置**變化算實際速度（不看 odom twist，避免只是回報指令值）。
3. 逾時停車：同一段之後「明確送零速」與「直接不送」各一次，量最後一筆指令到 odom 位置停住的時間；
   兩者相減約等於 cmd_vel_timeout_s（0.5 s），扣掉 Unity 本身的反應時間。

前進一次、後退一次，車大致回到原位。sim_odom 要是 physics 或 imu_heading（odom 位置來自 Unity 實際移動）；
commanded 的 odom 是用指令推算的，量不出東西，這時請不要用。
角速度上限 3.983 rad/s 大於 Unity 滿速 1.5 rad/s，在 Unity 驗不到，只記錄。
"""
import argparse
import math
import signal
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

REPO = Path(__file__).resolve().parents[1]
CMD_SPEED_MPS = 1.0
DRIVE_S = 1.5            # 每段 1.5 s；夾到 0.546 時約走 0.8 m
CLEAR_M = 1.2            # 行進方向要有的空地（含車身半長）
STOP_SPEED_MPS = 0.02    # 位置速度低於這個算停住
STOP_TIMEOUT_S = 3.0


class Probe:
    def __init__(self, node):
        self.node = node
        self.scans = []          # (收到時間, header 時間, msg)
        self.odom = []           # (收到時間, x, y)
        self.pub = node.create_publisher(TwistStamped, "/base_controller/cmd_vel", qos_profile_sensor_data)
        node.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        node.create_subscription(Odometry, "/base_controller/odom", self._on_odom, 10)

    def _on_scan(self, m):
        self.scans.append((time.monotonic(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m))

    def _on_odom(self, m):
        p = m.pose.pose.position
        self.odom.append((time.monotonic(), p.x, p.y))

    def spin_for(self, seconds, every=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if every:
                every()
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def send(self, v):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = float(v)
        self.pub.publish(msg)
        return time.monotonic()

    def clearance(self, forward):
        """最新一筆掃描中，前方（或後方）±30° 內的最近距離。"""
        _, _, m = self.scans[-1]
        r = np.asarray(m.ranges, dtype=float)
        a = m.angle_min + np.arange(r.size) * m.angle_increment
        a = np.arctan2(np.sin(a), np.cos(a))
        cone = np.abs(a) < math.radians(30) if forward else np.abs(a) > math.radians(150)
        r = r[cone & np.isfinite(r) & (r >= m.range_min)]
        return float(np.min(r)) if r.size else math.inf


def odom_speed(samples, t0, t1):
    s = [(t, x, y) for t, x, y in samples if t0 <= t <= t1]
    if len(s) < 2 or s[-1][0] - s[0][0] < 0.2:
        return float("nan")
    d = math.hypot(s[-1][1] - s[0][1], s[-1][2] - s[0][2])
    return d / (s[-1][0] - s[0][0])


def stop_time(samples, t_last_cmd):
    """最後一筆指令之後，odom 位置速度（0.2 s 視窗）第一次低於 STOP_SPEED_MPS 的時間。"""
    s = [(t, x, y) for t, x, y in samples if t >= t_last_cmd]
    for i in range(len(s)):
        j = next((k for k in range(i, len(s)) if s[k][0] - s[i][0] >= 0.2), None)
        if j is None:
            break
        v = math.hypot(s[j][1] - s[i][1], s[j][2] - s[i][2]) / (s[j][0] - s[i][0])
        if v < STOP_SPEED_MPS:
            return s[i][0] - t_last_cmd
    return float("nan")


def drive_segment(probe, v, explicit_zero):
    t_start = time.monotonic()
    last = [t_start]
    next_send = [t_start]

    def tick():
        now = time.monotonic()
        if now - t_start < DRIVE_S and now >= next_send[0]:
            last[0] = probe.send(v)
            next_send[0] = now + 0.1        # 10 Hz，與 Nav2 controller 相近

    probe.spin_for(DRIVE_S, tick)
    if explicit_zero:
        last[0] = probe.send(0.0)
    probe.spin_for(STOP_TIMEOUT_S)
    speed = odom_speed(probe.odom, t_start + DRIVE_S - 0.6, t_start + DRIVE_S - 0.1)
    return speed, stop_time(probe.odom, last[0])


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scan-only", action="store_true")
    ap.add_argument("--scan-seconds", type=float, default=10.0)
    args = ap.parse_args(argv)

    safety = yaml.safe_load((REPO / "configs" / "safety.yaml").read_text(encoding="utf-8"))
    max_v = float(safety["max_v_mps"])

    rclpy.init()
    node = rclpy.create_node("s18_bridge_check")
    probe = Probe(node)
    # 任何結束方式都先送零速（原則 III-2）。
    signal.signal(signal.SIGINT, lambda *_: (probe.send(0.0), sys.exit(130)))
    try:
        probe.spin_for(args.scan_seconds)
        if len(probe.scans) < 2:
            print(f"{args.scan_seconds:.0f} s 內 /scan 只收到 {len(probe.scans)} 筆：Unity 有按 Play、橋接節點有開嗎？")
            return 1
        rx = [s[0] for s in probe.scans]
        hdr = [s[1] for s in probe.scans]
        m = probe.scans[-1][2]
        print(f"/scan frame_id={m.header.frame_id}  射線 {len(m.ranges)} 條  "
              f"角度 {math.degrees(m.angle_min):.1f}–{math.degrees(m.angle_max):.1f}°、"
              f"每 {math.degrees(m.angle_increment):.2f}°")
        print(f"/scan {len(rx)} 筆／{rx[-1] - rx[0]:.1f} s：收到頻率 {(len(rx) - 1) / (rx[-1] - rx[0]):.2f} Hz、"
              f"header 頻率 {(len(hdr) - 1) / (hdr[-1] - hdr[0]):.2f} Hz；"
              f"最大間隔 {max(np.diff(rx)):.2f} s")
        if args.scan_only:
            return 0
        if not probe.odom:
            print("沒有收到 /base_controller/odom，不動車")
            return 1

        results = []
        for v, zero, label in ((CMD_SPEED_MPS, True, "前進、明確送零速"),
                               (-CMD_SPEED_MPS, False, "後退、不送（等逾時）")):
            c = probe.clearance(forward=v > 0)
            if c < CLEAR_M:
                print(f"{label}：方向上最近 {c:.2f} m < {CLEAR_M} m，不動車。請把車移到空曠處")
                probe.send(0.0)
                return 1
            speed, stop = drive_segment(probe, v, zero)
            results.append((label, speed, stop))
            print(f"{label}：指令 {v:+.2f} m/s → odom 位置速度 {speed:.3f} m/s（上限 {max_v}）；"
                  f"最後一筆指令到停住 {stop:.2f} s")
        probe.send(0.0)
        (_, v1, t_zero), (_, v2, t_silent) = results
        ok_speed = all(not math.isnan(v) and v <= max_v * 1.05 for v in (v1, v2))
        print(f"速度上限：{'通過' if ok_speed else '未通過'}（容許 +5%：{max_v * 1.05:.3f} m/s）")
        print(f"逾時停車：不送比明確送零速多 {t_silent - t_zero:.2f} s（預期約 cmd_vel_timeout_s 0.5 s）")
        print("角速度上限 3.983 rad/s 大於 Unity 滿速，Unity 驗不到")
        return 0
    finally:
        probe.send(0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
