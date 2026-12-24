"""E07：實車原地轉一圈，比較 EKF、純 odom 與雷射比對的實際角度。

    python3 tools/e07_spin_check.py            # 只檢查，不動車
    python3 tools/e07_spin_check.py --spin     # 逆時針、順時針各一圈（車旁要有人）

需要 bringup.launch.py robot:=real 的 EKF 在跑。轉到 EKF 累積 360° 停；
實際角度＝±360°＋前後雷射掃描比對（ICP）出的差值。
"""
import argparse
import math
import signal
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan

SPEED_RADPS = 0.5
STALE_S = 0.5          # odom／EKF 超過這麼久沒更新就停
TIMEOUT_S = 20.0       # 一圈約 13 s
MIN_CLEAR_M = 0.45     # 手臂伸出時爪尖約在中心前方 0.37 m


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Track:
    """累積（不繞回）的航向。"""

    def __init__(self):
        self.total, self.prev, self.stamp = 0.0, None, 0.0

    def update(self, msg):
        y = yaw_of(msg.pose.pose.orientation)
        if self.prev is not None:
            self.total += wrap(y - self.prev)
        self.prev, self.stamp = y, time.monotonic()


def points(scans):
    """多筆掃描取每個角度的中位數，轉成 lidar frame 的點。"""
    n = min(len(s.ranges) for s in scans)
    r = np.array([s.ranges[:n] for s in scans], dtype=float)
    r[~np.isfinite(r) | (r < scans[0].range_min) | (r > 8.0)] = np.nan
    valid = np.sum(~np.isnan(r), axis=0) > len(scans) // 2
    med = np.nanmedian(r[:, valid], axis=0)
    ang = scans[0].angle_min + np.arange(n)[valid] * scans[0].angle_increment
    return np.c_[med * np.cos(ang), med * np.sin(ang)]


def _nearest(a, b):
    d = ((a[:, None, :] - b[None, :, :]) ** 2).sum(axis=2)
    j = d.argmin(axis=1)
    return j, np.sqrt(d[np.arange(len(a)), j])


def icp(before, after):
    """回傳 (航向變化 rad, 位移 m, 殘差 m)：before ≈ R(yaw)·after + t。每 5° 給一個初值。"""
    best = None
    for init in np.radians(np.arange(-180, 180, 5)):
        yaw, t = init, np.zeros(2)
        for _ in range(30):
            c, s = math.cos(yaw), math.sin(yaw)
            moved = after @ np.array([[c, s], [-s, c]]) + t
            j, d = _nearest(moved, before)
            keep = d <= np.quantile(d, 0.7)          # 截掉 30% 不重疊的點
            p, q = after[keep], before[j[keep]]
            pc, qc = p - p.mean(axis=0), q - q.mean(axis=0)
            new = math.atan2((pc[:, 0] * qc[:, 1] - pc[:, 1] * qc[:, 0]).sum(), (pc * qc).sum())
            c, s = math.cos(new), math.sin(new)
            t = q.mean(axis=0) - p.mean(axis=0) @ np.array([[c, s], [-s, c]])
            done = abs(wrap(new - yaw)) < 1e-5
            yaw = new
            if done:
                break
        err = float(np.mean(np.sort(d)[: int(0.7 * len(d))]))
        if best is None or err < best[2]:
            best = (wrap(yaw), float(np.hypot(*t)), err)
    return best


class SpinCheck:
    def __init__(self):
        self.node = rclpy.create_node("e07_spin_check")
        self.odom, self.ekf = Track(), Track()
        self.scans, self.joints = [], {}
        n = self.node
        n.create_subscription(Odometry, "/base_controller/odom", self.odom.update, qos_profile_sensor_data)
        n.create_subscription(Odometry, "/odometry/filtered", self.ekf.update, qos_profile_sensor_data)
        n.create_subscription(LaserScan, "/scan", self.scans.append, qos_profile_sensor_data)
        n.create_subscription(JointState, "/joint_states",
                              lambda m: self.joints.update(zip(m.name, m.position)), qos_profile_sensor_data)
        self.cmd = n.create_publisher(TwistStamped, "/base_controller/cmd_vel", 10)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def send(self, wz):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.angular.z = float(wz)
        self.cmd.publish(msg)

    def stop(self):
        for _ in range(10):
            self.send(0.0)
            time.sleep(0.05)

    def snapshot(self):
        self.spin_for(3.0)          # 等車停穩
        self.scans.clear()
        self.spin_for(1.5)
        return points(self.scans)

    def preflight(self):
        self.spin_for(5.0)
        others = self.node.count_publishers("/base_controller/cmd_vel") - 1
        ok = bool(self.scans) and self.odom.prev is not None and self.ekf.prev is not None
        if not ok:
            print(f"缺資料：scan {len(self.scans)}、odom {self.odom.prev is not None}、EKF {self.ekf.prev is not None}")
            return False
        pts = points(self.scans[-10:])
        dist = np.hypot(pts[:, 0], pts[:, 1])
        print(f"雷射最近距離 {dist.min():.2f} m（{len(pts)} 點，<{MIN_CLEAR_M} m 有 {(dist < MIN_CLEAR_M).sum()} 點）")
        print("手臂 " + "、".join(f"{k} {math.degrees(v):.0f}°" for k, v in sorted(self.joints.items())
                                 if k.startswith(("arm", "gripper"))))
        print(f"其他 cmd_vel 發布者 {others}")
        return others == 0 and (dist < MIN_CLEAR_M).sum() < 3

    def turn(self, sign):
        before = self.snapshot()
        o0, e0 = self.odom.total, self.ekf.total
        start = time.monotonic()
        reason = "EKF 到 360°"
        try:
            while abs(self.ekf.total - e0) < 2 * math.pi:
                now = time.monotonic()
                if now - start > TIMEOUT_S:
                    reason = "逾時"
                    break
                if now - min(self.ekf.stamp, self.odom.stamp) > STALE_S:
                    reason = "odom／EKF 中斷"
                    break
                self.send(sign * SPEED_RADPS)
                rclpy.spin_once(self.node, timeout_sec=0.05)
        finally:
            self.stop()
        after = self.snapshot()
        ekf = math.degrees(self.ekf.total - e0)
        odom = math.degrees(self.odom.total - o0)
        yaw, shift, err = icp(before, after)
        true = sign * 360 + math.degrees(yaw)
        name = "逆時針" if sign > 0 else "順時針"
        print(f"{name}（停止原因：{reason}）odom {odom:.1f}°｜EKF {ekf:.1f}°｜雷射比對實際 {true:.1f}°"
              f"（位移 {shift:.3f} m、殘差 {err:.3f} m）｜誤差 odom {odom - true:+.1f}°、EKF {ekf - true:+.1f}°")
        return reason == "EKF 到 360°"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--spin", action="store_true", help="真的轉（車旁要有人）")
    args = parser.parse_args()

    def interrupted(*_):
        raise KeyboardInterrupt

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    check = SpinCheck()
    try:
        ok = check.preflight()
        print("檢查通過" if ok else "檢查未通過，不動車")
        if ok and args.spin:
            for sign in (1, -1):
                if not check.turn(sign):
                    return 1
        return 0 if ok else 1
    finally:
        check.stop()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
