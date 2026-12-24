#!/usr/bin/env python3
"""S15 驗收輔助：比較開迴路 odom（融合前）與 EKF（融合後）的航向誤差。

在 組員 C 桌機 WSL 執行，先啟動：
    ros2 launch wildbot_team_ros bringup.launch.py robot:=sim sim_odom:=commanded
Unity 按 Play、車落定後再跑本腳本。真值是 Unity Inspector 裡車子 base_link 的 Rotation Y，
由組員在開始前、結束後手動輸入（決策 D12：真值只做驗收，不進控制迴路）。

    python3 tools/s15_heading_check.py --note "Task1_Panda 第 1 次" turn --rate 0.3 --target-deg 360
    python3 tools/s15_heading_check.py --note "推門第 1 次" push --speed 0.2 --duration 5
（--note 要放在 turn／push 前面。原地轉時車身會偏移 0.3–0.5 m，四周要留空間。）

輸出一行可直接貼進 docs/test_log.md 的證據（日期、模式、三個航向變化與誤差）。
跑之前依 docs/platform_notes.md 先確認 WSL 時鐘沒有變慢；Ctrl+C 或結束時一定送零速。
"""
from __future__ import annotations

import argparse
import datetime
import math
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class _Unwrapped:
    """把 (-π, π] 的航向接成連續累積角。"""

    def __init__(self) -> None:
        self.start: float | None = None
        self.last: float | None = None
        self.total = 0.0

    def update(self, yaw: float) -> None:
        if self.last is None:
            self.start = self.last = yaw
            return
        self.total += _wrap(yaw - self.last)
        self.last = yaw


class HeadingCheck(Node):
    def __init__(self) -> None:
        super().__init__("s15_heading_check")
        self._cmd = self.create_publisher(TwistStamped, "/base_controller/cmd_vel", 10)
        self.odom_yaw = _Unwrapped()
        self.ekf_yaw = _Unwrapped()
        self.odom_xy0: tuple[float, float] | None = None
        self.odom_xy = (0.0, 0.0)
        self.ekf_xy0: tuple[float, float] | None = None
        self.ekf_xy = (0.0, 0.0)
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self.create_subscription(Odometry, "/base_controller/odom", self._on_odom, 10)

    def _on_odom(self, msg: Odometry) -> None:
        self.odom_yaw.update(_yaw(msg.pose.pose.orientation))
        xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.odom_xy0 is None:
            self.odom_xy0 = xy
        self.odom_xy = xy

    def sample_ekf(self) -> bool:
        try:
            t = self._tf.lookup_transform("odom", "base_link", Time())
        except TransformException:
            return False
        self.ekf_yaw.update(_yaw(t.transform.rotation))
        xy = (t.transform.translation.x, t.transform.translation.y)
        if self.ekf_xy0 is None:
            self.ekf_xy0 = xy
        self.ekf_xy = xy
        return True

    def send(self, linear: float, angular: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = linear
        msg.twist.angular.z = angular
        self._cmd.publish(msg)

    def stop(self) -> None:
        for _ in range(5):
            self.send(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)


def _spin_for(node: HeadingCheck, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
        node.sample_ekf()


def _ask_deg(prompt: str) -> float:
    while True:
        text = input(prompt).strip()
        try:
            return float(text)
        except ValueError:
            print("請輸入數字（度）")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="mode", required=True)
    turn = sub.add_parser("turn", help="原地轉，開迴路 odom 累積到 target-deg 停")
    turn.add_argument("--rate", type=float, default=0.3, help="rad/s，正值逆時針")
    turn.add_argument("--target-deg", type=float, default=360.0)
    turn.add_argument("--timeout", type=float, default=60.0)
    push = sub.add_parser("push", help="直推固定時間（對著門，車會被擋住）")
    push.add_argument("--speed", type=float, default=0.2, help="m/s")
    push.add_argument("--duration", type=float, default=5.0, help="s")
    parser.add_argument("--note", default="", help="附在證據行的說明，例如場景與第幾次")
    args = parser.parse_args()

    # 不用 rclpy 的 SIGINT 處理：它會先關掉 context，Ctrl+C 後就送不出零速（原則 III-2）。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = HeadingCheck()
    try:
        _spin_for(node, 1.0)
        if node.odom_yaw.last is None:
            print("錯誤：1 s 內沒收到 /base_controller/odom（橋接節點與 Unity 有沒有在跑？）", file=sys.stderr)
            return 2
        if node.ekf_yaw.last is None:
            print("錯誤：查不到 odom→base_link（EKF 有沒有啟動？要 sim_odom:=commanded）", file=sys.stderr)
            return 2
        truth_before = _ask_deg("Unity Inspector 的 base_link Rotation Y（開始前，度）：")
        # 重設累積起點
        node.odom_yaw, node.ekf_yaw = _Unwrapped(), _Unwrapped()
        node.odom_xy0, node.ekf_xy0 = None, None
        _spin_for(node, 0.3)

        started = time.monotonic()
        failed = ""
        if args.mode == "turn":
            target = math.radians(args.target_deg)
            while abs(node.odom_yaw.total) < target:
                if time.monotonic() - started > args.timeout:
                    failed = f"未通過：{args.timeout:.0f} s 內沒轉到 {args.target_deg:.0f}°"
                    print(f"錯誤：{failed}", file=sys.stderr)
                    break
                node.send(0.0, args.rate)
                _spin_for(node, 0.05)
        else:
            while time.monotonic() - started < args.duration:
                node.send(args.speed, 0.0)
                _spin_for(node, 0.05)
        node.stop()
        _spin_for(node, 1.5)  # 等車停穩、EKF 收斂
        truth_after = _ask_deg("Unity Inspector 的 base_link Rotation Y（結束後，度）：")
    except KeyboardInterrupt:
        node.stop()
        print("已中斷並送零速", file=sys.stderr)
        return 1
    finally:
        try:
            node.stop()
        except Exception:  # noqa: BLE001 結束時盡力而為
            pass

    odom_deg = math.degrees(node.odom_yaw.total)
    ekf_deg = math.degrees(node.ekf_yaw.total)
    # Unity Rotation Y 順時針為正、會換圈；ROS 航向變化＝−ΔY，再補整圈數。
    # 整圈數取最接近 EKF（陀螺儀量到的實際轉動）的值：車被擋住時開迴路 odom 會差到整圈（S15 實測）。
    # 證據行同時印出 Inspector 的原始 ΔY，方便人工核對。
    raw = -(truth_after - truth_before)
    truth_deg = raw + 360.0 * round((ekf_deg - raw) / 360.0)
    def _dist(a, b) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1]) if b is not None else float("nan")

    odom_dx = _dist(node.odom_xy, node.odom_xy0)
    ekf_d = _dist(node.ekf_xy, node.ekf_xy0)
    today = datetime.date.today().isoformat()
    cmd = " ".join(sys.argv[1:])
    print(f"證據：{today}｜S15：tools/s15_heading_check.py {cmd}"
          f"｜真值 {truth_deg:+.1f}°（Inspector Y {truth_before:.2f}→{truth_after:.2f}）；開迴路 odom {odom_deg:+.1f}°（誤差 {odom_deg - truth_deg:+.1f}°）；"
          f"EKF {ekf_deg:+.1f}°（誤差 {ekf_deg - truth_deg:+.1f}°）；"
          f"位移 odom {odom_dx:.2f} m、EKF {ekf_d:.2f} m"
          + (f"；{args.note}" if args.note else "")
          + (f"；{failed}" if failed else ""))
    node.destroy_node()
    rclpy.shutdown()
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
