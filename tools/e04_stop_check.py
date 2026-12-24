#!/usr/bin/env python3
"""E04 驗收輔助：量「觸發停車」到「送出零速」與「車真的停下」的時間。

車要先在動（例如 MissionNode 正在導航，或用 tools/e07_spin_check.py --spin 原地轉），本工具在車動了
--moving-s 秒後觸發一次停車，再量：
- 第一個零速 cmd_vel：/base_controller/cmd_vel 上，觸發後第一則 |v|、|ω| 都 < 1e-3 的訊息；
- 最後一個非零 cmd_vel：觸發後還有誰在送速度（例如 Nav2 沒被取消）；
- 實際停下（參考）：/imu/data 的 z 角速度連續 0.2 s 低於 --still-radps（只對「轉動中」有效；直線前進要另外錄影）。
  上游 /base_controller/odom 是由指令推算的開迴路 odom（D03），不能拿來證明車真的停了。

判定：以指令為準——第一個零速與最後一個非零速都在觸發後 0.5 s 內；estop 另外要看到任務進 ESTOP（或 DONE）。IMU 時間只列出來對照，不拿來判定：
IMU 只有 10 Hz，「指令到 IMU 有反應」中位 0.31 s（docs/platform_notes.md「實車」），車準時停了也會晚 0.3 s 以上。
SIGKILL 是對照組：本組程式死掉、不會送零速，靠上游 cmd_vel_timeout 停車，所以只檢查之後沒人再送非零速，
是否真的停下看 IMU 與錄影。

急停（estop）：觸發前先確認看得到 mission_node 對 /team/estop 的訂閱（DDS 已配對），看不到就不量、exit 2；
觸發後每 0.1 s 連送 True 直到量完（不只送一則：剛建立的 publisher 第一則可能在對方配對完成前就送出而遺失，
2026-12-18 實車 `ros2 topic pub --once` 第一次沒效），並記錄 /team/mission_state 變成 ESTOP（或 DONE）的時間。

觸發方式：
    python3 tools/e04_stop_check.py estop                 # 連送 /team/estop True（D15），量完不自動解除
    python3 tools/e04_stop_check.py signal --pid 1234     # 對該行程送 SIGINT（＝Ctrl+C）
    python3 tools/e04_stop_check.py signal --pid 1234 --sig KILL   # 本組程式整個死掉：靠上游 cmd_vel_timeout 0.5 s
行程 PID：`pgrep -f mission_node`（或 e07_spin_check）。急停解除（一樣連送，送 1 s）：
    ros2 topic pub -r 10 -t 10 /team/estop std_msgs/msg/Bool "{data: false}"

E04 門檻：0.5 s 內停車。輸出一行證據；指令沒在 0.5 s 內歸零 exit 1。
"""
from __future__ import annotations

import argparse
import datetime
import os
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

STOP_LIMIT_S = 0.5
ZERO = 1e-3
ESTOP_PERIOD_S = 0.1
MISSION_NODE = "mission_node"
CLEAR_HINT = 'ros2 topic pub -r 10 -t 10 /team/estop std_msgs/msg/Bool "{data: false}"'


def first_still_time(samples: list[tuple[float, float]], after_s: float, still_radps: float,
                     hold_s: float = 0.2) -> float | None:
    """samples：(時間, |ωz|)。回傳 after_s 之後第一段連續 hold_s 都低於 still_radps 的起點。"""
    start = None
    for t, w in samples:
        if t < after_s:
            continue
        if w < still_radps:
            if start is None:
                start = t
            if t - start >= hold_s:
                return start
        else:
            start = None
    return None


class StopMonitor(Node):
    def __init__(self) -> None:
        super().__init__("e04_stop_check")
        self.cmds: list[tuple[float, float, float]] = []   # (monotonic, v, w)
        self.gyro: list[tuple[float, float]] = []
        self.create_subscription(TwistStamped, "/base_controller/cmd_vel", self._on_cmd, 50)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 50)
        self.estop_pub = self.create_publisher(Bool, "/team/estop", 10)
        self.states: list[tuple[float, str]] = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/team/mission_state",
                                 lambda m: self.states.append((time.monotonic(), m.data)), latched)

    def mission_node_subscribed(self) -> bool:
        """DDS 已配對到 mission_node 對 /team/estop 的訂閱（只看到別的訂閱者，例如 rosbag，不算）。"""
        return any(info.node_name == MISSION_NODE for info in self.get_subscriptions_info_by_topic("/team/estop"))

    def _on_cmd(self, msg: TwistStamped) -> None:
        self.cmds.append((time.monotonic(), msg.twist.linear.x, msg.twist.angular.z))

    def _on_imu(self, msg: Imu) -> None:
        self.gyro.append((time.monotonic(), abs(msg.angular_velocity.z)))

    def moving_since(self, now: float) -> float | None:
        """最近一段連續非零 cmd_vel 的起點（最後一則要在 0.3 s 內）。"""
        start = None
        for t, v, w in self.cmds:
            if abs(v) > ZERO or abs(w) > ZERO:
                start = t if start is None else start
            else:
                start = None
        if start is None or not self.cmds or now - self.cmds[-1][0] > 0.3:
            return None
        return start


def _spin(node: Node, seconds: float, estop: bool = False) -> None:
    """estop=True 時每 ESTOP_PERIOD_S 送一則 /team/estop True。"""
    end = time.monotonic() + seconds
    next_pub = time.monotonic()
    while time.monotonic() < end:
        if estop and time.monotonic() >= next_pub:
            node.estop_pub.publish(Bool(data=True))
            next_pub += ESTOP_PERIOD_S
        rclpy.spin_once(node, timeout_sec=0.01)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="mode", required=True)
    sub.add_parser("estop", help="發布 /team/estop True")
    sig = sub.add_parser("signal", help="對行程送訊號")
    sig.add_argument("--pid", type=int, required=True)
    sig.add_argument("--sig", choices=("INT", "TERM", "KILL"), default="INT")
    parser.add_argument("--moving-s", type=float, default=2.0, help="車連續動多久後觸發")
    parser.add_argument("--wait-s", type=float, default=60.0, help="最多等車開始動多久")
    parser.add_argument("--still-radps", type=float, default=0.05, help="IMU |ωz| 低於這個值算停")
    parser.add_argument("--note", default="")
    args = parser.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = StopMonitor()
    try:
        if args.mode == "estop":
            matched_by = time.monotonic() + 10.0
            while not node.mission_node_subscribed():
                if time.monotonic() > matched_by:
                    print(f"錯誤：10 s 內看不到 {MISSION_NODE} 訂閱 /team/estop（DDS 沒配對；檢查 ROS_DOMAIN_ID、"
                          "RMW_IMPLEMENTATION、是否在同一個 docker 網路），不量", file=sys.stderr)
                    return 2
                _spin(node, 0.1)
        deadline = time.monotonic() + args.wait_s
        print(f"等車連續動 {args.moving_s:.1f} s…（Ctrl+C 放棄；本工具不送速度）")
        while True:
            _spin(node, 0.05)
            now = time.monotonic()
            since = node.moving_since(now)
            if since is not None and now - since >= args.moving_s:
                break
            if now > deadline:
                print(f"錯誤：{args.wait_s:.0f} s 內 /base_controller/cmd_vel 沒有連續非零", file=sys.stderr)
                return 2
        turning = bool(node.gyro) and node.gyro[-1][1] > 3 * args.still_radps
        trigger = time.monotonic()
        if args.mode != "estop":
            os.kill(args.pid, getattr(signal, f"SIG{args.sig}"))
        _spin(node, 2.0, estop=args.mode == "estop")
    except KeyboardInterrupt:
        print("放棄（本工具沒有送過速度）", file=sys.stderr)
        return 1

    after = [(t - trigger, v, w) for t, v, w in node.cmds if t >= trigger]
    first_zero = next((t for t, v, w in after if abs(v) < ZERO and abs(w) < ZERO), None)
    nonzero = [t for t, v, w in after if abs(v) >= ZERO or abs(w) >= ZERO]
    last_nonzero = max(nonzero) if nonzero else None
    still = first_still_time(node.gyro, trigger, args.still_radps) if turning else None
    still_rel = None if still is None else still - trigger

    def f(x):
        return "無" if x is None else f"+{x:.3f} s"

    parts = [f"第一個零速 {f(first_zero)}", f"最後一個非零速 {f(last_nonzero)}"]
    stopped = None
    if args.mode == "estop":
        stopped = next((t - trigger for t, s in node.states if t >= trigger and s in ("ESTOP", "DONE")), None)
        parts.append(f"任務狀態 ESTOP／DONE {f(stopped)}")
    if turning:
        parts.append(f"IMU |ωz|<{args.still_radps} 連續 0.2 s 於 {f(still_rel)}（參考，含 IMU 約 0.3 s 延遲）")
    else:
        parts.append("觸發時沒在轉，IMU 判斷不了是否停下（要錄影）")
    no_late_cmd = last_nonzero is None or last_nonzero <= STOP_LIMIT_S
    if args.mode == "signal" and args.sig == "KILL":
        # 對照組：本組不會再送零速，只能確認之後沒人送速度；停下靠上游 cmd_vel_timeout，看 IMU 與錄影
        parts.append("SIGKILL 對照組：沒有本組零速是預期的")
        ok = no_late_cmd
    else:
        ok = first_zero is not None and first_zero <= STOP_LIMIT_S and no_late_cmd
        if args.mode == "estop":
            ok = ok and stopped is not None   # 零速可能是別人送的；任務沒進 ESTOP 就不算急停有效
    what = "estop" if args.mode == "estop" else f"SIG{args.sig} → PID {args.pid}"
    print(f"證據：{datetime.date.today().isoformat()}｜E04：tools/e04_stop_check.py（{what}）"
          f"｜{'；'.join(parts)}；{'指令 0.5 s 內歸零' if ok else '指令未在 0.5 s 內歸零'}"
          + (f"；{args.note}" if args.note else ""))
    if args.mode == "estop":
        print(f"急停仍是 True；解除：{CLEAR_HINT}")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
