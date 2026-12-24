"""S22：量實車（或模擬）的落差：陀螺零偏、原地轉死區、直行比例、指令延遲、里程一致性。

在 source 過 ROS 2 的終端機、橋接節點或實車的感測與底盤已啟動時執行（不要同時開 Nav2 或任務）：

    python3 tools/measure_gap.py bias                 # 車靜置
    python3 tools/measure_gap.py deadband --yes       # 原地轉
    python3 tools/measure_gap.py straight --yes       # 往前約 0.8 m
    python3 tools/measure_gap.py latency --yes        # 原地轉 3 次
    python3 tools/measure_gap.py odom bags/<目錄>     # 離線

--yes＝有人在車旁、周圍淨空、能隨時停車（原則 III）。結束、例外與 Ctrl+C 都送零速。
實車的里程是開迴路推算，所以量測只用 IMU 與雷射，不用里程。
"""
from __future__ import annotations

import argparse
import glob
import math
import signal
import statistics
import sys
import time

import numpy as np

_MAX_V_MPS, _MAX_W_RADPS = 0.3, 1.5      # velocity_smoother 的上限
_LASER_X_M = 0.035                       # 雷射在 base_link 前方（實車尺量；模擬同值，unity_bridge_sim.yaml）
_MOVING_RADPS = 0.03                     # 扣掉零偏後超過這個轉速才算有動


# ---------- 換算（不需要 ROS） ----------

def gyro_bias(samples: list[tuple[float, float]]) -> tuple[float, float]:
    """靜置時的 (t, wz) → (平均, 標準差)。"""
    if len(samples) < 100:
        raise ValueError(f"靜置資料只有 {len(samples)} 筆，至少要 100 筆")
    values = [w for _, w in samples]
    return statistics.fmean(values), statistics.pstdev(values)


def deadband(steps: list[tuple[float, float]]) -> tuple[float | None, float]:
    """(指令 w, 量到 w) → (從它起每一級都會動的最小指令；都不動為 None, 量到／指令的中位數)。"""
    if not steps:
        raise ValueError("沒有任何一級的資料")
    moving: list[tuple[float, float]] = []
    for command, measured in sorted(steps, key=lambda s: abs(s[0]), reverse=True):
        if abs(measured) <= _MOVING_RADPS:
            break
        moving.append((command, measured))
    if not moving:
        return None, 0.0
    return abs(moving[-1][0]), statistics.median(abs(m / c) for c, m in moving)


def latency(cmd: list[tuple[float, float]], resp: list[tuple[float, float]], threshold: float = 0.1) -> float:
    """指令從 0 起步，到反應偏離起步前平均超過 threshold 的秒數。"""
    start = next((t for t, v in cmd if abs(v) > 1e-3), None)
    if start is None:
        raise ValueError("指令裡沒有起步")
    before = [v for t, v in resp if t < start]
    baseline = statistics.fmean(before) if before else 0.0
    for t, v in resp:
        if t >= start and abs(v - baseline) > threshold:
            return t - start
    raise ValueError("指令起步後沒有反應")


def relative_pose(a, b) -> tuple[float, float, float]:
    """位姿 b 相對位姿 a（在 a 的車體座標）。"""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    turn = math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))
    return c * dx + s * dy, -s * dx + c * dy, turn


def scan_motion(first: np.ndarray, second: np.ndarray, guess) -> tuple[float, float, float]:
    """兩幀掃描點（車體座標，N×2）→ 第二幀時車相對第一幀的 (dx, dy, dyaw)。點對線 ICP。"""
    if len(first) < 40 or len(second) < 40:
        raise ValueError(f"掃描點太少：{len(first)}、{len(second)}")
    gaps = ((first[:, None, :] - first[None, :, :]) ** 2).sum(-1)
    normals = np.empty_like(first)
    for i, neighbours in enumerate(np.argsort(gaps, axis=1)[:, :5]):
        local = first[neighbours] - first[neighbours].mean(0)
        normals[i] = np.linalg.svd(local)[2][1]
    x, y, yaw = guess
    move = np.array([x, y], float)
    for _ in range(40):
        c, s = math.cos(yaw), math.sin(yaw)
        moved = second @ np.array([[c, s], [-s, c]]) + move
        distance = np.sqrt(((moved[:, None, :] - first[None, :, :]) ** 2).sum(-1))
        nearest = distance.argmin(1)
        close = distance[np.arange(len(moved)), nearest]
        keep = close < max(0.05, min(0.3, float(np.quantile(close, 0.7))))
        n, q, p = normals[nearest[keep]], first[nearest[keep]], moved[keep]
        residual = ((p - q) * n).sum(1)
        arm = p - move
        jacobian = np.c_[n, n[:, 1] * arm[:, 0] - n[:, 0] * arm[:, 1]]
        step = np.linalg.lstsq(jacobian, -residual, rcond=None)[0]
        move += step[:2]
        yaw += step[2]
        if np.abs(step).max() < 1e-6:
            break
    return float(move[0]), float(move[1]), float(yaw)


def straight_stats(command_mps: float, seconds: float, motion) -> tuple[float, float]:
    """直行時 seconds 秒的位移 (dx, dy, dyaw) → (實際速度／指令, 偏航 rad/s)。"""
    return math.hypot(motion[0], motion[1]) / (command_mps * seconds), motion[2] / seconds


def scan_points(msg) -> np.ndarray:
    ranges = np.array(msg.ranges)
    angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
    ok = np.isfinite(ranges) & (ranges > 0.12) & (ranges < 8.0)
    return np.c_[ranges[ok] * np.cos(angles[ok]) + _LASER_X_M, ranges[ok] * np.sin(angles[ok])]


# ---------- ROS ----------

STOP_SIGNALS = ("SIGINT", "SIGTERM", "SIGHUP")


def set_signals(handler) -> None:
    for name in STOP_SIGNALS:
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), handler)


def stop_on_signals() -> None:
    """Ctrl+C、kill、SSH 斷線都走 KeyboardInterrupt，讓 finally 送零速（原則 III）。"""
    def raise_interrupt(*_):
        raise KeyboardInterrupt

    set_signals(raise_interrupt)



class Car:
    """訂 IMU 與雷射、送速度指令；時間一律用本機收到／送出的時刻。"""

    def __init__(self) -> None:
        import rclpy
        from geometry_msgs.msg import TwistStamped
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Imu, LaserScan
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C 之後還要能送零速
        self.rclpy, self.Twist = rclpy, TwistStamped
        self.node = rclpy.create_node("measure_gap")
        self.pub = self.node.create_publisher(TwistStamped, "/base_controller/cmd_vel", 10)
        self.gyro: list[tuple[float, float]] = []
        self.accel: list[float] = []
        self.sent: list[tuple[float, float]] = []
        self.scan = None
        self.node.create_subscription(Imu, "/imu/data", self._on_imu, qos_profile_sensor_data)
        self.node.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)

    def _on_imu(self, msg) -> None:
        a = msg.linear_acceleration
        self.gyro.append((time.monotonic(), msg.angular_velocity.z))
        self.accel.append(math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z))

    def _on_scan(self, msg) -> None:
        self.scan = msg

    def send(self, v: float, w: float) -> None:
        msg = self.Twist()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.pub.publish(msg)
        self.sent.append((time.monotonic(), w))

    def run(self, seconds: float, v: float | None = None, w: float = 0.0) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if v is not None:
                self.send(v, w)
            tick = time.monotonic() + 0.05
            while time.monotonic() < tick:
                self.rclpy.spin_once(self.node, timeout_sec=0.01)

    def require(self, scan: bool = False) -> None:
        self.run(5.0)
        if not self.gyro:
            raise SystemExit("5 s 內沒收到 /imu/data：先啟動 IMU 驅動或橋接節點")
        if scan and self.scan is None:
            raise SystemExit("5 s 內沒收到 /scan")

    def bias_now(self, seconds: float = 3.0) -> float:
        start = len(self.gyro)
        self.run(seconds, v=0.0)
        return statistics.fmean(w for _, w in self.gyro[start:])

    def close(self) -> None:
        set_signals(signal.SIG_IGN)   # 停車送完之前不再被打斷
        for _ in range(10):
            self.send(0.0, 0.0)
            time.sleep(0.05)
        self.node.destroy_node()
        self.rclpy.shutdown()


def run_bias(car: Car, args) -> None:
    car.require()
    car.gyro.clear()
    car.accel.clear()
    car.run(args.seconds)
    mean, std = gyro_bias(car.gyro)
    print(f"陀螺零偏 {mean:+.5f} rad/s（{math.degrees(mean):+.3f}°/s）、標準差 {std:.5f}；"
          f"加速度大小 {statistics.fmean(car.accel):.3f}±{statistics.pstdev(car.accel):.3f} m/s²（{len(car.gyro)} 筆）")


def run_deadband(car: Car, args) -> None:
    car.require()
    bias = car.bias_now()
    steps = []
    for i in range(1, int(round(args.max_w / args.step)) + 1):
        command = i * args.step
        car.run(args.hold - 1.0, v=0.0, w=command)
        start = len(car.gyro)
        car.run(1.0, v=0.0, w=command)
        window = [w for _, w in car.gyro[start:]]
        if not window:
            raise SystemExit("量測中沒有收到 /imu/data")
        measured = statistics.median(window) - bias
        steps.append((command, measured))
        print(f"  指令 {command:.2f} → 量到 {measured:+.3f} rad/s", flush=True)
    minimum, ratio = deadband(steps)
    if minimum is None:
        print(f"量不到：指令到 {args.max_w} rad/s 仍不動")
    else:
        print(f"最小可動指令 {minimum:.2f} rad/s；轉速比例 {ratio:.2f}（打滑 {1 - ratio:.0%}）")


def run_straight(car: Car, args) -> None:
    car.require(scan=True)
    bias = car.bias_now()
    car.run(1.0, v=args.v)                                   # 等指令與感測延遲過去
    first, start = scan_points(car.scan), len(car.gyro)
    begin = time.monotonic()
    car.run(args.seconds, v=args.v)
    second, seconds = scan_points(car.scan), time.monotonic() - begin
    car.run(1.0, v=0.0)
    turned = (statistics.fmean(w for _, w in car.gyro[start:]) - bias) * seconds
    motion = scan_motion(first, second, (args.v * seconds, 0.0, turned))
    ratio, drift = straight_stats(args.v, seconds, motion)
    print(f"直行 {math.hypot(*motion[:2]):.3f} m／{seconds:.1f} s：速度比例 {ratio:.2f}、偏航 {drift:+.3f} rad/s"
          f"（IMU 估 {turned / seconds:+.3f}）")


def run_latency(car: Car, args) -> None:
    car.require()
    results = []
    for i in range(args.repeat):
        car.run(1.5, v=0.0)
        sent, got = len(car.sent), len(car.gyro)
        car.run(0.5, v=0.0)
        car.run(1.5, v=0.0, w=args.w)
        results.append(latency(car.sent[sent:], car.gyro[got:]))
        print(f"  第 {i + 1} 次 {results[-1]:.2f} s", flush=True)
    print(f"指令到 IMU 有反應：中位 {statistics.median(results):.2f} s（含感測延遲與取樣間隔）")


def run_odom(args) -> None:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=glob.glob(f"{args.bag}/*.mcap")[0], storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    scans, odom = [], {}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in ("/scan", "/base_controller/odom"):
            continue
        msg = deserialize_message(data, get_message(types[topic]))
        stamp = round(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, 4)
        if topic == "/scan":
            scans.append((stamp, scan_points(msg)))
        else:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            odom[stamp] = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    rows, i = [], 0
    while i < len(scans) - 1:
        j = i + 1
        while j < len(scans) - 1 and scans[j][0] - scans[i][0] < 1.0:
            j += 1
        (t0, a), (t1, b) = scans[i], scans[j]
        i = j
        if t0 not in odom or t1 not in odom or len(a) < 40 or len(b) < 40:
            continue
        guess = relative_pose(odom[t0], odom[t1])
        dx, dy, dyaw = scan_motion(a, b, guess)
        if math.hypot(guess[0], guess[1]) > 0.05:            # 只看有在移動的段落
            rows.append((math.hypot(dx, dy) / math.hypot(*guess[:2]), dy - guess[1], (dyaw - guess[2]) / (t1 - t0)))
    if len(rows) < 3:
        raise SystemExit(f"移動中的掃描配對只有 {len(rows)} 段，量不出來")
    scale, side, turn = (np.array(column) for column in zip(*rows))
    print(f"移動 {len(rows)} 段：實際／里程距離 中位 {np.median(scale):.3f}；橫向差 中位 {np.median(np.abs(side)):.3f} m；"
          f"航向差 中位 {np.median(turn):+.4f} rad/s")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="what", required=True)
    sub.add_parser("bias").add_argument("--seconds", type=float, default=60.0)
    turn = sub.add_parser("deadband")
    turn.add_argument("--max-w", type=float, default=1.0)
    turn.add_argument("--step", type=float, default=0.05)
    turn.add_argument("--hold", type=float, default=2.5)
    ahead = sub.add_parser("straight")
    ahead.add_argument("--v", type=float, default=0.2)
    ahead.add_argument("--seconds", type=float, default=3.0)
    delay = sub.add_parser("latency")
    delay.add_argument("--w", type=float, default=1.0)
    delay.add_argument("--repeat", type=int, default=3)
    sub.add_parser("odom").add_argument("bag")
    for moving in (turn, ahead, delay):
        moving.add_argument("--yes", action="store_true", help="有人在車旁、周圍淨空、能隨時停車")
    args = parser.parse_args()
    if args.what == "odom":
        run_odom(args)
        return
    if args.what != "bias" and not args.yes:
        sys.exit("車會移動：確認有人在旁、周圍淨空後加 --yes")
    if abs(getattr(args, "v", 0.0)) > _MAX_V_MPS or max(abs(getattr(args, "w", 0.0)),
                                                        abs(getattr(args, "max_w", 0.0))) > _MAX_W_RADPS:
        sys.exit(f"速度超過上限（{_MAX_V_MPS} m/s、{_MAX_W_RADPS} rad/s）")
    stop_on_signals()
    car = Car()
    try:
        {"bias": run_bias, "deadband": run_deadband, "straight": run_straight,
         "latency": run_latency}[args.what](car, args)
    finally:
        car.close()


if __name__ == "__main__":
    main()
