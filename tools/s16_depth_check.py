"""S16 驗收：比對 Unity 真值深度與 UnityBridgeNode 發布的對齊深度，並量測頻率。

真值只用在這支驗收腳本（決策 D12）。真值來自 Unity Console 的 StudentDepthProbe 輸出
（Play 中按 F9，把 `S16_PROBE u=.. v=.. z_true_m=..` 這幾行存成文字檔）。

用法（WSL，已 source ROS 2 與工作區；車要停著，按 F9 後不要動）：
    python3 tools/s16_depth_check.py --probe-log probe.txt [--seconds 10]
        [--depth-topic /camera/depth/image_raw] [--color-topic /camera/color/image_raw/compressed]

輸出每個點：真值、該像素的深度、5×5 窗中位數（略過 0）、誤差；以及深度與彩色影像的平均頻率。
頻率用 ROS 時鐘量；WSL 時鐘可能變慢（docs/platform_notes.md），同時印出 Windows 時鐘量的經過時間對照。
"""
from __future__ import annotations

import argparse
import re
import shutil
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

_PROBE = re.compile(r"S16_PROBE u=(\d+) v=(\d+) z_true_m=(\S+)")


def read_probe_log(path: str) -> list[tuple[int, int, float | None]]:
    points = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            m = _PROBE.search(line)
            if m:
                z = None if m.group(3) == "none" else float(m.group(3))
                points.append((int(m.group(1)), int(m.group(2)), z))
    if not points:
        raise SystemExit(f"{path} 裡沒有 S16_PROBE 行")
    return points


def windows_seconds() -> float | None:
    """Windows 的 Stopwatch 秒數（WSL 時鐘不可靠時的對照）；不在 WSL 時回傳 None。"""
    exe = shutil.which("powershell.exe")
    if exe is None:
        return None
    out = subprocess.run([exe, "-NoProfile", "-Command",
                          "[Diagnostics.Stopwatch]::GetTimestamp()/[Diagnostics.Stopwatch]::Frequency"],
                         capture_output=True, text=True, timeout=20)
    try:
        return float(out.stdout.strip())
    except ValueError:
        return None


class _Collector(Node):
    def __init__(self, depth_topic: str, color_topic: str) -> None:
        super().__init__("s16_depth_check")
        self.depth: Image | None = None
        self.depth_stamps: list[float] = []
        self.color_stamps: list[float] = []
        self.create_subscription(Image, depth_topic, self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, color_topic, self._on_color, qos_profile_sensor_data)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_depth(self, msg: Image) -> None:
        self.depth = msg
        self.depth_stamps.append(self._now())

    def _on_color(self, _msg: CompressedImage) -> None:
        self.color_stamps.append(self._now())


def _rate(stamps: list[float]) -> float:
    if len(stamps) < 2:
        return 0.0
    return (len(stamps) - 1) / (stamps[-1] - stamps[0])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--probe-log", required=True)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument("--depth-topic", default="/camera/depth/image_raw")
    parser.add_argument("--color-topic", default="/camera/color/image_raw/compressed")
    args = parser.parse_args()
    points = read_probe_log(args.probe_log)

    rclpy.init()
    node = _Collector(args.depth_topic, args.color_topic)
    win_start = windows_seconds()
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    win_end = windows_seconds()
    depth_msg = node.depth
    print(f"深度 {len(node.depth_stamps)} 張、{_rate(node.depth_stamps):.2f} Hz；"
          f"彩色 {len(node.color_stamps)} 張、{_rate(node.color_stamps):.2f} Hz（ROS 時鐘，量 {args.seconds:.0f} s）")
    if win_start is not None and win_end is not None:
        print(f"同一段時間 Windows 時鐘經過 {win_end - win_start:.2f} s（含 powershell 啟動約 1 s）")
    node.destroy_node()
    rclpy.shutdown()
    if depth_msg is None:
        print(f"沒有收到 {args.depth_topic}", file=sys.stderr)
        return 1
    if depth_msg.encoding != "16UC1":
        print(f"深度編碼是 {depth_msg.encoding}，不是 16UC1", file=sys.stderr)
        return 1

    if (depth_msg.width, depth_msg.height) != (640, 400):
        print(f"探針的像素座標以 640x400 為準，深度影像是 {depth_msg.width}x{depth_msg.height}", file=sys.stderr)
        return 1
    depth = np.frombuffer(bytes(depth_msg.data), dtype="<u2").reshape(depth_msg.height, depth_msg.width)
    print(f"深度影像 {depth_msg.width}x{depth_msg.height}，frame {depth_msg.header.frame_id}")
    print("u\tv\t真值 m\t像素 m\t5x5中位數 m\t誤差(中位數) m")
    errors = []
    for u, v, z_true in points:
        raw = depth[v, u] / 1000.0
        win = depth[max(0, v - 2):v + 3, max(0, u - 2):u + 3]
        valid = win[win > 0]
        med = float(np.median(valid)) / 1000.0 if valid.size else None
        err = None if (z_true is None or med is None) else med - z_true
        if err is not None:
            errors.append(abs(err))
        fmt = lambda x: "—" if x is None else f"{x:.4f}"  # noqa: E731
        print(f"{u}\t{v}\t{fmt(z_true)}\t{raw:.4f}\t{fmt(med)}\t{fmt(err)}")
    if errors:
        print(f"有效點 {len(errors)}/{len(points)}，|誤差| 平均 {np.mean(errors):.4f} m、最大 {np.max(errors):.4f} m")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
