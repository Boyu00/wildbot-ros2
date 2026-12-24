"""V05：量車上 DetectorNode 的 FPS、延遲與 CPU（在 wildbot-team 容器裡跑，節點要先啟動）。

    docker exec -it wildbot-team bash -c 'source /opt/ros/jazzy/setup.bash; \
        python3 /workspaces/src/wildbot_team/tools/v05_bench_detector.py --seconds 30'

- FPS：/team/detections 的發布頻率（每收到一張影像就發一筆，空偵測也發）。
- 延遲：發布時的現在時間 − 影像時間戳（header.stamp，相機時間域是 system）。
  包含相機→壓縮→傳輸→JPEG 解碼→推論→發布，不是單純的推論時間。
- CPU：量測期間 detector_node 行程的 CPU 使用率（100% = 一顆核心）與整機 CPU 使用率（/proc/stat）。
  找不到 detector_node 行程時只印整機。
只需要 rclpy、vision_msgs，不需要 cv2 或 ultralytics。
"""
from __future__ import annotations

import argparse
import os
import statistics
import subprocess
import sys
import time


def read_total_cpu() -> tuple[int, int]:
    with open("/proc/stat") as f:
        fields = [int(x) for x in f.readline().split()[1:]]
    idle = fields[3] + fields[4]
    return sum(fields), idle


def read_proc_ticks(pid: int) -> int | None:
    try:
        with open(f"/proc/{pid}/stat") as f:
            parts = f.read().rsplit(")", 1)[1].split()
        return int(parts[11]) + int(parts[12])   # utime + stime
    except (OSError, IndexError, ValueError):
        return None


def find_pid(name: str) -> int | None:
    out = subprocess.run(["pgrep", "-f", name], capture_output=True, text=True).stdout.split()
    pids = [int(p) for p in out if int(p) != os.getpid()]
    return pids[0] if pids else None


def percentile(values: list[float], q: float) -> float:
    s = sorted(values)
    return s[min(len(s) - 1, int(q * len(s)))]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=30.0, help="量測時間")
    ap.add_argument("--topic", default="/team/detections")
    ap.add_argument("--process", default="detector_node", help="用 pgrep -f 找的行程名稱")
    args = ap.parse_args()

    import rclpy
    from rclpy.qos import QoSProfile
    from vision_msgs.msg import Detection2DArray

    rclpy.init()
    node = rclpy.create_node("v05_bench_detector")
    latencies: list[float] = []
    stamps: list[float] = []
    n_with_det = 0

    def on_msg(msg: Detection2DArray) -> None:
        nonlocal n_with_det
        now = node.get_clock().now().nanoseconds / 1e9
        stamps.append(time.monotonic())
        latencies.append(now - (msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9))
        n_with_det += bool(msg.detections)

    node.create_subscription(Detection2DArray, args.topic, on_msg, QoSProfile(depth=10))
    pid = find_pid(args.process)
    ticks0 = read_proc_ticks(pid) if pid else None
    total0, idle0 = read_total_cpu()
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    wall = time.monotonic() - t0
    total1, idle1 = read_total_cpu()
    ticks1 = read_proc_ticks(pid) if pid else None

    n = len(stamps)
    print(f"量測 {wall:.1f} s，收到 {n} 筆 {args.topic}（有偵測 {n_with_det} 筆）")
    if n < 2:
        print("沒有收到偵測結果：節點沒啟動、topic 名稱不同，或推論太慢。", file=sys.stderr)
        return 1
    print(f"FPS：{(n - 1) / (stamps[-1] - stamps[0]):.2f}")
    print(f"延遲（影像時間戳→發布）：平均 {statistics.mean(latencies) * 1000:.0f} ms，"
          f"中位數 {statistics.median(latencies) * 1000:.0f} ms，"
          f"p95 {percentile(latencies, 0.95) * 1000:.0f} ms，最大 {max(latencies) * 1000:.0f} ms")
    hz = os.sysconf("SC_CLK_TCK")
    if pid and ticks0 is not None and ticks1 is not None:
        print(f"CPU：{args.process}（pid {pid}）{(ticks1 - ticks0) / hz / wall * 100:.0f}%（100% = 一顆核心）")
    else:
        print(f"CPU：找不到行程 {args.process!r}，只量整機")
    print(f"CPU：整機 {(1 - (idle1 - idle0) / max(total1 - total0, 1)) * 100:.0f}%（{os.cpu_count()} 核）")
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
