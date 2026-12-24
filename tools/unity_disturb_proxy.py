"""S21：Unity 與 UnityBridgeNode 之間的擾動代理，讓 S02、S03、S04 的正式堆疊在延遲、打滑、雜訊下跑。

Unity 照常連 9090–9093（本程式），本程式轉送到橋接節點的 19090–19093：

    python3 tools/unity_disturb_proxy.py --level mild [--truth-out /tmp/s03_truth.json] &
    ros2 launch wildbot_team_ros mapping.launch.py robot:=sim bridge_params_file:=<四個埠改成 1909x 的 yaml> …

做的擾動（大小讀 configs/disturbance.yaml，取各項的最大值，打滑方向＝實際比指令慢）：
- 輪速指令：延遲＋抖動、前進與轉向打滑、前進時固定偏航、原地轉死區。
- LiDAR 回覆（含 odom、IMU）：晚 n 筆送達、距離雜訊、掉幀、里程比例誤差、陀螺偏差。
- 相機回覆（含深度）：晚 n 筆送達。
真值（--truth-out）在加擾動前記下，只給驗收腳本（D12）。
橋接節點收到訊息才蓋時間戳，所以「晚送達」等於感測延遲。
"""
from __future__ import annotations

import argparse
import asyncio
import copy
import json
import math
import random
import sys
import time
from collections import Counter, deque
from dataclasses import dataclass
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))

_PORTS = {"wheel": 9090, "camera": 9091, "lidar": 9092, "arm": 9093}
_FORWARD_OFFSET = 10000
_UNITY_WHEEL_FULL = 500.0


@dataclass
class Levels:
    v_scale_frac: float = 0.0
    w_scale_frac: float = 0.0
    yaw_drift_radps: float = 0.0
    w_deadband_radps: float = 0.0
    cmd_delay_s: float = 0.0
    jitter_s: float = 0.0
    pose_delay_s: float = 0.0
    drop_prob: float = 0.0
    scan_noise_m: float = 0.0
    odom_scale_frac: float = 0.0
    gyro_bias_radps: float = 0.0
    gyro_scale_frac: float = 0.0


def load_levels(repo: Path, name: str, off: tuple[str, ...] = ()) -> Levels:
    doc = yaml.safe_load((repo / "configs" / "disturbance.yaml").read_text(encoding="utf-8"))
    preset = dict(doc["presets"][name] or {})
    preset.update(doc["stack_extra"][name] or {})
    values = {k: float(v) for k, v in preset.items() if k in Levels.__dataclass_fields__}
    signed = bool(preset.get("signed_slip", False))    # 實測情境照量到的正負號用
    for slip in ("v_scale_frac", "w_scale_frac"):
        if slip in values and not signed:
            values[slip] = -abs(values[slip])
    for item in off:                       # 逐項關掉找原因
        if item not in Levels.__dataclass_fields__:
            raise KeyError(item)
        values[item] = 0.0
    return Levels(**values)


def wheel_data(data: list[float], levels: Levels, full_v_mps: float, full_w_radps: float) -> list[float]:
    """Unity /wheel_speed 的四輪值（左右左右，±500）加上打滑、偏航、死區。"""
    left, right = (data[0] + data[2]) / 2.0, (data[1] + data[3]) / 2.0
    v = (left + right) / 2.0 / _UNITY_WHEEL_FULL * full_v_mps
    w = -(left - right) / 2.0 / _UNITY_WHEEL_FULL * full_w_radps
    v *= 1.0 + levels.v_scale_frac
    w *= 1.0 + levels.w_scale_frac
    if v == 0.0 and abs(w) < levels.w_deadband_radps:
        w = 0.0
    if v != 0.0:
        w += levels.yaw_drift_radps
    forward = v / full_v_mps
    turn = -w / full_w_radps
    peak = max(1.0, abs(forward + turn), abs(forward - turn))
    left = (forward + turn) / peak * _UNITY_WHEEL_FULL
    right = (forward - turn) / peak * _UNITY_WHEEL_FULL
    return [left, right, left, right]


class DelayLine:
    """固定晚 n 筆：每筆恰好送一次（IMU 視窗不重複、不遺失）。還沒滿 n 筆時回傳 None。"""

    def __init__(self, n: int) -> None:
        self.n = n
        self._items: deque = deque()

    def push(self, item):
        self._items.append(item)
        return self._items.popleft() if len(self._items) > self.n else None


def noisy_scan(msg: dict, levels: Levels, rng: random.Random) -> dict:
    """只加在有打到東西的射線；scanner* 真值欄位不動。"""
    out = copy.copy(msg)
    if levels.scan_noise_m and "ranges" in msg:
        hits = msg.get("hits", [True] * len(msg["ranges"]))
        out["ranges"] = [max(0.0, r + rng.gauss(0.0, levels.scan_noise_m)) if hit else r
                         for r, hit in zip(msg["ranges"], hits)]
    return out


class OdomError:
    """里程比例誤差（逐段累加）、陀螺偏差與比例誤差（航向與位移方向一起歪），以及掉幀時把 IMU 轉角併到下一筆。"""

    def __init__(self, levels: Levels, laser_x_m: float = 0.0) -> None:
        self.levels, self.laser_x_m = levels, laser_x_m
        self._last: tuple[float, float] | None = None
        self._reported = (0.0, 0.0)
        self._carry_turn = self._carry_s = 0.0
        self._heading_error = 0.0          # 累積的陀螺誤差（Unity 繞 +Y，rad）

    def skip(self, msg: dict) -> None:
        if msg.get("imuAvailable") and "imuWindowSeconds" in msg:
            window = float(msg["imuWindowSeconds"])
            self._carry_turn += float(msg["imuGyroY"]) * window
            self._carry_s += window

    def apply(self, msg: dict) -> dict:
        out = copy.copy(msg)
        if msg.get("imuAvailable"):
            gyro = float(msg["imuGyroY"])
            if self._carry_s:
                window = float(msg["imuWindowSeconds"])
                gyro = (gyro * window + self._carry_turn) / (window + self._carry_s)
                out["imuWindowSeconds"] = window + self._carry_s
                self._carry_turn = self._carry_s = 0.0
            out["imuGyroY"] = gyro * (1.0 + self.levels.gyro_scale_frac) + self.levels.gyro_bias_radps
        if msg.get("odomAvailable"):
            # odomX/Z 是雷射位置；實車輪式里程積分的是車體，所以先扣掉雷射力臂，只改車體的位移
            fx, fz = float(msg.get("odomForwardX", 0.0)), float(msg.get("odomForwardZ", 1.0))
            x = float(msg["odomX"]) - self.laser_x_m * fx
            z = float(msg["odomZ"]) - self.laser_x_m * fz
            if self._last is None:
                self._reported = (x, z)
            elif msg.get("imuAvailable") and (self.levels.gyro_bias_radps or self.levels.gyro_scale_frac):
                true_gyro = (float(out["imuGyroY"]) - self.levels.gyro_bias_radps) / (1.0 + self.levels.gyro_scale_frac)
                self._heading_error += ((float(out["imuGyroY"]) - true_gyro) * float(out["imuWindowSeconds"]))
            c, s = math.cos(self._heading_error), math.sin(self._heading_error)
            if self._last is not None:
                k = 1.0 + self.levels.odom_scale_frac
                dx, dz = (x - self._last[0]) * k, (z - self._last[1]) * k
                self._reported = (self._reported[0] + c * dx + s * dz,
                                  self._reported[1] - s * dx + c * dz)
            self._last = (x, z)
            fx, fz = c * fx + s * fz, -s * fx + c * fz
            out["odomForwardX"], out["odomForwardZ"] = fx, fz
            out["odomX"] = self._reported[0] + self.laser_x_m * fx
            out["odomZ"] = self._reported[1] + self.laser_x_m * fz
        return out


class Proxy:
    def __init__(self, levels: Levels, full_v: float, full_w: float, rates: dict[str, float],
                 seed: int, truth_out: str | None, laser_x_m: float) -> None:
        self.levels, self.full_v, self.full_w = levels, full_v, full_w
        self.delay_n = {name: round(levels.pose_delay_s * hz) for name, hz in rates.items()}
        self.rng = random.Random(seed)
        self.truth_out = truth_out
        self.laser_x_m = laser_x_m
        self.counts: Counter = Counter()

    async def serve(self) -> None:
        import websockets

        def handler(name):
            async def handle(unity, *_):
                try:
                    bridge = await websockets.connect(f"ws://127.0.0.1:{_PORTS[name] + _FORWARD_OFFSET}",
                                                      max_size=None, compression=None)
                except OSError:
                    return                      # 橋接節點還沒起來：斷開，Unity 每 3 s 會重連
                try:
                    tasks = [asyncio.create_task(self._to_unity(name, bridge, unity)),
                             asyncio.create_task(self._to_bridge(name, unity, bridge))]
                    done, pending = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
                    for task in pending:
                        task.cancel()
                    for task in done:
                        error = task.exception()
                        if error and not isinstance(error, websockets.ConnectionClosed):
                            raise error
                finally:
                    await bridge.close()
            return handle

        async with _serve_all(websockets, {port: handler(name) for name, port in _PORTS.items()}):
            print(f"擾動代理：{self.levels}，掃描晚 {self.delay_n['lidar']} 筆", flush=True)
            while True:
                await asyncio.sleep(30.0)
                print(f"轉送統計：{dict(self.counts)}", flush=True)

    async def _to_unity(self, name: str, bridge, unity) -> None:
        if name != "wheel":
            async for raw in bridge:
                await unity.send(raw)
            return
        queue: asyncio.Queue = asyncio.Queue()

        async def send_late():
            while True:
                due, raw = await queue.get()
                await asyncio.sleep(max(0.0, due - time.monotonic()))
                await unity.send(raw)

        sender = asyncio.create_task(send_late())
        try:
            async for raw in bridge:
                message = json.loads(raw)
                if message.get("topic") == "/wheel_speed":
                    message["msg"]["data"] = wheel_data(message["msg"]["data"], self.levels,
                                                        self.full_v, self.full_w)
                    raw = json.dumps(message)
                    self.counts["wheel"] += 1
                delay = self.levels.cmd_delay_s + self.rng.uniform(0.0, self.levels.jitter_s)
                queue.put_nowait((time.monotonic() + delay, raw))
        finally:
            sender.cancel()

    async def _to_bridge(self, name: str, unity, bridge) -> None:
        line = DelayLine(self.delay_n.get(name, 0))
        odom = OdomError(self.levels, self.laser_x_m)  # 每次 Unity 重連（Stop／Play）重新開始
        async for raw in unity:
            if name not in ("lidar", "camera"):
                await bridge.send(raw)
                continue
            if name == "lidar" and self.truth_out:
                from s03_truth_tap import _record
                _record(raw, self.truth_out)
            late = line.push(raw)
            if late is None:
                continue
            if name == "lidar":
                message = json.loads(late)
                if isinstance(message.get("msg"), dict):
                    if self.rng.random() < self.levels.drop_prob:
                        odom.skip(message["msg"])
                        message["msg"] = {}     # 橋接節點當成格式錯誤略過：掉一幀，不等逾時
                        self.counts["dropped"] += 1
                    else:
                        message["msg"] = odom.apply(noisy_scan(message["msg"], self.levels, self.rng))
                    late = json.dumps(message)
            self.counts[name] += 1
            await bridge.send(late)


class _serve_all:
    def __init__(self, websockets, handlers: dict) -> None:
        self._servers = [websockets.serve(h, "0.0.0.0", port, max_size=None, compression=None)
                         for port, h in handlers.items()]

    async def __aenter__(self):
        self._open = [await s.__aenter__() for s in self._servers]

    async def __aexit__(self, *exc):
        for s in self._servers:
            await s.__aexit__(*exc)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--level", required=True, help="configs/disturbance.yaml 的情境名：none、mild、harsh")
    ap.add_argument("--off", default="", help="逗號分隔的擾動欄位名，設成 0（找原因用）")
    ap.add_argument("--truth-out", help="同 s03_truth_tap.py 的真值檔")
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()
    params = yaml.safe_load((REPO / "ros2/wildbot_team_ros/config/unity_bridge_sim.yaml")
                            .read_text(encoding="utf-8"))["unity_bridge_node"]["ros__parameters"]
    off = tuple(filter(None, args.off.split(",")))
    proxy = Proxy(load_levels(REPO, args.level, off), params["full_scale_linear_mps"],
                  params["full_scale_angular_radps"],
                  {"lidar": params["scan_rate_hz"], "camera": params["camera_rate_hz"]},
                  args.seed, args.truth_out, params["laser_x_m"])
    try:
        asyncio.run(proxy.serve())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
