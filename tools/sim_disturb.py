"""S20：過橋在擾動下的批次模擬，不需要 ROS 或 Unity。

    python tools/sim_disturb.py                 # 各情境＋harsh 的單一因素
    python tools/sim_disturb.py --trials 500

直接呼叫正式的 BridgeCrossing 與 SafetyGate，參數讀 mission.yaml、safety.yaml、robot_geometry.yaml；
擾動範圍與橋的尺寸讀 configs/disturbance.yaml。

模型是平面單輪車（unicycle）：座標 x 沿橋軸（入口 0、出口 entry_to_exit_m），y 是橫向偏移。
不模擬坡度、爬坡力、碰到護欄後的反彈（一碰就判失敗）、旋轉中心偏移。結果只用來比較行為的
相對穩健度，不是實車成功率。
"""
from __future__ import annotations

import argparse
import math
import random
import sys
from collections import Counter, deque
from dataclasses import dataclass, fields
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from common.behaviors.bridge import BridgeCrossing, BridgeParams  # noqa: E402
from common.safety import SafetyGate  # noqa: E402
from common.types import BehaviorStatus, Command, Observation, Pose2D  # noqa: E402

_PHYSICS_DT_S = 0.01
_MAGNITUDE_ONLY = ("pose_noise_m", "pose_noise_yaw_rad", "jitter_s", "drop_prob", "w_deadband_radps", "scan_noise_m")
_DELAYS = ("pose_delay_s", "cmd_delay_s")


@dataclass
class Disturbance:
    """範圍（run_batch 的輸入）或一次試驗的實際值（run_trial 的輸入）。全部預設 0＝沒有擾動。"""

    entry_lateral_m: float = 0.0     # Nav2 停在入口時的橫向偏移
    entry_yaw_deg: float = 0.0
    loc_lateral_m: float = 0.0       # 定位固定偏差：行為看到的位姿 = 真實 + 偏差
    loc_yaw_deg: float = 0.0
    pose_noise_m: float = 0.0        # 高斯雜訊標準差
    pose_noise_yaw_deg: float = 0.0
    pose_delay_s: float = 0.0
    cmd_delay_s: float = 0.0
    jitter_s: float = 0.0            # 每筆位姿、指令另加 0～這麼多
    drop_prob: float = 0.0           # 這個週期拿不到新位姿，沿用上一筆
    v_scale_frac: float = 0.0        # 實際速度 = 指令 × (1 + 值)
    w_scale_frac: float = 0.0
    yaw_drift_radps: float = 0.0     # 前進時的固定偏航（左右輪不一致）
    w_deadband_radps: float = 0.0    # 原地轉時小於此角速度轉不動
    scan_noise_m: float = 0.0        # 雷射距離的高斯雜訊標準差

    @staticmethod
    def from_dict(doc: dict) -> "Disturbance":
        known = {f.name for f in fields(Disturbance)}
        unknown = set(doc) - known
        if unknown:
            raise ValueError(f"不認得的擾動項目：{sorted(unknown)}")
        return Disturbance(**{k: float(v) for k, v in doc.items()})


@dataclass
class Setup:
    bridge_params: BridgeParams
    gate: SafetyGate
    car_half_length_m: float
    car_half_width_m: float
    rate_hz: float
    entry_to_bridge_m: float
    bridge_length_m: float
    entry_to_exit_m: float
    deck_inner_width_m: float
    rail_start_m: float            # 雷射看得到的護欄段（沿橋軸，入口為 0）
    rail_end_m: float
    scan_max_range_m: float


@dataclass
class TrialResult:
    outcome: str                  # success、rail_contact、behavior_failed、not_cleared、timeout
    max_abs_lateral_m: float      # 車中心偏離橋中線的最大值
    final_along_m: float
    duration_s: float


def _yaml(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def load_setup(repo: Path = REPO) -> Setup:
    mission = _yaml(repo / "ros2/wildbot_team_ros/config/mission.yaml")["mission_node"]["ros__parameters"]
    safety = _yaml(repo / "configs/safety.yaml")
    body = _yaml(repo / "ros2/wildbot_team_ros/config/robot_geometry.yaml")["sim"]
    geometry = _yaml(repo / "configs/disturbance.yaml")["geometry"]
    return Setup(
        bridge_params=BridgeParams(**yaml.safe_load(mission["bridge_params_sim"])),
        gate=SafetyGate(safety["max_v_mps"], safety["max_w_radps"], safety["stop_distance_m"]),
        car_half_length_m=max(body["body_front_m"], body["body_rear_m"]),
        car_half_width_m=max(body["body_left_m"], body["body_right_m"]),
        rate_hz=mission["rate_hz"],
        **geometry,
    )


def _touches_rail(setup: Setup, x: float, y: float, yaw: float) -> bool:
    """車體外框四角與左右邊中點，在橋的範圍內是否超出橋面淨寬。"""
    start = setup.entry_to_bridge_m
    end = start + setup.bridge_length_m
    c, s = math.cos(yaw), math.sin(yaw)
    for ahead in (-setup.car_half_length_m, 0.0, setup.car_half_length_m):
        for left in (-setup.car_half_width_m, setup.car_half_width_m):
            px, py = x + ahead * c - left * s, y + ahead * s + left * c
            if start <= px <= end and abs(py) > setup.deck_inner_width_m / 2:
                return True
    return False


def synth_scan(setup: Setup, x: float, y: float, yaw: float, noise_m: float,
               rng: random.Random) -> tuple[list[float], list[float]]:
    """雷射（視為在車中心）看到的護欄內面。照 2026-12-12 的 Unity bag：車一上坡道就看不到護欄。"""
    angles = [math.radians(a) for a in range(-60, 61, 2)]
    ranges = [math.inf] * len(angles)
    if x >= setup.entry_to_bridge_m:
        return ranges, angles
    for i, angle in enumerate(angles):
        dx, dy = math.cos(yaw + angle), math.sin(yaw + angle)
        if abs(dy) < 1e-9:
            continue
        for face in (-setup.deck_inner_width_m / 2, setup.deck_inner_width_m / 2):
            distance = (face - y) / dy
            if 0.0 < distance <= setup.scan_max_range_m and setup.rail_start_m <= x + distance * dx <= setup.rail_end_m:
                ranges[i] = min(ranges[i], distance + rng.gauss(0.0, noise_m))
    return ranges, angles


def run_trial(setup: Setup, d: Disturbance, seed: int) -> TrialResult:
    rng = random.Random(seed)
    behavior = BridgeCrossing(setup.bridge_params)
    behavior.reset(Pose2D(0.0, 0.0, 0.0), Pose2D(setup.entry_to_exit_m, 0.0, 0.0))

    x, y, yaw = 0.0, d.entry_lateral_m, math.radians(d.entry_yaw_deg)
    history = deque([(0.0, x, y, yaw)])
    pending: list[tuple[float, float, float]] = []      # (生效時間, v, w)
    v_cmd = w_cmd = 0.0
    seen: Pose2D | None = None
    scan: tuple[list[float], list[float]] = ([], [])
    period = round(1.0 / setup.rate_hz / _PHYSICS_DT_S)
    stop_at: float | None = None
    finished: str | None = None
    max_lateral = abs(y)
    step = 0
    limit_s = setup.bridge_params.timeout_s + 5.0

    while True:
        t = step * _PHYSICS_DT_S
        if finished is None and step % period == 0:
            if seen is None or rng.random() >= d.drop_prob:
                wanted = t - d.pose_delay_s - rng.uniform(0.0, d.jitter_s)
                while len(history) > 1 and history[1][0] <= wanted - d.jitter_s:
                    history.popleft()
                px, py, pyaw = history[0][1:]
                for stamp, hx, hy, hyaw in history:
                    if stamp > wanted:
                        break
                    px, py, pyaw = hx, hy, hyaw
                scan = synth_scan(setup, px, py, pyaw, d.scan_noise_m, rng)
                seen = Pose2D(px + rng.gauss(0.0, d.pose_noise_m),
                              py + d.loc_lateral_m + rng.gauss(0.0, d.pose_noise_m),
                              pyaw + math.radians(d.loc_yaw_deg + rng.gauss(0.0, d.pose_noise_yaw_deg)))
            obs = Observation(stamp_s=t, pose=seen, front_min_m=math.inf, rear_min_m=math.inf,
                              ranges_m=scan[0], angles_rad=scan[1])
            cmd, status = behavior.step(obs)
            if status is not BehaviorStatus.RUNNING:
                cmd = Command()
                finished = "success" if status is BehaviorStatus.SUCCEEDED else "behavior_failed"
            cmd = setup.gate.filter(cmd, obs)
            apply_at = t + d.cmd_delay_s + rng.uniform(0.0, d.jitter_s)
            pending.append((apply_at, cmd.v_mps, cmd.w_radps))
            if finished is not None:
                stop_at = apply_at

        while pending and pending[0][0] <= t + 1e-9:
            _, v_cmd, w_cmd = pending.pop(0)

        v = v_cmd * (1.0 + d.v_scale_frac)
        w = w_cmd * (1.0 + d.w_scale_frac)
        if v == 0.0 and abs(w) < d.w_deadband_radps:
            w = 0.0
        if v != 0.0:
            w += d.yaw_drift_radps
        x += v * math.cos(yaw) * _PHYSICS_DT_S
        y += v * math.sin(yaw) * _PHYSICS_DT_S
        yaw += w * _PHYSICS_DT_S
        step += 1
        history.append((step * _PHYSICS_DT_S, x, y, yaw))
        max_lateral = max(max_lateral, abs(y))

        if _touches_rail(setup, x, y, yaw):
            return TrialResult("rail_contact", max_lateral, x, t)
        if stop_at is not None and t >= stop_at:
            break
        if t > limit_s:
            return TrialResult("timeout", max_lateral, x, t)

    if finished == "success":
        rear_off_m = setup.entry_to_bridge_m + setup.bridge_length_m + setup.car_half_length_m
        if x < rear_off_m:
            finished = "not_cleared"
    return TrialResult(finished, max_lateral, x, t)


def sample(ranges: Disturbance, rng: random.Random) -> Disturbance:
    values = {}
    for f in fields(Disturbance):
        limit = getattr(ranges, f.name)
        if f.name in _MAGNITUDE_ONLY:
            values[f.name] = limit
        elif f.name in _DELAYS:
            values[f.name] = rng.uniform(0.0, limit)
        else:
            values[f.name] = rng.uniform(-limit, limit)
    return Disturbance(**values)


def run_batch(setup: Setup, ranges: Disturbance, trials: int, seed: int) -> dict:
    rng = random.Random(seed)
    results = [run_trial(setup, sample(ranges, rng), rng.randrange(2 ** 31)) for _ in range(trials)]
    lateral = sorted(r.max_abs_lateral_m for r in results)
    outcomes = Counter(r.outcome for r in results)
    return {
        "success_rate": outcomes["success"] / trials,
        "outcomes": dict(sorted(outcomes.items())),
        "lateral_p50_m": round(lateral[trials // 2], 3),
        "lateral_p95_m": round(lateral[min(trials - 1, int(trials * 0.95))], 3),
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trials", type=int)
    ap.add_argument("--seed", type=int)
    args = ap.parse_args(argv)
    doc = _yaml(REPO / "configs/disturbance.yaml")
    trials = args.trials or doc["trials"]
    seed = doc["seed"] if args.seed is None else args.seed
    setup = load_setup()
    presets = {name: Disturbance.from_dict(values or {}) for name, values in doc["presets"].items()}

    def show(label: str, ranges: Disturbance) -> None:
        r = run_batch(setup, ranges, trials, seed)
        failures = {k: v for k, v in r["outcomes"].items() if k != "success"}
        print(f"{label:<22}{r['success_rate']:7.1%}  橫向 p50 {r['lateral_p50_m']:.3f} m、"
              f"p95 {r['lateral_p95_m']:.3f} m  失敗 {failures}")

    print(f"每列 {trials} 次，seed {seed}")
    for name, ranges in presets.items():
        show(name, ranges)
    print("\nharsh 的單一因素（其他為 0）")
    for name, value in (doc["presets"]["harsh"] or {}).items():
        show(name, Disturbance.from_dict({name: value}))
    print("\nharsh 拿掉一項（抓組合效應）")
    for name in doc["presets"]["harsh"] or {}:
        rest = {k: v for k, v in doc["presets"]["harsh"].items() if k != name}
        show("−" + name, Disturbance.from_dict(rest))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
