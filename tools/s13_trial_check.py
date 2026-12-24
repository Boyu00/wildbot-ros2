"""S13 驗收：MissionNode 以 mission_profile:=sim_task1 自主完成任務一，一次成功的連續試跑（驗收 2026-12-17 由 5 次 ≥ 4 次改成一次，PR #63）。

一次試跑成功＝三個條件都成立：
1. /team/mission_state 依序經過 GRASP、RELEASE，最後是 DONE，中間沒有 ESTOP；
2. 有一隻熊貓從開始到結束移動了 ≥ MIN_MOVE_M（真的被搬走，不是被推一下）；
3. 這隻熊貓結束時在起點（航點檔的 home）home_radius_m 內（mission.yaml，與 TaskPlanner 判斷到家用同一個值）。
「連續自主」（中間沒有人用鍵盤或重啟節點）由操作的人確認，腳本記不到。

熊貓的位置是真值（決策 D12，只做驗收）：Unity 的 StudentTargetProbe 按 F10 時，把每隻熊貓的
世界座標與相機的世界位置、朝向寫到 Logs/s12_truth.txt。世界座標轉 map：x = Unity Z、y = −Unity X
（configs/waypoints_sim_task2_3.yaml 的對照，S03 以起點的雷射真值確認）。
開始那次 F10 也用相機位置推回 base_link，印出車子離 home 多遠：差太多代表 LOCALIZE 的初始位姿不對。

用法（WSL，已 source ROS 2 與工作區；正式試跑記進 docs/test_log.md）：
    1. Unity 按 Play，車落定後在 Game 視窗按 F10（記開始位置）
    2. python3 tools/s13_trial_check.py            （看到「收到開始位置」再做下一步）
    3. ros2 launch wildbot_team_ros bringup.launch.py robot:=sim mission_profile:=sim_task1
    4. 狀態到 DONE 後，腳本提示時在 Game 視窗按 F10（記結束位置）
每次結果附加到 --out（JSON Lines）；python3 tools/s13_trial_check.py --summary 印出累計成功次數。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from s12_localize_check import TruthBlock, _new_block, parse_truth  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
REQUIRED_TRIALS = 1
REQUIRED_SUCCESSES = 1
MIN_MOVE_M = 0.3
CAMERA_X_M = 0.1025          # base_link → 相機的前後距離（unity_bridge_sim.yaml 的 camera_x_m；S22 改成實車位置後的值）
START_WARN_M = 0.15          # 開始位置離 home 超過這個距離就提醒
START_WARN_DEG = 10.0
START_MAX_AGE_S = 600.0      # 開始位置的 F10 要是最近按的，避免拿上一次的結束位置當開始


def unity_to_map(world_x: float, world_z: float) -> tuple[float, float]:
    return world_z, -world_x


def base_pose_from_camera(camera: tuple[float, float, float, float, float]) -> tuple[float, float, float]:
    """探針的相機世界位置與朝向 → base_link 在 map 的 (x, y, yaw)。"""
    wx, _wy, wz, fx, fz = camera
    cx, cy = unity_to_map(wx, wz)
    mx, my = unity_to_map(fx, fz)   # 方向向量用同一個換算
    yaw = math.atan2(my, mx)
    return cx - CAMERA_X_M * math.cos(yaw), cy - CAMERA_X_M * math.sin(yaw), yaw


def start_offset(block: TruthBlock, home: tuple[float, float, float]) -> tuple[float, float] | None:
    """車子開始位置離 home 的 (距離 m, 航向差 度)；舊探針沒記相機時 None。"""
    if block.camera is None:
        return None
    x, y, yaw = base_pose_from_camera(block.camera)
    dyaw = math.atan2(math.sin(yaw - home[2]), math.cos(yaw - home[2]))
    return math.hypot(x - home[0], y - home[1]), math.degrees(abs(dyaw))


def _map_positions(block: TruthBlock) -> dict[str, tuple[float, float]]:
    return {t.name: unity_to_map(t.world[0], t.world[2]) for t in block.targets if t.world is not None}


@dataclass
class Delivery:
    name: str
    moved_m: float
    to_home_m: float


def delivered_panda(start: TruthBlock, end: TruthBlock, home_xy: tuple[float, float]) -> Delivery | None:
    """開始與結束都有的熊貓中，移動最多的那隻；沒有共同的熊貓時 None。"""
    before, after = _map_positions(start), _map_positions(end)
    best = None
    for name in before.keys() & after.keys():
        moved = math.dist(before[name], after[name])
        if best is None or moved > best.moved_m:
            best = Delivery(name, moved, math.dist(after[name], home_xy))
    return best


def states_ok(states: list[str]) -> tuple[bool, str]:
    if "ESTOP" in states:
        return False, "中途急停"
    if not states or states[-1] != "DONE":
        return False, f"沒有到 DONE（最後是 {states[-1] if states else '無'}）"
    if "GRASP" not in states:
        return False, "沒有進 GRASP"
    if "RELEASE" not in states[states.index("GRASP"):]:
        return False, "夾取後沒有進 RELEASE"
    return True, ""


@dataclass
class Trial:
    passed: bool
    reason: str
    states: list[str]
    duration_s: float
    panda: str | None
    moved_m: float | None
    to_home_m: float | None
    start_offset_m: float | None
    start_offset_deg: float | None


def judge(states: list[str], duration_s: float, start: TruthBlock, end: TruthBlock,
          home: tuple[float, float, float], home_radius_m: float) -> Trial:
    ok, reason = states_ok(states)
    d = delivered_panda(start, end, home[:2])
    offset = start_offset(start, home)
    if ok:
        if d is None:
            ok, reason = False, "真值沒有世界座標（探針是舊版？）或開始、結束的熊貓對不上"
        elif d.moved_m < MIN_MOVE_M:
            ok, reason = False, f"沒有熊貓被搬走（最多移動 {d.moved_m:.2f} m）"
        elif d.to_home_m > home_radius_m:
            ok, reason = False, f"{d.name} 離起點 {d.to_home_m:.2f} m，超過 {home_radius_m} m"
    return Trial(ok, reason, states, duration_s, d.name if d else None, d.moved_m if d else None,
                 d.to_home_m if d else None, offset[0] if offset else None, offset[1] if offset else None)


def summary(trials: list[dict]) -> tuple[int, int, bool]:
    n_ok = sum(1 for t in trials if t.get("passed"))
    return n_ok, len(trials), len(trials) >= REQUIRED_TRIALS and n_ok >= REQUIRED_SUCCESSES


def load_home(waypoints_path: Path, mission_path: Path) -> tuple[tuple[float, float, float], float]:
    w = yaml.safe_load(waypoints_path.read_text(encoding="utf-8"))["home"]
    m = yaml.safe_load(mission_path.read_text(encoding="utf-8"))["mission_node"]["ros__parameters"]
    return (float(w["x"]), float(w["y"]), math.radians(float(w["yaw_deg"]))), float(m["home_radius_m"])


def _read_trials(path: Path) -> list[dict]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _print_summary(path: Path) -> int:
    trials = _read_trials(path)
    n_ok, n, passed = summary(trials)
    print(f"累計 {n} 次試跑，成功 {n_ok} 次（要 {REQUIRED_TRIALS} 次中 ≥ {REQUIRED_SUCCESSES} 次）："
          + ("通過" if passed else "未通過"))
    return 0 if passed else 1


def _wait_block(path: Path, after: tuple[int, int], spin, timeout_s: float) -> TruthBlock | None:
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        block = _new_block(path, *after)
        if block is not None:
            return block
        spin(0.2)
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description="S13 驗收：任務一一次試跑")
    parser.add_argument("--truth-file", default="/mnt/d/PhysicalAI_final_project/Logs/s12_truth.txt")
    parser.add_argument("--waypoints", default=str(REPO / "configs" / "waypoints_sim_task2_3.yaml"))
    parser.add_argument("--mission-yaml", default=str(REPO / "ros2" / "wildbot_team_ros" / "config" / "mission.yaml"))
    parser.add_argument("--timeout-s", type=float, default=900.0, help="從開始位置到 DONE 最多等多久")
    parser.add_argument("--out", default="s13_trials.jsonl")
    parser.add_argument("--summary", action="store_true", help="只印出 --out 的累計結果")
    args = parser.parse_args()
    out = Path(args.out)
    if args.summary:
        return _print_summary(out)

    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    home, home_radius = load_home(Path(args.waypoints), Path(args.mission_yaml))
    truth_path = Path(args.truth_file)
    blocks = parse_truth(truth_path.read_text(encoding="utf-8")) if truth_path.exists() else []
    if not blocks:
        print(f"{truth_path} 沒有真值：先在 Unity 按 Play、車落定後按 F10，再執行這支腳本")
        return 1
    start = blocks[-1]
    if time.time() - start.unix > START_MAX_AGE_S:
        print(f"最新的 F10 是 {time.time() - start.unix:.0f} s 前：這次 Play 後車落定再按一次 F10，再執行")
        return 1
    offset = start_offset(start, home)
    print(f"收到開始位置（seq={start.seq}，{len(start.targets)} 隻熊貓）")
    if offset is None:
        print("  探針沒有記相機位置（舊版 StudentTargetProbe），無法檢查起點")
    else:
        warn = offset[0] > START_WARN_M or offset[1] > START_WARN_DEG
        print(f"  車子離 home {offset[0]:.2f} m、航向差 {offset[1]:.1f}°" + ("：差太多，先確認 home" if warn else ""))

    rclpy.init()
    node = rclpy.create_node("s13_trial_check")
    states: list[str] = []

    def on_state(msg):
        if not states or states[-1] != msg.data:
            states.append(msg.data)
            print(f"  [{time.monotonic() - t0:6.1f} s] {msg.data}")

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, "/team/mission_state", on_state, latched)

    def spin(seconds):
        end_t = time.monotonic() + seconds
        while time.monotonic() < end_t:
            rclpy.spin_once(node, timeout_sec=0.05)

    print("現在啟動 bringup（mission_profile:=sim_task1）；等到 DONE")
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.timeout_s and not (states and states[-1] == "DONE"):
        spin(0.2)
    duration = time.monotonic() - t0
    print("在 Unity 的 Game 視窗按 F10（記結束位置）")
    end = _wait_block(truth_path, (start.seq, start.unix), spin, 300.0)
    node.destroy_node()
    rclpy.shutdown()
    if end is None:
        print("等不到結束的 F10，這次不記")
        return 1

    trial = judge(states, duration, start, end, home, home_radius)
    if trial.panda:
        print(f"  {trial.panda}：移動 {trial.moved_m:.2f} m，結束時離起點 {trial.to_home_m:.2f} m")
    print("  這次成功" if trial.passed else f"  這次失敗：{trial.reason}")
    with out.open("a", encoding="utf-8") as f:
        f.write(json.dumps(asdict(trial), ensure_ascii=False) + "\n")
    _print_summary(out)
    return 0 if trial.passed else 1


if __name__ == "__main__":
    sys.exit(main())
