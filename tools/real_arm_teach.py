#!/usr/bin/env python3
"""實車手臂教點工具（M01）：量 configs/arm_poses_real.yaml 的姿態與夾爪角度。

模擬版是 tools/sim_arm_teach.py；這支只用在實車：看到 /unity_bridge_node 就拒絕。
每個指令都先經 ArmLimits 夾限（configs/safety.yaml，決策 D14、D25），夾限後的值和要求不同時會印出來。
新程式第一次上車先慢（D14）：time_from_start 預設 3 s，nudge 一次最多 15°。
實車手臂動作時要有人在旁，隨時能 Ctrl+C 或關電源（原則 III）。

用法（車上本組容器內，上游 00_start_all.sh 已啟動、source 過工作區）：
    python3 tools/real_arm_teach.py state                    # 印出 /joint_states 的三個手臂關節（度）
    python3 tools/real_arm_teach.py goto 120 120 200         # arm_1 arm_2 gripper（度）
    python3 tools/real_arm_teach.py nudge arm_2 -5           # 相對目前角度
    python3 tools/real_arm_teach.py pose HOME                # 送 arm_poses_real.yaml 的姿態
    python3 tools/real_arm_teach.py record HOME              # 印出目前角度的 YAML，貼進 arm_poses_real.yaml
    python3 tools/real_arm_teach.py watch                    # 連續印夾爪角度與溫度（量空夾／夾罐用），Ctrl+C 結束
    python3 tools/real_arm_teach.py grip-sample empty --out grip.yaml   # 原地夾合 → 記夾爪角度 → 張開（各 ≥ 5 次）
    python3 tools/real_arm_teach.py grip-sample can --out grip.yaml     # 夾直立罐；之後 tools/m01_gripper_margin.py grip.yaml
    python3 tools/real_arm_teach.py transitions grasp        # 照 ArmSkills 的順序逐步走（每步按 Enter），驗直接移動不會撞
    python3 tools/real_arm_teach.py transitions door         # HOME → ABOVE_HANDLE → PRESS_HANDLE → HOME（M04）

transitions 的順序（ArmSkills 一次送到目標、不走中間點，所以這些相鄰姿態之間的直接移動都要在車上看過）：
    grasp：HOME → PRE_GRASP → GRASP → GRASP（夾合）→ CARRY（夾合）→ RELEASE → HOME
    door ：HOME → ABOVE_HANDLE → PRESS_HANDLE → HOME（DoorOpening，S09 分支）
"""
from __future__ import annotations

import argparse
import datetime
import math
import sys
import time
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from sim_arm_teach import JOINTS, POSE_KEYS, SHORT, pose_degrees  # noqa: E402

POSES_PATH = REPO / "configs" / "arm_poses_real.yaml"
SAFETY_PATH = REPO / "configs" / "safety.yaml"
MAX_NUDGE_DEG = 15.0
STARTUP_WAIT_S = 8.0   # 啟動後等 /joint_states 的上限（s）
GRIP_SETTLE_S = 1.5   # 夾合指令回結果後再等多久才讀夾爪角度（上游防卡死會在夾住後退約 2.4°）

# ArmSkills（M05）與 DoorOpening（S09）實際會接著送的姿態；(姿態, 夾爪改成 gripper_closed_deg)
SEQUENCES = {
    "grasp": [("HOME", False), ("PRE_GRASP", False), ("GRASP", False), ("GRASP", True), ("CARRY", True),
              ("RELEASE", False), ("HOME", False)],
    "door": [("HOME", False), ("ABOVE_HANDLE", False), ("PRESS_HANDLE", False), ("HOME", False)],
}

HOLD_TIME_S = 0.5        # Ctrl+C 後「停在目前角度」目標的 time_from_start
STOP_WAIT_S = 1.0        # Ctrl+C 後等目標回覆／取消回覆的上限


class GoalTracker:
    """記住送出中的手臂目標，Ctrl+C 時才知道要取消誰。不依賴 rclpy，測試用假物件。

    兩個階段都要記：send_goal_async 還沒回覆（goal_future）與已被接受（handle）。
    只記 handle 的話，在等「接受」的那一小段按 Ctrl+C，目標仍會被接受，手臂照樣走到底。
    """

    def __init__(self) -> None:
        self.goal_future = None
        self.handle = None

    def sent(self, goal_future) -> None:
        self.goal_future, self.handle = goal_future, None

    def accepted(self, handle) -> None:
        self.handle = handle

    def finished(self) -> None:
        self.goal_future, self.handle = None, None

    def in_flight(self) -> bool:
        return self.goal_future is not None or self.handle is not None


def stop_arm(tracker: GoalTracker, spin_until, send_hold, log) -> bool:
    """取消進行中的手臂目標，再送一次「停在目前角度」（原則 III）。

    spin_until(future, timeout_s)：轉 ROS 直到 future 完成或逾時。
    send_hold()：送出目前角度的目標，送出成功回傳 True。
    log(str)：給操作者看的訊息。
    回傳 True 代表「取消被接受」或「停住目標已送出」至少一項成立；False 時要人關電源。
    沒有進行中的目標時什麼都不送，回傳 True。
    """
    if not tracker.in_flight():
        return True
    handle = tracker.handle
    if handle is None:
        # 目標已送出、還沒回覆：先等回覆，被接受就要取消，否則手臂會走到底
        spin_until(tracker.goal_future, STOP_WAIT_S)
        if tracker.goal_future.done():
            handle = tracker.goal_future.result()
    tracker.finished()
    cancelled = False
    if handle is None:
        log("目標送出後還沒收到回覆，無法取消；改送停住目標")
    elif not handle.accepted:
        log("目標沒有被接受，手臂不會照它動")
    else:
        log("Ctrl+C：取消手臂目標")
        cancel = handle.cancel_goal_async()
        spin_until(cancel, STOP_WAIT_S)
        response = cancel.result() if cancel.done() else None
        cancelled = response is not None and len(response.goals_canceling) > 0
        log("控制器已接受取消" if cancelled else "取消沒有被接受")
    held = send_hold()
    log("已送出「停在目前角度」目標" if held else "停住目標沒送出（讀不到目前角度或控制器拒絕）")
    if not (cancelled or held):
        log("手臂可能還在動，必要時關電源")
    else:
        log("手臂有沒有停在原地要人看（待 M06 實車確認）")
    return cancelled or held


def load_limits(path: Path = SAFETY_PATH):
    """configs/safety.yaml 的 arm_limits_deg → ArmLimits（rad）。讀不到就不送指令（D25）。"""
    from common.safety import ArmLimits

    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    limits = data.get("arm_limits_deg")
    if not isinstance(limits, dict) or any(j not in limits for j in JOINTS):
        raise ValueError(f"{path} 缺少 arm_limits_deg 的 {JOINTS}")
    return ArmLimits({j: (math.radians(lo), math.radians(hi)) for j, (lo, hi) in limits.items()})


def clamp_degrees(limits, degrees: list[float]) -> list[float]:
    return [math.degrees(limits.clamp_rad(j, math.radians(d))) for j, d in zip(JOINTS, degrees)]


def checked_closed_deg(limits, closed_deg: float) -> float:
    """grip-sample 的夾合角度。超出夾限時丟 ValueError：margin 以實際送出的夾合角度為基準，
    夾限改了值就和 ArmSkills 會用的 gripper_closed_deg 對不上。"""
    sent = math.degrees(limits.clamp_rad("gripper_joint", math.radians(closed_deg)))
    if abs(sent - closed_deg) > 1e-6:
        raise ValueError(f"gripper_closed_deg {closed_deg:.1f}° 超出夾限（送出會變成 {sent:.1f}°）：先改 arm_poses_real.yaml")
    return sent


def record_snippet(name: str, degrees: list[float]) -> str:
    lines = [f"  {name}:"]
    for joint, value in zip(JOINTS, degrees):
        lines.append(f"    {POSE_KEYS[joint]}: {value:.1f}")
    return "\n".join(lines)


def transition_steps(data: dict, sequence: str) -> list[tuple[str, list[float]]]:
    """SEQUENCES 的一個順序 → [(標籤, 三軸角度)]；有姿態或 gripper_closed_deg 還是 null 時丟 ValueError。"""
    if sequence not in SEQUENCES:
        raise ValueError(f"沒有順序 {sequence}（有：{sorted(SEQUENCES)}）")
    steps = []
    for name, closed in SEQUENCES[sequence]:
        degrees = pose_degrees(data, name)
        label = name
        if closed:
            if data.get("gripper_closed_deg") is None:
                raise ValueError("gripper_closed_deg 尚未實測，走不了夾合的步驟")
            degrees[JOINTS.index("gripper_joint")] = float(data["gripper_closed_deg"])
            label = f"{name}（夾合）"
        steps.append((label, degrees))
    return steps


def append_grip_sample(path: Path, kind: str, closed_deg: float, measured_deg: float) -> dict:
    """把一次夾爪角度追加到 grip-sample 的 YAML（m01_gripper_margin.py 的輸入）；closed_deg 不同時丟 ValueError。"""
    data = yaml.safe_load(path.read_text(encoding="utf-8")) if path.exists() else None
    data = data or {}
    if data.get("closed_deg") is not None and abs(float(data["closed_deg"]) - closed_deg) > 1e-6:
        raise ValueError(f"{path} 的 closed_deg 是 {data['closed_deg']}，這次送 {closed_deg}：換一個檔案")
    data["closed_deg"] = closed_deg
    data.setdefault("empty", [])
    data.setdefault("can", [])
    data[kind].append(round(measured_deg, 2))
    path.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return data


def _fmt(degrees: list[float]) -> str:
    return "、".join(f"{j}={d:.2f}°" for j, d in zip(JOINTS, degrees))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("state", help="印出目前 /joint_states")
    goto = sub.add_parser("goto", help="送三個關節角（度）")
    goto.add_argument("degrees", nargs=3, type=float)
    nudge = sub.add_parser("nudge", help=f"相對目前角度移動一個關節（度，|delta| ≤ {MAX_NUDGE_DEG:.0f}）")
    nudge.add_argument("joint", choices=sorted(SHORT))
    nudge.add_argument("delta", type=float)
    pose = sub.add_parser("pose", help="送 arm_poses_real.yaml 的一個姿態")
    pose.add_argument("name")
    record = sub.add_parser("record", help="印出目前角度的 YAML 片段")
    record.add_argument("name")
    sub.add_parser("watch", help="連續印夾爪角度與 /arm_joint_temperatures")
    grip = sub.add_parser("grip-sample", help="原地夾合、記錄夾爪角度、再張開（量 gripper_empty_margin_deg）")
    grip.add_argument("kind", choices=("empty", "can"))
    grip.add_argument("--out", required=True, help="追加到這個 YAML（m01_gripper_margin.py 的輸入）")
    trans = sub.add_parser("transitions", help="照任務順序逐步移動姿態，每步按 Enter 才送")
    trans.add_argument("sequence", choices=sorted(SEQUENCES))
    parser.add_argument("--poses", default=str(POSES_PATH))
    parser.add_argument("--duration", type=float, default=3.0, help="軌跡點 time_from_start（s）")
    args = parser.parse_args(argv)

    if args.cmd == "nudge" and abs(args.delta) > MAX_NUDGE_DEG:
        print(f"nudge 一次最多 {MAX_NUDGE_DEG:.0f}°，收到 {args.delta}", file=sys.stderr)
        return 2
    try:
        limits = load_limits()
    except (OSError, ValueError) as exc:
        print(f"夾限讀不到，不送手臂指令：{exc}", file=sys.stderr)
        return 2

    import rclpy
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray
    from trajectory_msgs.msg import JointTrajectoryPoint

    # 不用 rclpy 的訊號處理：它會在 Ctrl+C 時先關掉 context，之後就送不出取消（e04_stop_check.py 同樣做法）
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("real_arm_teach")
    tracker = GoalTracker()   # 進行中的 FollowJointTrajectory 目標；Ctrl+C 時要取消
    latest: dict[str, float] = {}
    temps: list[float] = []

    def on_state(msg):
        for name, position in zip(msg.name, msg.position):
            latest[name] = position

    def on_temp(msg):
        temps[:] = list(msg.data)

    node.create_subscription(JointState, "/joint_states", on_state, 10)
    node.create_subscription(Float64MultiArray, "/arm_joint_temperatures", on_temp, 10)
    client = ActionClient(node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")

    def spin_for(seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def current() -> list[float] | None:
        if not all(j in latest for j in JOINTS):
            return None
        return [math.degrees(latest[j]) for j in JOINTS]

    def spin_until(future, timeout_s: float) -> None:
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)

    def make_goal(degrees: list[float], duration_s: float):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [math.radians(d) for d in degrees]
        secs = int(duration_s)
        point.time_from_start = Duration(sec=secs, nanosec=int((duration_s - secs) * 1e9))
        goal.trajectory.points = [point]
        return goal

    def send_hold() -> bool:
        """送「停在目前角度」：取消不被接受時，新目標也會蓋掉舊目標。只等接受，不等結果。"""
        spin_for(0.1)   # 更新 /joint_states
        now = current()
        if now is None:
            return False
        future = client.send_goal_async(make_goal(clamp_degrees(limits, now), HOLD_TIME_S))
        spin_until(future, STOP_WAIT_S)
        handle = future.result() if future.done() else None
        return handle is not None and handle.accepted

    def log_err(text: str) -> None:
        print(text, file=sys.stderr)

    def send(requested: list[float]) -> bool:
        degrees = clamp_degrees(limits, requested)
        if any(abs(a - b) > 1e-6 for a, b in zip(degrees, requested)):
            print(f"夾限：要求 {_fmt(requested)} → 送出 {_fmt(degrees)}")
        print(f"送出：{_fmt(degrees)}（{args.duration:.1f} s）")
        future = client.send_goal_async(make_goal(degrees, args.duration))
        tracker.sent(future)   # 先記再等：等回覆期間按 Ctrl+C 也要能取消
        spin_until(future, 5.0)
        handle = future.result() if future.done() else None
        if handle is None:
            print("5 s 內沒收到控制器回覆，取消", file=sys.stderr)
            stop_arm(tracker, spin_until, send_hold, log_err)
            return False
        if not handle.accepted:
            tracker.finished()
            print("目標被拒絕", file=sys.stderr)
            return False
        tracker.accepted(handle)
        result_future = handle.get_result_async()
        spin_until(result_future, args.duration + 10.0)
        wrapped = result_future.result() if result_future.done() else None
        if wrapped is None:
            print(f"等不到結果（> {args.duration + 10.0:.0f} s），取消", file=sys.stderr)
            stop_arm(tracker, spin_until, send_hold, log_err)
            return False
        tracker.finished()
        spin_for(0.5)
        reached = current()
        if reached is not None:
            print(f"到達：{_fmt(reached)}")
        result = wrapped.result
        print(f"結果：error_code={result.error_code} {result.error_string}")
        return result.error_code == FollowJointTrajectory.Result.SUCCESSFUL

    try:
        # 車上節點多（Nav2、相機）時 DDS 探索加第一筆資料要超過 1 s（2026-12-15 實車）；最多等 STARTUP_WAIT_S，收到就繼續
        deadline = time.monotonic() + STARTUP_WAIT_S
        spin_for(1.0)
        while current() is None and time.monotonic() < deadline:
            spin_for(0.2)
        if "unity_bridge_node" in node.get_node_names():
            print("看到 /unity_bridge_node：這是模擬，請用 tools/sim_arm_teach.py", file=sys.stderr)
            return 2
        now = current()
        if now is None:
            print(f"{STARTUP_WAIT_S:.0f} s 內沒收到 /joint_states 的三個手臂關節（上游 kros_car 有沒有啟動？ROS_DOMAIN_ID 對嗎？）",
                  file=sys.stderr)
            return 2
        if args.cmd == "state":
            print(f"目前：{_fmt(now)}" + (f"｜溫度 {temps} °C" if temps else ""))
            return 0
        if args.cmd == "record":
            print(f"# {datetime.date.today().isoformat()} real_arm_teach record（/joint_states 實際角度）")
            print(record_snippet(args.name, now))
            return 0
        if args.cmd == "watch":
            print("Ctrl+C 結束")
            while True:
                spin_for(0.5)
                now = current()
                if now is None:
                    print(f"{time.strftime('%H:%M:%S')} 沒有 /joint_states 的三個手臂關節（USB 斷線？）")
                    continue
                print(f"{time.strftime('%H:%M:%S')} {_fmt(now)}" + (f"｜溫度 {temps} °C" if temps else ""))
        if not client.wait_for_server(timeout_sec=5.0):
            print("找不到 /arm_controller/follow_joint_trajectory", file=sys.stderr)
            return 2
        if args.cmd == "goto":
            return 0 if send(list(args.degrees)) else 1
        if args.cmd == "nudge":
            now[JOINTS.index(SHORT[args.joint])] += args.delta
            return 0 if send(now) else 1
        data = yaml.safe_load(Path(args.poses).read_text(encoding="utf-8"))
        if args.cmd == "grip-sample":
            closed, opened = data.get("gripper_closed_deg"), data.get("gripper_open_deg")
            if closed is None or opened is None:
                print("arm_poses_real.yaml 的 gripper_closed_deg、gripper_open_deg 要先填（M01 步驟 2）", file=sys.stderr)
                return 2
            gi = JOINTS.index("gripper_joint")
            closed_sent = checked_closed_deg(limits, float(closed))
            target = list(now)
            target[gi] = closed_sent
            ok = send(target)   # 夾到東西時到不了全合，結果可能不是成功；以實際角度為準
            spin_for(GRIP_SETTLE_S)
            reached = current()
            if reached is None:
                print("夾合後讀不到 /joint_states，這次不記錄", file=sys.stderr)
                return 1
            measured = reached[JOINTS.index("gripper_joint")]
            saved = append_grip_sample(Path(args.out), args.kind, closed_sent, measured)
            print(f"{args.kind}：夾爪 {measured:.2f}°（離全合 {abs(measured - closed_sent):.2f}°，"
                  f"指令{'成功' if ok else '未回報成功'}）｜累計 empty {len(saved['empty'])}、can {len(saved['can'])} 次")
            target[JOINTS.index("gripper_joint")] = float(opened)
            return 0 if send(target) else 1
        if args.cmd == "transitions":
            steps = transition_steps(data, args.sequence)
            print(f"目前：{_fmt(now)}。第一步會從目前姿勢直接移到 {steps[0][0]}；先確認這段不會撞到。")
            for i, (label, degrees) in enumerate(steps, 1):
                answer = input(f"[{i}/{len(steps)}] → {label} {_fmt(degrees)}：Enter 送出、q 結束 ").strip().lower()
                if answer == "q":
                    return 1
                if not send(degrees):
                    print(f"第 {i} 步 {label} 沒有回報成功，停止", file=sys.stderr)
                    return 1
            print(f"{args.sequence} 順序走完 {len(steps)} 步；有沒有撞到車體、相機或擋住相機要人看，記進 docs/test_log.md")
            return 0
        return 0 if send(pose_degrees(data, args.name)) else 1
    except KeyboardInterrupt:
        stop_arm(tracker, spin_until, send_hold, log_err)
        return 130
    except ValueError as exc:
        print(exc, file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
