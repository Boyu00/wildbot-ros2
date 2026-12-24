"""模擬手臂教點工具（S06）：經 unity_bridge_node 移動 Unity 手臂，量 configs/arm_poses_sim.yaml 的姿態。

只用在模擬：啟動時確認 /unity_bridge_node 在跑，否則拒絕（實車手臂要經 ArmSkills 與 ArmLimits，決策 D14）。
角度一律是實車慣例的關節角（度）；印出時一併列出換算後的 Unity axis1、axis2、gripper 角度，
方便記進 docs/test_log.md（換算表改了也能重算）。

Unity 手臂每個指令觀察 5 s 才回報，期間的新指令會被丟掉（決策 D10），所以每次都等結果再送下一個。

用法（在 WSL，source 過 ROS 2 與工作區、unity_bridge_node 執行中、Unity 已按 Play）：
    python3 tools/sim_arm_teach.py state
    python3 tools/sim_arm_teach.py goto 31.25 150 50.1      # arm_1 arm_2 gripper（度）
    python3 tools/sim_arm_teach.py nudge arm_2 -10          # 相對目前角度
    python3 tools/sim_arm_teach.py pose PRE_GRASP           # 送 arm_poses_sim.yaml 的姿態
    python3 tools/sim_arm_teach.py all                      # 依序送全部姿態，每個停下來等截圖
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "ros2" / "wildbot_team_ros"))

JOINTS = ("arm_1_joint", "arm_2_joint", "gripper_joint")
POSE_KEYS = {"arm_1_joint": "arm_1_deg", "arm_2_joint": "arm_2_deg", "gripper_joint": "gripper_deg"}
SHORT = {"arm_1": "arm_1_joint", "arm_2": "arm_2_joint", "gripper": "gripper_joint"}
POSE_ORDER = ("HOME", "PRE_GRASP", "GRASP", "CARRY", "RELEASE", "ABOVE_HANDLE", "PRESS_HANDLE")
POSES_PATH = REPO / "configs" / "arm_poses_sim.yaml"
MAPPING_PATH = REPO / "configs" / "arm_sim_mapping.yaml"


def pose_degrees(data: dict, name: str) -> list[float]:
    """從 arm_poses_sim.yaml 取出一個姿態，依 JOINTS 順序回傳角度（度）；未實測時報錯。"""
    poses = data.get("poses") or {}
    if name not in poses:
        raise ValueError(f"arm_poses_sim.yaml 沒有姿態 {name}（有：{sorted(poses)}）")
    values = [poses[name].get(POSE_KEYS[j]) for j in JOINTS]
    if any(v is None for v in values):
        raise ValueError(f"姿態 {name} 尚未實測：{dict(zip(JOINTS, values))}")
    return [float(v) for v in values]


def format_line(label: str, degrees: list[float], mapping) -> str:
    joints = "、".join(f"{j}={d:.2f}°" for j, d in zip(JOINTS, degrees))
    if mapping is None:
        return f"{label}：{joints}"
    try:
        unity = mapping.to_unity([math.radians(d) for d in degrees])
    except ValueError as exc:  # 到達值可能略超過 ±150°（例如 150.2°），只是印不出 Unity 角度，不影響結果
        return f"{label}：{joints}｜Unity 換算略過（{exc}）"
    axes = "、".join(f"{k}={v:.2f}°" for k, v in unity.items())
    return f"{label}：{joints}｜Unity {axes}"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("state", help="印出目前 /joint_states")
    goto = sub.add_parser("goto", help="送三個關節角（度）")
    goto.add_argument("degrees", nargs=3, type=float)
    nudge = sub.add_parser("nudge", help="相對目前角度移動一個關節（度）")
    nudge.add_argument("joint", choices=sorted(SHORT))
    nudge.add_argument("delta", type=float)
    pose = sub.add_parser("pose", help="送 arm_poses_sim.yaml 的一個姿態")
    pose.add_argument("name")
    sub.add_parser("all", help="依序送全部姿態，每個停下來等截圖")
    parser.add_argument("--poses", default=str(POSES_PATH))
    parser.add_argument("--duration", type=float, default=1.0, help="軌跡點 time_from_start（s）")
    args = parser.parse_args(argv)

    # ROS 相依只在真的要連線時才載入，讓 pose_degrees 等純函式可以不裝 ROS 測試
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from control_msgs.action import FollowJointTrajectory
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    from wildbot_team_ros.unity_codec import ArmSimMapping

    try:
        mapping = ArmSimMapping.from_yaml(str(MAPPING_PATH))
    except ValueError as exc:
        print(f"換算表無法使用：{exc}", file=sys.stderr)
        return 2

    rclpy.init()
    node = Node("sim_arm_teach")
    latest: dict[str, float] = {}

    def on_state(msg):
        for name, position in zip(msg.name, msg.position):
            latest[name] = position

    node.create_subscription(JointState, "/joint_states", on_state, 10)
    client = ActionClient(node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")

    def spin_for(seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def current() -> list[float] | None:
        if not all(j in latest for j in JOINTS):
            return None
        return [math.degrees(latest[j]) for j in JOINTS]

    def send(degrees: list[float]) -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [math.radians(d) for d in degrees]
        secs = int(args.duration)
        point.time_from_start = Duration(sec=secs, nanosec=int((args.duration - secs) * 1e9))
        goal.trajectory.points = [point]
        print(format_line("送出", degrees, mapping))
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        handle = future.result()
        if handle is None or not handle.accepted:
            print("目標被拒絕（手臂忙碌、換算表未填或超出 Unity ±150°）", file=sys.stderr)
            return False
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=15.0)
        wrapped = result_future.result()
        if wrapped is None:
            print("等不到結果（> 15 s）", file=sys.stderr)
            return False
        result = wrapped.result
        spin_for(0.5)
        reached = current()
        if reached is not None:
            print(format_line("到達", reached, mapping))
        ok = result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
        print(f"結果：error_code={result.error_code} {result.error_string}")
        return ok

    try:
        if not any(n == "unity_bridge_node" for n in _wait_node_names(node, spin_for)):
            print("找不到 /unity_bridge_node；本工具只用在模擬", file=sys.stderr)
            return 2
        if not client.wait_for_server(timeout_sec=5.0):
            print("找不到 /arm_controller/follow_joint_trajectory", file=sys.stderr)
            return 2
        spin_for(1.0)
        if args.cmd == "state":
            now = current()
            if now is None:
                print("還沒收到 /joint_states 的三個手臂關節", file=sys.stderr)
                return 1
            print(format_line("目前", now, mapping))
            return 0
        if args.cmd == "goto":
            return 0 if send(list(args.degrees)) else 1
        if args.cmd == "nudge":
            now = current()
            if now is None:
                print("還沒收到 /joint_states，無法相對移動", file=sys.stderr)
                return 1
            now[JOINTS.index(SHORT[args.joint])] += args.delta
            return 0 if send(now) else 1
        data = yaml.safe_load(Path(args.poses).read_text(encoding="utf-8"))
        if args.cmd == "pose":
            return 0 if send(pose_degrees(data, args.name)) else 1
        failures = 0
        for name in POSE_ORDER:
            print(f"--- {name}")
            if not send(pose_degrees(data, name)):
                failures += 1
            input("截圖後按 Enter 繼續…")
        print(f"完成：{len(POSE_ORDER) - failures}/{len(POSE_ORDER)} 個姿態到位")
        return 0 if failures == 0 else 1
    except ValueError as exc:
        print(exc, file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _wait_node_names(node, spin_for, timeout_s: float = 3.0) -> list[str]:
    end = time.monotonic() + timeout_s
    names: list[str] = []
    while time.monotonic() < end:
        names = node.get_node_names()
        if "unity_bridge_node" in names:
            break
        spin_for(0.2)
    return names


if __name__ == "__main__":
    sys.exit(main())
