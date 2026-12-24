"""S13 夾取校正：在 Unity 量 approach_params_sim 的 blind_forward_m 與 arm_poses_sim.yaml 的 gripper_empty_margin_deg。

要量的兩個數：
- blind_forward_m：TargetApproach 在 TLN 距離 = grasp_distance_m 時對位完成，之後不看偵測直走這段距離。
  TLN 的點在熊貓朝相機的表面，比中心近約 SURFACE_OFFSET_M（S12 Unity 驗收：10 個點平面誤差 2.0–2.9 cm）。
  所以對位完成時熊貓中心約在 grasp_distance_m + SURFACE_OFFSET_M；夾得到的位置量到中心距離 d，
  blind_forward_m ≈ grasp_distance_m + SURFACE_OFFSET_M − d。
- gripper_empty_margin_deg：夾合後 /joint_states 的夾爪角度離 gripper_closed_deg 在這範圍內就算空夾。
  空夾實測 168.37°（S06）；夾著熊貓的角度 H 量到後，取空夾與 H 的中間，兩邊都留餘裕。

真值只做校正（決策 D12）：Unity 的 StudentTargetProbe（F10）記熊貓中心，轉 base_link 用橋接節點的相機靜態 TF。

步驟（WSL，已 source ROS 2 與工作區；只需要 unity_bridge_node，Unity 已按 Play）：
    python3 tools/s13_grasp_calib.py
    1. 鍵盤把車開到一隻熊貓前約 0.6 m、車頭對準
    2. python3 tools/sim_arm_teach.py pose GRASP（夾爪張開放低）
    3. 鍵盤慢慢往前，直到熊貓在兩指之間、可以夾的位置，停車，在 Game 視窗按 F10 → 印出中心距離與建議的 blind_forward_m
    4. python3 tools/sim_arm_teach.py goto 80 140 168（夾合），等手臂回報後按 F10 → 印出夾爪角度與建議的 margin
    5. python3 tools/sim_arm_teach.py pose CARRY，看熊貓有沒有被抬起；沒抬起就調整位置重來
    換一隻熊貓、從不同角度各做一次，取一致的值，記進 docs/test_log.md。
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from s12_localize_check import _new_block, parse_truth, to_base  # noqa: E402

SURFACE_OFFSET_M = 0.025       # TLN 點比熊貓中心近的距離（S12 驗收的平面誤差平均 2.5 cm）
GRASP_DISTANCE_M = 0.45        # mission.yaml approach_params_sim 的 grasp_distance_m
GRIPPER_CLOSED_DEG = 168.0     # arm_poses_sim.yaml 的 gripper_closed_deg
GRIPPER_EMPTY_DEG = 168.37     # 空夾實測（S06，docs/test_log.md）
MIN_GAP_DEG = 2.0              # 夾著與空夾的角度至少差這麼多，margin 才有意義


def suggest_blind_forward(center_distance_m: float, grasp_distance_m: float = GRASP_DISTANCE_M,
                          surface_offset_m: float = SURFACE_OFFSET_M) -> float:
    """夾得到的位置量到熊貓中心平面距離 → 對位完成後要盲走的距離（不會小於 0）。"""
    return max(0.0, grasp_distance_m + surface_offset_m - center_distance_m)


def suggest_empty_margin(holding_deg: float, closed_deg: float = GRIPPER_CLOSED_DEG,
                         empty_deg: float = GRIPPER_EMPTY_DEG) -> float | None:
    """夾著熊貓的夾爪角度 → 空夾判斷的 margin（度），取空夾與夾著的中間；兩者太接近時 None（分不出來）。"""
    empty_gap = abs(empty_deg - closed_deg)
    holding_gap = abs(holding_deg - closed_deg)
    if holding_gap - empty_gap < MIN_GAP_DEG:
        return None
    return (empty_gap + holding_gap) / 2.0


def main() -> int:
    parser = argparse.ArgumentParser(description="S13 夾取校正：盲走距離與空夾 margin")
    parser.add_argument("--truth-file", default="/mnt/d/PhysicalAI_final_project/Logs/s12_truth.txt")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--camera-frame", default="camera_color_optical_frame")
    parser.add_argument("--gripper-joint", default="gripper_joint")
    args = parser.parse_args()
    truth_path = Path(args.truth_file)

    import rclpy
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = rclpy.create_node("s13_grasp_calib")
    buf = Buffer()
    TransformListener(buf, node)
    gripper = {"deg": None}

    def on_joints(msg):
        if args.gripper_joint in msg.name:
            gripper["deg"] = math.degrees(msg.position[msg.name.index(args.gripper_joint)])

    node.create_subscription(JointState, "/joint_states", on_joints, 10)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    spin(1.0)
    last = parse_truth(truth_path.read_text(encoding="utf-8"))[-1] if truth_path.exists() else None
    after = (last.seq, last.unix) if last else (0, 0)
    print("等 F10（Ctrl+C 結束）")
    try:
        while True:
            block = _new_block(truth_path, *after)
            if block is None:
                spin(0.2)
                continue
            after = (block.seq, block.unix)
            try:
                tf = buf.lookup_transform(args.base_frame, args.camera_frame, Time())
            except TransformException as exc:
                print(f"  沒有 {args.base_frame}←{args.camera_frame} TF（{exc}）；橋接節點有在跑嗎？")
                continue
            t, q = tf.transform.translation, tf.transform.rotation
            print(f"F10 seq={block.seq}")
            nearest = None
            for target in block.targets:
                c = to_base((t.x, t.y, t.z), (q.x, q.y, q.z, q.w), target.optical)
                d = math.hypot(c[0], c[1])
                if nearest is None or d < nearest[1]:
                    nearest = (target.name, d, c)
            if nearest:
                name, d, c = nearest
                print(f"  最近的熊貓 {name}：中心平面距離 {d:.3f} m（base_link x={c[0]:.3f}、y={c[1]:+.3f}）"
                      f" → blind_forward_m 建議 {suggest_blind_forward(d):.3f}")
            if gripper["deg"] is None:
                print("  還沒有 /joint_states 的夾爪角度（Unity 手臂做完第一個指令後才有）")
            else:
                margin = suggest_empty_margin(gripper["deg"])
                text = "與空夾分不出來" if margin is None else f"夾著時 gripper_empty_margin_deg 建議 {margin:.1f}"
                print(f"  夾爪 {gripper['deg']:.2f}°（{text}；空夾實測 {GRIPPER_EMPTY_DEG}°）")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
