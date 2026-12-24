#!/usr/bin/env python3
"""M02 實車抓罐（不開 Nav2、不開 AMCL）：偵測 → 定位 → TargetApproach 對位前進 → 夾取 → 確認 → CARRY。

只放在 tools/，不改 MissionNode 與狀態機。沿用：
- common/behaviors/target_approach.py 的 TargetApproach，參數是 mission.yaml 的 approach_params_field；
- ros2/wildbot_team_ros/wildbot_team_ros/arm_skills.py 的 ArmSkills（hold：到不了就維持當前位置）與 configs/arm_poses_real.yaml；
- configs/safety.yaml 的速度上限（SafetyGate）與手臂夾限（ArmLimits）。

流程：檢查夾爪溫度 → HOME（手臂伸出，收合會擋相機）→ 等看到罐子（不動車）→ 每拍 TargetApproach.step 送
/base_controller/cmd_vel → 到 grasp 距離後盲走 → GRASP、夾爪合、用 /joint_states 判斷有沒有夾到 → CARRY →
停車，印出結果與耗時。位姿用里程計（預設 /odometry/filtered）：TargetApproach 只用位姿差算前進距離，不需要 map。

安全（AGENTS.md 原則 III）：
- 組員 A 必須在車旁、手放在急停上；第一次上車盲走速度砍半（--blind-speed-scale 0.5，預設）；接近階段的倍率是 --speed-scale（預設 1.0，最大 0.15 m/s）。
- Ctrl+C：送零速、取消進行中的手臂目標、再送「維持當前位置」。
- 夾爪溫度 > --max-temp-c（預設 60 °C）、讀到 nan 或沒讀到：拒絕開始（nan 或角度凍結先重啟 compose-kros_car-1）。
- 每次試跑後張開夾爪（結果印完後按 Enter；失敗時自動回 HOME 張開）。

用法（車上本組容器內，上游 00_start_all.sh 與 bringup.launch.py robot:=real mission:=false perception:=true 已啟動）：
    python3 tools/m02_grasp_only.py --watch      # 不動車、不動手臂：每秒印罐子的距離、方位、夾爪溫度（步驟 2）
    python3 tools/m02_grasp_only.py              # 試跑一次
    python3 tools/m02_grasp_only.py --speed-scale 1.0 --log-file trials.jsonl
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "ros2" / "wildbot_team_ros"))

from common.behaviors.target_approach import ApproachParams, TargetApproach  # noqa: E402
from common.safety import ArmLimits, SafetyGate  # noqa: E402
from common.types import BehaviorStatus, Command, Detection, Observation, Pose2D  # noqa: E402
from wildbot_team_ros._ros_io_math import box_xyxy, yaw_from_quaternion  # noqa: E402

MISSION_YAML = REPO / "ros2" / "wildbot_team_ros" / "config" / "mission.yaml"
MISSION_FIELD_YAML = REPO / "ros2" / "wildbot_team_ros" / "config" / "mission_field.yaml"
SAFETY_YAML = REPO / "configs" / "safety.yaml"
POSES_YAML = REPO / "configs" / "arm_poses_real.yaml"
CMD_VEL_TOPIC = "/base_controller/cmd_vel"
TEMP_TOPIC = "/arm_joint_temperatures"      # Float64MultiArray：arm_1、arm_2、夾爪（°C）
JOINTS = ("arm_1_joint", "arm_2_joint", "gripper_joint")
TARGET_LABEL = "coke_can"


# --------------------------------------------------------------------------- 純邏輯（不需要 ROS）

@dataclass
class TrialResult:
    success: bool
    reason: str
    approach_to_carry_s: float | None = None   # 從第一次 TargetApproach.step 到 CARRY 完成
    total_s: float | None = None               # 從 HOME 開始到結束
    start_distance_m: float | None = None      # 開始對位時罐子的平面距離（base_link）
    start_bearing_deg: float | None = None     # 開始對位時罐子的方位角（左為正）
    gripper_deg_after_grasp: float | None = None
    gripper_deg_after_verify: float | None = None
    gripper_temp_start_c: float | None = None
    gripper_temp_end_c: float | None = None
    arm_deg_home: list[float] | None = None
    arm_deg_grasp: list[float] | None = None   # 送完 GRASP 並夾合之後（夾爪是夾罐角度）
    operator_confirmed_lift: bool | None = None
    released: bool | None = None               # --release：放下（RELEASE → HOME）有沒有回報成功
    arm_deg_release: list[float] | None = None
    gripper_temp_after_release_c: float | None = None
    max_gripper_temp_c: float | None = None    # 整個流程中讀到的最高夾爪溫度
    interrupted: bool = False
    notes: list[str] = field(default_factory=list)


class GraspRunner:
    """一次抓罐流程。io、arm 都是注入的物件，測試用假物件（tests/test_m02_grasp_only.py）。

    io：observe() → Observation（拿不到新位姿丟 LookupError）、send_velocity(v, w)、target_point() → (x, y)｜None、
        gripper_temp_c() → float｜None、gripper_deg() → float｜None、joints_deg() → list｜None。
    arm：move_to(name) → bool、grasp() → bool、holding() → bool、emergency_hold()（取消目標並送維持當前位置）。
    """

    def __init__(self, io, arm, approach: TargetApproach, gate: SafetyGate, *, now, sleep, log=print,
                 rate_hz: float = 10.0, speed_scale: float = 1.0, blind_scale: float = 0.5, find_timeout_s: float = 5.0,
                 approach_timeout_s: float = 60.0, verify_s: float = 3.0, max_temp_c: float = 60.0,
                 confirm=None, release_after: bool = False) -> None:
        for name, value in (("speed_scale", speed_scale), ("blind_scale", blind_scale)):
            if not 0.0 < value <= 1.0:
                raise ValueError(f"{name} 必須在 (0, 1]，收到 {value}")
        self._io, self._arm, self._approach, self._gate = io, arm, approach, gate
        self._now, self._sleep, self._log = now, sleep, log
        self._period = 1.0 / rate_hz
        self._scale, self._blind_scale = speed_scale, blind_scale
        self._find_timeout_s, self._approach_timeout_s, self._verify_s = find_timeout_s, approach_timeout_s, verify_s
        self._max_temp_c = max_temp_c
        self._confirm = confirm   # callable() → bool｜None：問操作者罐子有沒有離地、夾穩；None＝不問
        self._release_after = release_after
        self.trace: list[dict] = []   # 每個控制週期一列，給事後看輪子有沒有空轉（里程是指令積分）與升溫
        self._max_temp_seen: float | None = None

    def run(self) -> TrialResult:
        result = TrialResult(False, "尚未開始")
        t_start = self._now()
        try:
            self._run(result, t_start)
        except KeyboardInterrupt:
            self._halt()
            result.success, result.reason, result.interrupted = False, "Ctrl+C", True
        except LookupError as error:
            self._halt()
            result.success, result.reason = False, f"拿不到位姿或感測資料：{error}"
        except BaseException:
            self._halt()
            raise
        result.total_s = self._now() - t_start
        result.gripper_temp_end_c = self._io.gripper_temp_c()
        self._note_temp(result.gripper_temp_end_c)
        result.max_gripper_temp_c = self._max_temp_seen
        return result

    # ------------------------------------------------------------------ 流程

    def _run(self, result: TrialResult, t_start: float) -> None:
        temp = self._io.gripper_temp_c()
        result.gripper_temp_start_c = temp
        if temp is None or not math.isfinite(temp):
            result.reason = "夾爪溫度讀不到或是 nan（USB 可能斷線重連）：重啟 compose-kros_car-1 再試"
            return
        if temp > self._max_temp_c:
            result.reason = f"夾爪 {temp:.1f} °C 超過 {self._max_temp_c:.0f} °C：先張開降溫再試"
            return

        self._log("手臂到 HOME（伸出，相機才看得到前方）")
        if not self._arm.move_to("HOME"):
            result.reason = "手臂到不了 HOME"
            return
        result.arm_deg_home = self._io.joints_deg()

        found = self._wait_for_target()
        if found is None:
            result.reason = f"{self._find_timeout_s:.0f} s 內看不到有距離的 {TARGET_LABEL}（沒有動車）"
            return
        point = self._io.target_point()
        result.start_distance_m = found.distance_m
        if point is not None:
            result.start_bearing_deg = math.degrees(math.atan2(point[1], point[0]))
        self._log(f"開始對位：距離 {found.distance_m:.3f} m，方位 "
                  f"{'?' if result.start_bearing_deg is None else f'{result.start_bearing_deg:+.1f}°'}")

        t_approach = self._now()
        status = self._approach_loop()
        self._io.send_velocity(0.0, 0.0)
        if status is not BehaviorStatus.SUCCEEDED:
            result.reason = {
                BehaviorStatus.FAILED: "對位失敗（看不到罐子、深度無效或盲走逾時）",
                BehaviorStatus.RUNNING: f"對位 {self._approach_timeout_s:.0f} s 內沒完成",
            }[status]
            return
        self._log("對位完成、已停車；GRASP 並夾合")
        self._sleep(0.5)

        grasped = self._arm.grasp()
        result.arm_deg_grasp = self._io.joints_deg()
        result.gripper_deg_after_grasp = self._io.gripper_deg()
        if not grasped:
            result.reason = "沒夾到（夾爪幾乎全合，或手臂到不了 GRASP／CARRY）"
            self._open_gripper(result)
            return
        overheated = self._carry_hold(result)
        result.gripper_deg_after_verify = self._io.gripper_deg()
        if overheated:
            result.reason = f"CARRY 停留時夾爪超過 {self._max_temp_c:.0f} °C，提前放下"
            self._put_down(result)
            return
        if not self._arm.holding():
            result.reason = f"CARRY 後 {self._verify_s:.0f} s 夾爪回到全合角度，罐子掉了"
            self._open_gripper(result)
            return
        result.approach_to_carry_s = self._now() - t_approach
        if self._confirm is not None:
            result.operator_confirmed_lift = bool(self._confirm())
            if not result.operator_confirmed_lift:
                result.reason = "操作者確認：罐子沒有離地或沒夾穩"
                return
        result.success, result.reason = True, "罐子在 CARRY 夾穩"
        if self._release_after:
            self._put_down(result)

    def _wait_for_target(self) -> Detection | None:
        deadline = self._now() + self._find_timeout_s
        while True:
            self._io.send_velocity(0.0, 0.0)
            obs = self._io.observe()
            ranged = [d for d in obs.detections if d.label == TARGET_LABEL and d.distance_m is not None]
            if ranged:
                self._approach.reset(_point_ahead(obs.pose, 2.0))   # 正前方：看不到罐子時不轉也不走
                return min(ranged, key=lambda d: d.distance_m)
            if self._now() > deadline:
                return None
            self._sleep(self._period)

    def _approach_loop(self) -> BehaviorStatus:
        deadline = self._now() + self._approach_timeout_s
        while self._now() <= deadline:
            obs = self._io.observe()
            cmd, status = self._approach.step(obs)
            if status is not BehaviorStatus.RUNNING:
                return status
            # 盲走（夾爪碰到罐子前的最後一段）才用 blind_scale；接近階段用 speed_scale（2026-12-18 組員 A：
            # 地面接縫會卡輪，不要整段減半）。盲走是否開始看 TargetApproach 的 _blind_start（私有，工具才這樣讀）。
            scale = self._blind_scale if self._approach._blind_start is not None else self._scale
            scaled = Command(cmd.v_mps * scale, cmd.w_radps * scale)
            safe = self._gate.filter(scaled, obs)
            self._io.send_velocity(safe.v_mps, safe.w_radps)
            temp = self._io.gripper_temp_c()
            self._note_temp(temp)
            self._trace_row("blind" if self._approach._blind_start is not None else "approach", obs,
                            safe.v_mps, safe.w_radps, temp)
            self._sleep(self._period)
        return BehaviorStatus.RUNNING

    def _note_temp(self, temp: float | None) -> None:
        if temp is not None and math.isfinite(temp):
            self._max_temp_seen = temp if self._max_temp_seen is None else max(self._max_temp_seen, temp)

    def _carry_hold(self, result: TrialResult) -> bool:
        """CARRY 後停留 verify_s（讓人看罐子有沒有離地），期間每 0.5 s 記溫度；超過上限回 True。"""
        end = self._now() + self._verify_s
        while self._now() < end:
            temp = self._io.gripper_temp_c()
            self._note_temp(temp)
            self._trace_row("carry", None, 0.0, 0.0, temp)
            if temp is not None and math.isfinite(temp) and temp > self._max_temp_c:
                return True
            self._sleep(0.5)
        return False

    def _put_down(self, result: TrialResult) -> None:
        """放下：ArmSkills.release()（RELEASE → HOME，hold 開著會各接一個維持當前位置）。"""
        self._log("放下（RELEASE → HOME）")
        result.released = bool(self._arm.release())
        self._sleep(2.0)
        result.arm_deg_release = self._io.joints_deg()
        result.gripper_temp_after_release_c = self._io.gripper_temp_c()
        self._note_temp(result.gripper_temp_after_release_c)
        self._trace_row("release", None, 0.0, 0.0, result.gripper_temp_after_release_c)
        if not result.released:
            result.notes.append("release() 沒有回報成功，要人去看手臂與夾爪")

    def _trace_row(self, phase: str, obs: Observation | None, v: float, w: float, temp: float | None) -> None:
        dist = None
        if obs is not None:
            ranged = [d.distance_m for d in obs.detections if d.label == TARGET_LABEL and d.distance_m is not None]
            dist = min(ranged) if ranged else None
        self.trace.append({
            "t": round(self._now(), 3), "phase": phase, "cmd_v": round(v, 4), "cmd_w": round(w, 4),
            "odom_x": None if obs is None else round(obs.pose.x, 4), "odom_y": None if obs is None else round(obs.pose.y, 4),
            "odom_yaw": None if obs is None else round(obs.pose.yaw, 4), "can_dist_m": None if dist is None else round(dist, 4),
            "gripper_temp_c": temp,
        })

    def _open_gripper(self, result: TrialResult) -> None:
        if not self._arm.move_to("HOME"):
            result.notes.append("回 HOME 張開夾爪失敗，要人去看")

    def _halt(self) -> None:
        """Ctrl+C 或例外：先送零速（多送幾次，避免單一封包掉了），再讓手臂維持當前位置。"""
        for _ in range(3):
            try:
                self._io.send_velocity(0.0, 0.0)
            except Exception as error:   # 零速送不出去也要繼續處理手臂
                self._log(f"送零速失敗：{error}")
        try:
            self._arm.emergency_hold()
        except Exception as error:
            self._log(f"手臂維持當前位置失敗，必要時關電源：{error}")


def _point_ahead(pose: Pose2D, distance_m: float) -> Pose2D:
    return Pose2D(pose.x + distance_m * math.cos(pose.yaw), pose.y + distance_m * math.sin(pose.yaw), pose.yaw)


class DetectionPairer:
    """/team/detections（框，30 Hz）與 /team/detections_3d（base_link 的點，約 7 Hz、晚 0.2–0.4 s）的組合。

    不沿用 RosIO 的「3D 點要和最新一張框同一個 stamp」規則：實車 3D 點到的時候已經收到 5–13 張更新的框
    （2026-12-18 實量），那個規則幾乎每次都配不上、沒有距離。這裡框用最新一張（置中要即時），
    距離用最近一則同類別的 3D 點（超過 range_max_age_s 就當沒有距離）。距離因此晚 0.2–0.4 s，
    車速 0.075 m/s 時差不到 3 cm；單一罐子才成立（多個同類別時取最近的）。
    """

    def __init__(self, timeout_s: float, range_max_age_s: float = 0.6, clock=time.monotonic) -> None:
        self._timeout_s, self._range_max_age_s, self._clock = timeout_s, range_max_age_s, clock
        self._lock = threading.Lock()
        self._boxes: list = []                       # (label, confidence, box_xyxy)
        self._boxes_s: float | None = None
        self._points: list[tuple[str, float, float]] = []   # (label, x, y)，base_link
        self._points_s: float | None = None

    def on_boxes(self, boxes: list) -> None:
        with self._lock:
            self._boxes = [(label, conf, box) for _id, label, conf, box in boxes]
            self._boxes_s = self._clock()

    def on_points(self, points: list) -> None:
        """points：[(label, x, y)]。沒有任何點的訊息也要記（代表這一幀沒有算出距離）。"""
        with self._lock:
            self._points = list(points)
            self._points_s = self._clock()

    def _nearest(self, label: str) -> tuple[float, float] | None:
        if self._points_s is None or self._clock() - self._points_s > self._range_max_age_s:
            return None
        same = [(x, y) for lbl, x, y in self._points if lbl == label]
        return min(same, key=lambda p: math.hypot(*p)) if same else None

    def detections(self) -> list[Detection]:
        with self._lock:
            if self._boxes_s is None or self._clock() - self._boxes_s > self._timeout_s:
                return []
            out = []
            for label, conf, box in self._boxes:
                p = self._nearest(label)
                out.append(Detection(label, conf, box, None if p is None else math.hypot(*p)))
            return out

    def target_point(self, label: str = TARGET_LABEL) -> tuple[float, float] | None:
        """該類別最近的 3D 點 (x, y)（base_link）；沒有或太舊就 None。只給記錄起始方位用。"""
        with self._lock:
            return self._nearest(label)


def load_config(mission_path: Path = MISSION_YAML, field_path: Path = MISSION_FIELD_YAML) -> dict:
    """mission.yaml 疊 mission_field.yaml（實車覆蓋值）的 mission_node 參數，和 bringup robot:=real 一致。"""
    merged: dict = {}
    for path in (mission_path, field_path):
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        merged.update(data["mission_node"]["ros__parameters"])
    return merged


def load_approach(cfg: dict) -> TargetApproach:
    text = cfg.get("approach_params_field")
    if not text:
        raise RuntimeError("mission.yaml 的 approach_params_field 是空的")
    return TargetApproach(ApproachParams(**yaml.safe_load(text)))


def load_safety(path: Path = SAFETY_YAML) -> tuple[SafetyGate, ArmLimits]:
    s = yaml.safe_load(path.read_text(encoding="utf-8"))
    gate = SafetyGate(s["max_v_mps"], s["max_w_radps"], s["stop_distance_m"])
    limits = ArmLimits({j: (math.radians(lo), math.radians(hi)) for j, (lo, hi) in s["arm_limits_deg"].items()})
    return gate, limits


def hold_settings(cfg: dict) -> dict | None:
    """mission_field.yaml 的 arm_* → ArmSkills 的 hold 設定（同 mission_node._arm_hold）。"""
    if not cfg.get("arm_hold_current"):
        return None
    return {"settle_tol_rad": math.radians(cfg["arm_settle_tol_deg"]), "settle_count": int(cfg["arm_settle_count"]),
            "poll_s": cfg["arm_settle_poll_s"], "timeout_s": cfg["arm_settle_timeout_s"],
            "move_time_s": cfg["arm_hold_move_time_s"]}


# --------------------------------------------------------------------------- ROS 2 部分（只在車上跑）

class _RosIo:
    """TrialRunner 用的 io：訂閱偵測、定位輸出、里程計、/joint_states、溫度；發布 /base_controller/cmd_vel。"""

    def __init__(self, node, arm, args, cfg) -> None:
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, JointState
        from std_msgs.msg import Float64MultiArray
        from vision_msgs.msg import Detection2DArray, Detection3DArray

        self._node, self._arm, self._TwistStamped = node, arm, TwistStamped
        self._lock = threading.Lock()
        self._pairer = DetectionPairer(float(cfg.get("detection_timeout_s", 0.5)))
        self._image_width = 0
        self._pose: Pose2D | None = None
        self._pose_s: float | None = None
        self._odom_timeout_s = args.odom_timeout_s
        self._joints_deg: list[float] | None = None
        self._temps: list[float] | None = None
        self._cmd_pub = node.create_publisher(TwistStamped, CMD_VEL_TOPIC, 10)
        node.create_subscription(Detection2DArray, "/team/detections", self._on_boxes, 10)
        node.create_subscription(Detection3DArray, "/team/detections_3d", self._on_points, 10)
        node.create_subscription(CameraInfo, cfg["camera_info_topic"], self._on_info, qos_profile_sensor_data)
        node.create_subscription(Odometry, args.odom_topic, self._on_odom, 10)
        node.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        node.create_subscription(Float64MultiArray, TEMP_TOPIC, self._on_temp, 10)

    def _on_boxes(self, msg) -> None:
        boxes = []
        for det in msg.detections:
            if not det.results:
                continue
            hyp, c = det.results[0].hypothesis, det.bbox.center.position
            boxes.append((det.id, hyp.class_id, float(hyp.score), box_xyxy(c.x, c.y, det.bbox.size_x, det.bbox.size_y)))
        self._pairer.on_boxes(boxes)

    def _on_points(self, msg) -> None:
        self._pairer.on_points([(d.results[0].hypothesis.class_id, d.bbox.center.position.x, d.bbox.center.position.y)
                                for d in msg.detections if d.results])

    def _on_info(self, msg) -> None:
        with self._lock:
            self._image_width = int(msg.width)

    def _on_odom(self, msg) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        with self._lock:
            self._pose = Pose2D(p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
            self._pose_s = time.monotonic()

    def _on_joints(self, msg) -> None:
        names = list(msg.name)
        self._arm._on_joint_states(names, list(msg.position))
        if "gripper_joint" in names:
            self._arm._on_gripper(msg.position[names.index("gripper_joint")])
        if all(j in names for j in JOINTS):
            with self._lock:
                self._joints_deg = [math.degrees(msg.position[names.index(j)]) for j in JOINTS]

    def _on_temp(self, msg) -> None:
        with self._lock:
            self._temps = list(msg.data)

    # --- GraspRunner 的 io 介面
    def observe(self) -> Observation:
        with self._lock:
            pose, pose_s, width = self._pose, self._pose_s, self._image_width
        if pose is None or pose_s is None or time.monotonic() - pose_s > self._odom_timeout_s:
            raise LookupError(f"里程計超過 {self._odom_timeout_s} s 沒更新")
        if width <= 0:
            raise LookupError("還沒收到彩色 camera_info 的寬度")
        return Observation(stamp_s=time.monotonic(), pose=pose, front_min_m=math.inf, rear_min_m=math.inf,
                           detections=self._pairer.detections(), image_width=width)

    def send_velocity(self, v: float, w: float) -> None:
        msg = self._TwistStamped()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self._cmd_pub.publish(msg)

    def target_point(self):
        return self._pairer.target_point()

    def gripper_temp_c(self) -> float | None:
        with self._lock:
            return None if not self._temps or len(self._temps) < 3 else float(self._temps[2])

    def joints_deg(self) -> list[float] | None:
        with self._lock:
            return None if self._joints_deg is None else list(self._joints_deg)

    def gripper_deg(self) -> float | None:
        joints = self.joints_deg()
        return None if joints is None else joints[2]


class _RosArm:
    """ArmSkills 加上 Ctrl+C 用的 emergency_hold：取消目標，再用另一個 action client 送當前角度（不受 abort 影響）。"""

    def __init__(self, node, skills, limits: ArmLimits, io_ref: list) -> None:
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient

        self._node, self._skills, self._limits, self._io_ref = node, skills, limits, io_ref
        self._FJT = FollowJointTrajectory
        self._client = ActionClient(node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")

    def move_to(self, name: str) -> bool:
        return self._skills.move_to(name)

    def grasp(self) -> bool:
        return self._skills.grasp()

    def release(self) -> bool:
        return self._skills.release()

    def holding(self) -> bool:
        return self._skills.holding()

    def emergency_hold(self) -> None:
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint

        self._skills._set_abort(True)           # 取消進行中的目標，之後 ArmSkills 不再送指令
        joints = self._io_ref[0].joints_deg()
        if joints is None or not self._client.wait_for_server(timeout_sec=1.0):
            self._node.get_logger().error("讀不到當前角度或手臂控制器不在，沒有送維持指令；必要時關電源")
            return
        goal = self._FJT.Goal()
        goal.trajectory.joint_names = list(JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [self._limits.clamp_rad(j, math.radians(d)) for j, d in zip(JOINTS, joints)]
        point.time_from_start = Duration(sec=0, nanosec=500_000_000)
        goal.trajectory.points = [point]
        future = self._client.send_goal_async(goal)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        done.wait(1.0)
        self._node.get_logger().warning("Ctrl+C：已取消手臂目標並送出維持當前位置（手臂有沒有停住要人看）")


def _watch(io: "_RosIo") -> None:
    print("watch：不動車、不動手臂。Ctrl+C 結束。")
    while True:
        time.sleep(1.0)
        temp = io.gripper_temp_c()
        dets = [d for d in io._pairer.detections() if d.label == TARGET_LABEL]
        point = io.target_point()
        angle = "—" if point is None else f"{math.degrees(math.atan2(point[1], point[0])):+.1f}°"
        dist = "，".join("無距離" if d.distance_m is None else f"{d.distance_m:.3f} m" for d in dets) or "沒看到"
        xy = "" if point is None else f"（base_link x={point[0]:.3f} y={point[1]:+.3f}）"
        print(f"{time.strftime('%H:%M:%S')} {TARGET_LABEL}：{dist} 方位 {angle} {xy} 夾爪 {temp} °C 關節 {io.joints_deg()}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--watch", action="store_true", help="只看偵測／定位／溫度，不動車、不動手臂")
    parser.add_argument("--speed-scale", type=float, default=1.0, help="接近階段 TargetApproach 速度指令的倍率（預設 1.0）")
    parser.add_argument("--blind-speed-scale", type=float, default=0.5, help="盲走階段的倍率（預設 0.5＝盲走 0.025 m/s；盲走逾時門檻依 0.05 m/s 算，倍率太小會逾時）")
    parser.add_argument("--odom-topic", default="/odometry/filtered")
    parser.add_argument("--odom-timeout-s", type=float, default=0.5)
    parser.add_argument("--max-temp-c", type=float, default=60.0)
    parser.add_argument("--find-timeout-s", type=float, default=5.0)
    parser.add_argument("--approach-timeout-s", type=float, default=60.0)
    parser.add_argument("--verify-s", type=float, default=3.0, help="CARRY 後等多久再讀夾爪角度確認夾穩")
    parser.add_argument("--release", action="store_true", help="CARRY 停留後放下（RELEASE → HOME）")
    parser.add_argument("--trace-file", help="每個控制週期一列的 CSV（指令、里程、定位距離、夾爪溫度），查輪子空轉與升溫用")
    parser.add_argument("--no-prompt", action="store_true", help="不問操作者（罐子有沒有離地、要不要張開）")
    parser.add_argument("--log-file", help="把這次結果以一行 JSON 追加到這個檔案")
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions

    cfg = load_config()
    gate, limits = load_safety()
    poses = yaml.safe_load(POSES_YAML.read_text(encoding="utf-8"))
    approach = load_approach(cfg)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C 要自己處理，才送得出零速與停住目標
    node = Node("m02_grasp_only")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    from wildbot_team_ros.arm_skills import ArmSkills

    skills = ArmSkills(node, limits, poses, list(JOINTS), "gripper_joint", cfg["arm_move_time_s"],
                       cfg["arm_result_timeout_s"], cfg["grasp_settle_s"], hold=hold_settings(cfg))
    io_ref: list = [None]
    io = _RosIo(node, skills, args, cfg)
    io_ref[0] = io
    spinner.start()
    code = 0
    try:
        if args.watch:
            _watch(io)
            return 0
        time.sleep(1.5)   # 等訂閱收到第一批資料
        arm = _RosArm(node, skills, limits, io_ref)

        def confirm() -> bool:
            return input("罐子離地、夾穩了嗎？[y/N] ").strip().lower() == "y"

        runner = GraspRunner(io, arm, approach, gate, now=time.monotonic, sleep=time.sleep, log=print,
                             speed_scale=args.speed_scale, blind_scale=args.blind_speed_scale, find_timeout_s=args.find_timeout_s,
                             approach_timeout_s=args.approach_timeout_s, verify_s=args.verify_s,
                             max_temp_c=args.max_temp_c, confirm=None if args.no_prompt else confirm,
                             release_after=args.release)
        result = runner.run()
        print(json.dumps(asdict(result), ensure_ascii=False, indent=2))
        if args.trace_file and runner.trace:
            import csv
            with open(args.trace_file, "w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=list(runner.trace[0]))
                writer.writeheader()
                writer.writerows(runner.trace)
        if args.log_file:
            with open(args.log_file, "a", encoding="utf-8") as f:
                f.write(json.dumps({"time": time.strftime("%F %T"), "speed_scale": args.speed_scale, "blind_speed_scale": args.blind_speed_scale, **asdict(result)},
                                   ensure_ascii=False) + "\n")
        if result.interrupted:
            return 130
        code = 0 if result.success else 1
        end_temp = result.gripper_temp_end_c
        if end_temp is not None and end_temp > args.max_temp_c:
            print(f"警告：夾爪 {end_temp:.1f} °C > {args.max_temp_c:.0f} °C，先降溫再試下一次")
        if result.success and not args.no_prompt:
            try:
                input("取走罐子後按 Enter 張開夾爪回 HOME（Ctrl+C＝維持夾住不動）")
                arm.move_to("HOME")
            except KeyboardInterrupt:
                arm.emergency_hold()
        return code
    except KeyboardInterrupt:
        io.send_velocity(0.0, 0.0)
        if not args.watch:
            _RosArm(node, skills, limits, io_ref).emergency_hold()
        return 130
    finally:
        try:
            io.send_velocity(0.0, 0.0)
        except Exception:
            pass
        executor.shutdown()
        spinner.join(timeout=2.0)   # 背景執行緒還在 spin 時結束程序會印 terminate called
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
