"""共用資料型別與介面（C）：對應 diagrams/class_core.puml 的 common.types。

名稱與類別圖逐字一致；單位一律 SI（m、rad、s）。改動前先告知受影響的組員。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Protocol


@dataclass(frozen=True)
class Pose2D:
    """平面位姿：x、y（m），yaw（rad）。"""

    x: float
    y: float
    yaw: float


@dataclass
class Detection:
    label: str
    confidence: float
    box_xyxy: tuple[float, float, float, float]
    distance_m: float | None = None


@dataclass
class Observation:
    stamp_s: float
    pose: Pose2D
    front_min_m: float
    rear_min_m: float
    ranges_m: list[float] = field(default_factory=list)
    angles_rad: list[float] = field(default_factory=list)
    detections: list[Detection] = field(default_factory=list)
    image_width: int = 0
    gripper_rad: float | None = None
    gripper_temp_c: float | None = None
    # odom 座標的車體位姿（實車 TF odom→base_link）：連續、不受定位修正跳動，只拿來算「走了多遠」。
    # None＝沒有（模擬或查不到 TF），用到的人退回 pose。2026-12-20 field_task1：盲走用 map 位姿，
    # AMCL 修正 5.3 cm 被當成前進，實際只走約 0.10 m（設定 0.14）就停，夾空（M02）。
    odom_pose: Pose2D | None = None
    odom_yaw_rad: float | None = None   # odom→base_link 的朝向（EKF 融合 IMU，高頻平順）；沒有就是 None（N04 過橋保持朝向用）


@dataclass
class Command:
    v_mps: float = 0.0
    w_radps: float = 0.0
    arm_pose: str | None = None
    contact_mode: bool = False


class BehaviorStatus(Enum):
    RUNNING = "RUNNING"
    SUCCEEDED = "SUCCEEDED"
    FAILED = "FAILED"


class RobotIO(Protocol):
    def observe(self) -> Observation: ...

    def send(self, cmd: Command) -> None: ...

    def stop(self) -> None: ...


class Navigator(Protocol):
    # position_only：到位置就算到，不要求朝向；precise：位置容差收緊（橋入口、實車回起始區，2026-12-21）
    def go_to(self, goal: Pose2D, position_only: bool = False, precise: bool = False) -> None: ...

    def status(self) -> BehaviorStatus: ...

    def cancel(self) -> None: ...

    def set_initial_pose(self, pose: Pose2D) -> None: ...

    def path_length(self, goal: Pose2D) -> float | None:
        """從目前位置到 goal 的規劃路徑長（m），只規劃不移動；規劃不到回 None（S23）。"""
        ...

    def clear_costmaps(self) -> bool:
        """清除全域與局部 costmap；沒清成功回 False，不丟例外。清完到下一次更新前 costmap 是空的，不要馬上規劃。"""
        ...


def wrap_angle(angle_rad: float) -> float:
    """角度包到 [-π, π]。"""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def clamp(value: float, limit: float) -> float:
    """夾在 ±limit 之間。NaN 不處理：送到馬達前由 SafetyGate 擋（common/safety.py）。"""
    return max(-limit, min(limit, value))
