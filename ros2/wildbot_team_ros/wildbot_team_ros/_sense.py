"""雷射、局部 costmap 與 TF 的取用小工具（脫困用；內部模組，不在圖上）。"""
from __future__ import annotations

import math

import numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException

DATA_MAX_AGE_S = 0.5                     # 只用這麼新的雷射與 TF
COSTMAP_MAX_AGE_S = 1.5                  # 局部 costmap 每 0.5 s 發一次
_LETHAL = 100                            # OccupancyGrid 版的 LETHAL_OBSTACLE（254）
REAR_SECTOR_RAD = math.radians(35)       # 車尾這個扇形內不能有「不知道有沒有東西」的射線


def rear_blind(ranges: np.ndarray, angles: np.ndarray, range_min: float, increment: float) -> bool:
    """車尾扇形（base 座標，angles 已含雷射安裝 yaw）看不清：有「不知道」的射線，或射線數不夠。

    「不知道」＝NaN 或 ≤ range_min（+inf 是「沒打到」，REP 117，算看得到）。例外：前後兩條都有效的單條 NaN
    不算——MS200 會隨機掉單點，第七、八趟與 teleop 三個 bag 的車尾 NaN 全是單條，嚴格判斷時 54–56% 的 scan
    都被當成看不清，沿軌跡倒退幾乎是擲硬幣（docs/data/2026-12-21_N01_第八趟D47上車/analysis/backup_phantom/）。
    """
    ranges = np.asarray(ranges, dtype=float)
    rear = np.abs(np.angle(np.exp(1j * (np.asarray(angles, dtype=float) - math.pi)))) <= REAR_SECTOR_RAD
    nan = np.isnan(ranges)
    good = ~nan & (ranges > range_min)
    isolated = nan & np.roll(good, 1) & np.roll(good, -1)
    unknown = (nan & ~isolated) | (~nan & (ranges <= range_min))
    return bool((rear & unknown).any()) or rear.sum() < 2 * REAR_SECTOR_RAD / increment - 1


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose_in(buffer: Buffer, parent: str, child: str, now_s: float) -> tuple[float, float, float] | None:
    """child 在 parent 座標的 (x, y, yaw)；查不到、或資料比 DATA_MAX_AGE_S 舊就回 None。"""
    try:
        found = buffer.lookup_transform(parent, child, Time())
    except TransformException:
        return None
    stamp = found.header.stamp
    if now_s - (stamp.sec + stamp.nanosec * 1e-9) > DATA_MAX_AGE_S:
        return None
    t = found.transform.translation
    return t.x, t.y, yaw_of(found.transform.rotation)


def scan_points(scan: LaserScan | None, received_s: float, now_s: float, buffer: Buffer,
                base_frame: str) -> np.ndarray | None:
    """最新雷射點（base 座標）；沒有夠新的掃描、查不到 TF 或看不清車尾時回 None（沒資料不等於沒障礙）。"""
    if (scan is None or now_s - received_s > DATA_MAX_AGE_S
            or now_s - (scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9) > DATA_MAX_AGE_S):
        return None
    try:
        t = buffer.lookup_transform(base_frame, scan.header.frame_id, Time()).transform
    except TransformException:
        return None
    yaw = yaw_of(t.rotation)
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment + yaw
    if rear_blind(ranges, angles, scan.range_min, scan.angle_increment):
        return None
    ok = np.isfinite(ranges) & (ranges > scan.range_min)
    return np.c_[t.translation.x + ranges[ok] * np.cos(angles[ok]),
                 t.translation.y + ranges[ok] * np.sin(angles[ok])]


def lethal_points(costmap: OccupancyGrid | None, received_s: float, now_s: float, buffer: Buffer,
                  base_frame: str) -> np.ndarray | None:
    """局部 costmap 致命格的中心（base 座標；含深度層，雷射看不到的矮障礙也在裡面）。

    沒有夠新的 costmap 或查不到 TF 回 None；costmap 是空的回 0×2 陣列。
    """
    if costmap is None or now_s - received_s > COSTMAP_MAX_AGE_S:
        return None
    pose = pose_in(buffer, costmap.header.frame_id, base_frame, now_s)
    if pose is None:
        return None
    info = costmap.info
    rows, cols = np.nonzero(np.asarray(costmap.data, dtype=np.int16).reshape(info.height, info.width) >= _LETHAL)
    points = np.c_[info.origin.position.x + (cols + 0.5) * info.resolution,
                   info.origin.position.y + (rows + 0.5) * info.resolution]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (points - pose[:2]) @ np.array([[c, -s], [s, c]])
