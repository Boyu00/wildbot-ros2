"""RosIO 用到的純 Python 計算（M05）：不 import rclpy，可以在沒有 ROS 的環境做單元測試（tests/test_ros_io_math.py）。

私有模組：只給 ros_io.py、arm_skills.py 用，不是公開介面。
"""
from __future__ import annotations

import math

from common.types import wrap_angle


def sector_min(
    ranges: list[float], angle_min: float, angle_increment: float, range_min: float, range_max: float,
    center: float, half_width: float,
) -> float:
    """雷射在 [center − half_width, center + half_width] 方向內的最近距離（m）；沒有有效讀值回傳 inf。

    角度在雷射座標（REP-103：0 是正前方、逆時針為正），會換算到 −π..π 再比較，所以後方扇區 center＝π 也可以。
    小於 range_min、大於 range_max、NaN、inf 都不算有效讀值。
    """
    best = math.inf
    for i, r in enumerate(ranges):
        if not (math.isfinite(r) and range_min <= r <= range_max):
            continue
        angle = angle_min + i * angle_increment
        if abs(wrap_angle(angle - center)) <= half_width:
            best = min(best, r)
    return best


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def occupied_cells(data, width: int, height: int, resolution: float, origin_x: float, origin_y: float,
                   threshold: int = 65) -> list[tuple[float, float]]:
    """OccupancyGrid → 佔據格（值 ≥ threshold；未知 −1 不算）中心的 map 座標。假設 origin 沒有旋轉。"""
    cells = []
    for i, v in enumerate(data):
        if v >= threshold:
            cells.append((origin_x + (i % width + 0.5) * resolution, origin_y + (i // width + 0.5) * resolution))
    return cells


def nearest_distance(cells: list[tuple[float, float]], x: float, y: float) -> float:
    """點到最近佔據格中心的距離（m）；沒有佔據格時是 inf。"""
    best = math.inf
    for cx, cy in cells:
        d = (cx - x) * (cx - x) + (cy - y) * (cy - y)
        if d < best:
            best = d
    return math.sqrt(best)


def approach_margins(
    cells: list[tuple[float, float]], target_xy: tuple[float, float], yaw: float, start_m: float, reach_m: float,
    chassis_front_m: float, body_rear_m: float, body_half_m: float, arm_front_m: float, gripper_half_m: float,
) -> tuple[float, float]:
    """從 yaw 方向直線靠近目標時，車身與夾爪離佔據格中心最近的距離（m）：(車身, 夾爪)；0＝壓到。

    base_link 從離目標 start_m 走到離目標 reach_m（夾取位置），全程車頭朝目標，所以掃過的範圍各是一個長方形。
    車身（不含手臂）與較窄的夾爪分開算：罐子靠牆時夾爪本來就會貼著牆，只用整個外框會每個角度都壓到。
    """
    start_m = max(start_m, reach_m)
    c, s = math.cos(yaw), math.sin(yaw)
    body = gripper = math.inf
    for cx, cy in cells:
        dx, dy = cx - target_xy[0], cy - target_xy[1]
        x, y = dx * c + dy * s, abs(dy * c - dx * s)      # 目標為原點、x 朝前進方向
        body = min(body, math.hypot(max(-start_m - body_rear_m - x, x - (chassis_front_m - reach_m), 0.0),
                                    max(y - body_half_m, 0.0)))
        gripper = min(gripper, math.hypot(max(chassis_front_m - start_m - x, x - (arm_front_m - reach_m), 0.0),
                                          max(y - gripper_half_m, 0.0)))
    return body, gripper


def reject_target(
    base_xyz: tuple[float, float, float] | None,
    map_xy: tuple[float, float] | None,
    home_xy: tuple[float, float] | None,
    home_radius_m: float,
    near_range_m: float,
    near_min_z_m: float,
) -> bool:
    """這個目標偵測要不要排除（選目標與靠近共用，M02）。座標不知道時給 None，略過那一項檢查。

    - 起始區：map 座標離 home ≤ home_radius_m（已送回的罐子）。
    - 假目標：離 base_link 原點 < near_range_m（平面距離）而且高度 < near_min_z_m；near_range_m = 0 停用。
      高度一定要用 base_link 的 z：map→odom 的 z 會漂（實車 bag 有 −0.02 到 −2.4 m），map 的 z 不能用。
    """
    if map_xy is not None and home_xy is not None \
            and math.hypot(map_xy[0] - home_xy[0], map_xy[1] - home_xy[1]) <= home_radius_m:
        return True
    return base_xyz is not None and math.hypot(base_xyz[0], base_xyz[1]) < near_range_m \
        and base_xyz[2] < near_min_z_m


def pair_detections(
    boxes: list[tuple[str, str, float, tuple[float, float, float, float]]],
    points: dict[str, tuple[float, float, float] | None],
) -> list[tuple[str, float, tuple[float, float, float, float], float | None]]:
    """把同一張影像的 2D 框與 3D 點依 Detection2D.id 配對（TargetLocalizerNode 的 Detection3D 沿用 id）。

    boxes：(id, label, confidence, box_xyxy)；points：id → base_link 的 (x, y, z)；
    值是 None 表示這個偵測被 reject_target 排除，連框一起丟掉（只丟距離的話，TargetApproach 仍會朝框轉）。
    回傳 (label, confidence, box_xyxy, distance_m)；distance_m 是 base_link 原點到點的平面距離，配不到 3D 點時為 None。
    """
    out = []
    for det_id, label, confidence, box in boxes:
        if det_id in points and points[det_id] is None:
            continue
        point = points.get(det_id)
        distance = math.hypot(point[0], point[1]) if point is not None else None
        out.append((label, confidence, box, distance))
    return out


# 框與 3D 點的暫存各留幾張（依收到順序，最舊的先丟）。實車 2026-12-18（M02）量到：框約 30 Hz、3D 點約 7 Hz，
# 3D 點到的時候已經又收到 5–13 張更新的框；只留 5 張時，那張框早就被丟掉，永遠配不到距離。
# 30 張＝框約 1 s，是最壞 13 張的兩倍多；3D 點同樣留 30 張（約 4 s），只用來查有沒有，不影響選哪張。
PAIR_CACHE_SIZE = 30


def trim_cache(cache: dict, keep: int = PAIR_CACHE_SIZE) -> None:
    """只留最後收到的 keep 張（dict 的插入順序＝收到順序），其餘就地刪掉。"""
    for old in list(cache)[:-keep]:
        del cache[old]


def choose_pair_key(box_keys: list, point_keys) -> tuple:
    """暫存裡挑哪一張影像當偵測結果：回傳 (key, 有沒有 3D 點)。box_keys 依收到順序（舊到新）。

    優先用框和 3D 點都到了的最新一張，即使後面已經有更新的框（3D 點還沒到）；暫存裡每一張都還沒有
    3D 點時才用最新的框、距離全是 None。定位節點比偵測慢一張以上時（Docker 裡同時跑 Nav2、SLAM
    約慢 0.25–0.3 s），只看最新一張會一直配不到距離，TargetApproach 2 s 後判定丟失（2026-12-18 S13 試跑）。
    """
    if not box_keys:
        return None, False
    for key in reversed(box_keys):
        if key in point_keys:
            return key, True
    return box_keys[-1], False


def box_xyxy(center_x: float, center_y: float, size_x: float, size_y: float) -> tuple[float, float, float, float]:
    return (center_x - size_x / 2.0, center_y - size_y / 2.0, center_x + size_x / 2.0, center_y + size_y / 2.0)


def gripper_is_empty(measured_rad: float, closed_rad: float, empty_margin_rad: float) -> bool:
    """夾爪下了「夾合」指令後，實際角度離全合角度在 empty_margin_rad 內 → 沒夾到東西。"""
    return abs(measured_rad - closed_rad) <= empty_margin_rad


def joints_settled(samples: list[list[float]], tol_rad: float, count: int) -> bool:
    """手臂停住了嗎：最後 count 對相鄰讀值，每個關節的變化都 ≤ tol_rad（M01 hold）。

    samples：依時間排序的關節角讀值（每筆的關節順序相同）。讀值不夠 count + 1 筆時回 False。
    實車舵機讀值會在相鄰兩格（0.24°）跳，所以 tol_rad 取 1 格左右（組員 A，2026-12-17）。
    """
    if count < 1 or len(samples) < count + 1:
        return False
    recent = samples[-(count + 1):]
    for before, after in zip(recent, recent[1:]):
        if len(before) != len(after):
            return False
        if any(abs(a - b) > tol_rad for a, b in zip(before, after)):
            return False
    return True


def every_period(samples: list, period_s: float, rate_hz: float) -> list:
    """依讀值頻率每 period_s 取一筆，由最新的往回取（最新的一定保留），回傳時間順序。"""
    step = max(1, int(round(period_s * rate_hz)))
    return samples[::-1][::step][::-1]
