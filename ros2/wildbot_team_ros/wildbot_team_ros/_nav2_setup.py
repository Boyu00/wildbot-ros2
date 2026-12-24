"""mapping.launch.py 與 navigation.launch.py 共用的設定換算（S02、S03；負責：B）。純 Python。"""
from __future__ import annotations

import math
from pathlib import Path

import yaml

ROTATION_FRAME = "base_rotation_center"
# 差速車 lattice（前進＋原地轉）；解析度 5 cm 要等於 costmap 的 resolution（nav2_params.yaml）。
LATTICE = ("sample_primitives", "5cm_resolution", "0.5m_turning_radius", "diff", "output.json")
_MIN_INFLATION_M = 0.28
_GEOMETRY_KEYS = ("body_front_m", "body_rear_m", "body_left_m", "body_right_m",
                  "rotation_center_x_m", "rotation_center_y_m")


def depth_obstacles_enabled(value: str, robot: str, mission_profile: str) -> bool:
    """bringup 的 depth_obstacles 參數；空字串視為開（D31）。robot、mission_profile 保留給呼叫端相容。"""
    value = value.lower()
    if not value:
        return True
    if value not in ("true", "false"):
        raise RuntimeError(f"depth_obstacles 只能是 true 或 false，收到 {value!r}")
    return value == "true"


# 全域 costmap 的 static_layer 讀哪張地圖（mapping.launch.py）。要用完整路徑改寫，不能用 "map_topic" 這種末端鍵名：
# RewrittenYaml 會把任何層級名叫 map_topic 的鍵都改掉，連 depth_inflation_layer（要讀 /team/obstacle_halo）一起，
# 第四、第五趟實車建圖膨脹帶因此從來沒進過全域 costmap（D39）。
GLOBAL_STATIC_MAP_TOPIC_KEY = "global_costmap.global_costmap.ros__parameters.static_layer.map_topic"


def static_map_topic_rewrite(padding: bool) -> dict:
    """mapping.launch.py 的全域 static_layer 地圖來源改寫：加寬開啟讀 /team/padded_map，否則 /map（D19）。"""
    return {GLOBAL_STATIC_MAP_TOPIC_KEY: "/team/padded_map" if padding else "/map"}


def load_geometry(path: str, robot: str) -> dict:
    with open(path, encoding="utf-8") as f:
        geometry = (yaml.safe_load(f) or {}).get(robot)
    if not isinstance(geometry, dict):
        raise RuntimeError(f"{path} 沒有 {robot} 的車體幾何")
    missing = [k for k in _GEOMETRY_KEYS if not isinstance(geometry.get(k), (int, float))]
    if missing:
        raise RuntimeError(f"{path} 的 {robot} 缺少或未填：{', '.join(missing)}（待確認的值要先量測）")
    return {k: float(geometry[k]) for k in _GEOMETRY_KEYS}


def footprint_about_rotation_center(g: dict) -> str:
    """車體外框四角（base_link 座標）換到旋轉中心座標，回傳 Nav2 footprint 字串。"""
    cx, cy = g["rotation_center_x_m"], g["rotation_center_y_m"]
    corners = [(g["body_front_m"], g["body_left_m"]), (g["body_front_m"], -g["body_right_m"]),
               (-g["body_rear_m"], -g["body_right_m"]), (-g["body_rear_m"], g["body_left_m"])]
    return "[" + ", ".join(f"[{x - cx:.3f}, {y - cy:.3f}]" for x, y in corners) + "]"


def inflation_radius(g: dict) -> str:
    """costmap 的 inflation_radius 要 ≥ footprint 對旋轉中心的外接半徑（Smac 靠它決定何時檢查整個外框）。"""
    cx, cy = g["rotation_center_x_m"], g["rotation_center_y_m"]
    x = max(g["body_front_m"] - cx, g["body_rear_m"] + cx)
    y = max(g["body_left_m"] - cy, g["body_right_m"] + cy)
    return f"{max(_MIN_INFLATION_M, math.ceil(math.hypot(x, y) * 100) / 100):.2f}"


def planning_map_path(map_yaml: str) -> str:
    """定位用雷射地圖旁的規劃用地圖 <名稱>_nav.yaml（D17）。沒有就失敗，不退回雷射地圖。"""
    laser = Path(map_yaml)
    if not laser.is_file():
        raise RuntimeError(f"找不到地圖：{laser}")
    nav = laser.with_name(f"{laser.stem}_nav.yaml")
    if not nav.is_file():
        raise RuntimeError(f"找不到規劃用地圖：{nav}（用 tools/save_map.sh 存出，或指定 nav_map:=）")
    return str(nav)


def merge_overlay(base: dict, overlay: dict, path: str = "") -> dict:
    """把疊加檔蓋到 Nav2 參數上，回傳新的 dict（S22）。疊加檔只能改 base 已有的鍵，打錯鍵名直接失敗。"""
    if not isinstance(overlay, dict):
        raise KeyError(f"疊加檔{'的 ' + path if path else ''}要是鍵值對照，收到 {overlay!r}")
    merged = dict(base)
    for key, value in overlay.items():
        name = f"{path}.{key}" if path else str(key)
        if key not in base:
            raise KeyError(f"疊加檔的 {name} 不在 Nav2 參數檔裡")
        if isinstance(base[key], dict):
            merged[key] = merge_overlay(base[key], value, name)
        else:
            merged[key] = value
    return merged


def overridden_keys(overlay: dict, rewrite_keys, path: str = "") -> list:
    """疊加檔中會被 launch 覆寫（RewrittenYaml：完整路徑或末端鍵名）而不生效的鍵。"""
    found = []
    for key, value in overlay.items():
        name = f"{path}.{key}" if path else str(key)
        if isinstance(value, dict):
            found += overridden_keys(value, rewrite_keys, name)
        elif name in rewrite_keys or key in rewrite_keys:
            found.append(name)
    return found


def check_localizer(localizer: str, mission: str) -> None:
    """navigation.launch.py 的 localizer 參數（S22）。slam_toolbox 只當導航備案。"""
    if localizer not in ("amcl", "slam_toolbox"):
        raise RuntimeError(f"localizer 只能是 amcl 或 slam_toolbox，收到 {localizer!r}")
    if localizer == "slam_toolbox" and mission.lower() == "true":
        raise RuntimeError("localizer:=slam_toolbox 要配 mission:=false："
                           "MissionNode 的 LOCALIZE 需要 AMCL 的 /request_nomotion_update，slam_toolbox 沒有")


def slam_localization_params(map_yaml: str) -> dict:
    """蓋在 config/slam_toolbox.yaml 上的定位模式參數；要有建圖時存的 <名稱>.posegraph 與 .data。"""
    base = Path(map_yaml).with_suffix("")
    for suffix in (".posegraph", ".data"):
        file = base.with_name(base.name + suffix)
        if not file.is_file():
            raise RuntimeError(f"找不到 slam_toolbox 定位用的位姿圖：{file}（建圖後用 tools/save_map.sh 存出）")
    return {
        "mode": "localization",
        "map_file_name": str(base),
        "map_start_at_dock": True,        # 載入後先停在建圖起點，收到 /initialpose 再重定位
        "transform_timeout": 1.0,         # map→odom 往後蓋時間戳；比照 AMCL 的 transform_tolerance，預設 0.2 遇斷訊就中止導航
        "use_lifecycle_manager": True,
    }
