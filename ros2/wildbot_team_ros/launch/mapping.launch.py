"""賽前自動建圖：slam_toolbox＋Nav2＋explore_lite，不需遙控（決策 D02；S02、N01、N03；負責：B）。

用法：
  ros2 launch wildbot_team_ros mapping.launch.py robot:=sim
  ros2 launch wildbot_team_ros mapping.launch.py robot:=real

- robot:=sim 一起啟動 UnityBridgeNode（決策 D10）；先在 Unity 按 Play、車子落定後再啟動。
- robot:=sim 預設 sim_odom:=imu_heading（決策 D18）：位置用 Unity 物理里程，航向累加模擬 IMU 轉角，
  Unity 要套用 S15 的 unity_patch。physics 模式的航向是指令轉角累加，轉身碰到障礙物時看不到被推開的
  轉動；commanded＋EKF（S15）在時鐘不準的筆電上航向誤差大（docs/test_log.md 2026-12-10）。
- robot:=real 不啟動機器人層：上游容器與 IMU／EKF（E07）要先在跑，提供 /scan 與 odom→base_link。
- scan_resample_node 把 /scan 補成固定點數的 /team/scan 給 slam_toolbox（實車 MS200 每圈點數不固定）。
- 探索結束（explore/status 回報完成，return_to_init 會開回起點）後，另開終端機用
  tools/save_map.sh <名稱> 存 map（pgm、yaml）與 posegraph。
- depth_obstacles 預設 true（D31）：用 depth_image_proc 把對齊深度圖轉成 /team/depth_cloud，供 costmap 的
  depth_layer 避開雷射看不到的低矮障礙（決策 D17）。深度圖 topic 預設 /camera/depth/image_raw
  （depth_image_topic 可改）；camera_info 要在深度圖的同一層（image_transport 慣例），相機 TF 要由深度來源提供。
  實車深度沒有對齊彩色（E01）；要關深度寫 depth_obstacles:=false。
- patrol:=true（預設）時，探索完成後由 coverage_patrol_node 開去還沒近距離看過的空地
  （含障礙物背面），再回啟動時的位姿；patrol:=false 時由 explore_lite 直接回起點。
- record_keyframes（預設 true）時另存彩色＋深度影格與起始位姿到 keyframe_dir（S19、D26；keyframes/ 不進 git），
  建完圖後用 tools/find_landmarks.py 標地標。要從起始區啟動。
- record:=true（預設）時錄 rosbag2 到目前目錄下的 bags/（決策 D13；bags/ 不進 git）。
- 車子不是繞 base_link 轉，而是繞 config/robot_geometry.yaml 的旋轉中心轉。這裡發布靜態 TF
  base_link → base_rotation_center，並把車體外框換算到旋轉中心座標，覆寫 Nav2 的 footprint；
  Nav2 與 explore_lite 以 base_rotation_center 為車的參考點（nav2_params.yaml、explore.yaml）。
"""
import os
import tempfile
import time
from typing import List

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (EqualsSubstitution, LaunchConfiguration, NotSubstitution,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml

from wildbot_team_ros._nav2_setup import (LATTICE, ROTATION_FRAME, footprint_about_rotation_center,
                                          inflation_radius, load_geometry, static_map_topic_rewrite)

_ROBOTS = ("sim", "real")
# 實車原地轉向速度。E01 量到實車 0.05 rad/s 就轉得動（沒有死區），模擬有 0.2 rad/s 死區所以共用值留 1.0；
# 2026-12-15 實車建圖 run 2 在起點附近以約 0.8–0.9 rad/s 原地轉，SLAM 在那段跳了 0.26 m。
_REAL_ROTATE_TO_HEADING_RADPS = "0.5"
# 實車全域 costmap 的深度只讀記憶（D30）：全域即時深度來源不清除，誤標累積後把車圍在 1.5 m² 內（2026-12-15 run 4）。
_REAL_GLOBAL_DEPTH_SOURCES = "depth_memory"
# 實車建圖的恢復行為與碰撞防護（D29）：local 也讀深度記憶（D44 起不經 ObstacleLayer，改用取代式的 depth_memory_layer）；
# 恢復行為不清 costmap、不用 Spin（另一棵行為樹）；Spin 行為（巡邏到點轉向仍會用）上限降到 0.5 rad/s。
_REAL_LOCAL_DEPTH_SOURCES = "depth"
# 深度記憶格網（D44）比局部 costmap 視窗每邊多這麼多：StaticLayer 的更新範圍用它自己地圖的 map 座標，
# 局部 costmap 是 odom 座標，兩者差一個 map→odom（第五趟總位移 0.69 m），格網要夠大視窗內的格才一定被重畫。
_DEPTH_GRID_MARGIN_M = 1.5
_REAL_SPIN_MAX_RADPS = "0.5"
# 實車局部 costmap 解析度（共用值 0.05）。2026-12-20 第六趟：離東牆 0.42 m 原地轉 166°，雷射對矩形外框
# 實際間隙 4.1 cm，0.05 m 格把它吃掉，RPP 判 collision ahead、探索最後一個邊界被列黑名單；0.025 m 不判撞。
_REAL_LOCAL_COSTMAP_RESOLUTION_M = "0.025"
# 實車深度轉動閘門（D47）：深度時間戳延遲，轉動時投影會歪（第七趟 −0.6 rad/s 偏 +2.5～+4.5°）；
# |wz| ≥ 0.1 rad/s 或停下 0.5 s 內整張深度點雲不發布，即時深度層與深度記憶都吃 /team/depth_cloud。
# 0.05 → 0.1（組員 A，2026-12-21 teleop 建圖）：直線行駛 EKF |wz| 90 百分位 0.048，0.05 擋掉約 41% 的深度。
_REAL_ROTATION_GATE = {"rotation_max_radps": 0.1, "rotation_settle_s": 0.5}
_SIM_ODOM = ("physics", "commanded", "imu_heading")
# 建圖時錄的 topic（決策 D13）。map 只錄更新，事後可由 posegraph 重建。
_BAG_TOPICS = [
    "/scan", "/team/scan", "/joint_states", "/team/nav_map", "/tf", "/tf_static", "/imu/data", "/base_controller/odom", "/base_controller/cmd_vel",
    "/map", "/team/padded_map", "/explore/status", "/explore/frontiers",
    "/global_costmap/costmap", "/global_costmap/costmap_updates",
    "/local_costmap/costmap", "/local_costmap/costmap_updates",
    "/plan",  # 實際用的全域路徑，事後才看得到車當時比較的是哪一條
    "/team/depth_memory", "/team/depth_memory_grid", "/team/obstacle_halo",
    # 深度除錯用（實車 2026-12-15：深度記憶偏了 0.23 m，bag 沒有原始深度可回頭查時間差與外參）
    # 不錄 /team/depth_cloud_raw（每則 16 MB、7.5 Hz≈120 MB/s）和 /team/depth_cloud（每則 9 MB、約 2 Hz≈20 MB/s）：
    # 可由原始深度圖＋內參＋ TF 重建。實測（2026-12-15，50 s）：深度圖 1.8 MB/s、彩色 4.7 MB/s，其餘可忽略。
    "/camera/depth/camera_info", "/camera/color/camera_info",   # 內參
    "/camera/depth/image_raw/compressedDepth",                  # 原始深度圖（無損壓縮）
    "/camera/color/image_raw/compressed",                       # 彩色（JPEG），對照現場
    "/odometry/filtered", "/cmd_vel", "/cmd_vel_nav", "/cmd_vel_smoothed",
    "/local_costmap/depth_layer_raw", "/global_costmap/depth_layer_raw",   # 深度層單獨標了哪些格
    "/received_global_plan", "/plan_smoothed", "/unsmoothed_plan",
    "/collision_monitor_state", "/behavior_tree_log", "/diagnostics", "/rosout",
]


_SYSMON_SCRIPT = r'''
mkdir -p "$(dirname "$1")"
top -b -d 1 -w 160 -o %CPU | awk '/^top -/{c=0} {if (++c <= 22) print "TOP " $0; fflush()}' >> "$1" &
trap 'kill $(jobs -p) 2>/dev/null' EXIT
while true; do
  printf 'T %s\n' "$(date +%s.%N)"
  for f in cpu io memory; do printf 'PSI %s %s\n' "$f" "$(grep -h '^some' /proc/pressure/$f 2>/dev/null)"; done
  grep -hE ' (nvme[0-9]+n[0-9]+|sd[a-z]+|mmcblk[0-9]+) ' /proc/diskstats 2>/dev/null | sed 's/^/DISK /'
  sleep 0.2
done >> "$1" 2>&1
'''


def _with_depth_inflation(nav2_params_path: str) -> str:
    """實車：只有全域 costmap 加 depth_inflation_layer（D39；local costmap 不加）。StaticLayer 讀 /team/obstacle_halo（全域 costmap 的 lethal 格裡
    孤立小障礙、不含牆的高成本膨脹帶），插在 inflation_layer 前。
    模擬沒有這個 topic，StaticLayer 會一直等地圖，所以只在實車的暫存參數檔加，nav2_params.yaml 不動。"""
    with open(nav2_params_path, encoding="utf-8") as f:
        params = yaml.safe_load(f)
    for costmap in ("global_costmap",):
        node = params[costmap][costmap]["ros__parameters"]
        plugins = [p for p in node["plugins"] if p != "depth_inflation_layer"]
        plugins.insert(plugins.index("inflation_layer"), "depth_inflation_layer")
        node["plugins"] = plugins
        node["depth_inflation_layer"] = {
            "plugin": "nav2_costmap_2d::StaticLayer", "map_topic": "/team/obstacle_halo",
            "map_subscribe_transient_local": True, "subscribe_to_updates": False,
        }
        # StaticLayer 的 use_maximum、trinary_costmap 是整張 costmap 的參數，不是逐層參數（放在層底下會被忽略，
        # 值 < 100 變成 0）。use_maximum 必須 True，否則靜態層後面的層會被覆寫；trinary_costmap False 才保留 1–98 的值。
        # 全域的 /team/padded_map 只有 0、100、-1，不受 trinary_costmap 影響。
        node["use_maximum"] = True
        node["trinary_costmap"] = False
    out = tempfile.NamedTemporaryFile("w", suffix="_nav2_params_real.yaml", delete=False, encoding="utf-8")
    yaml.safe_dump(params, out, allow_unicode=True)
    out.close()
    return out.name


def _with_local_depth_memory(nav2_params_path: str) -> str:
    """實車：局部 costmap 加 depth_memory_layer（D44）。StaticLayer 讀 /team/depth_memory_grid（map 座標、以車為中心），
    每次整張取代並用最新的 map→odom 轉換，深度障礙隨 SLAM 修正對齊、舊位置不殘留；放在 plugins 的第一個，
    use_maximum 讓後面的雷射層、深度層、膨脹層疊上去不被覆寫。
    模擬沒有這個 topic，StaticLayer 會一直等地圖，所以只在實車的暫存參數檔加，nav2_params.yaml 不動。"""
    with open(nav2_params_path, encoding="utf-8") as f:
        params = yaml.safe_load(f)
    node = params["local_costmap"]["local_costmap"]["ros__parameters"]
    node["plugins"] = ["depth_memory_layer"] + [p for p in node["plugins"] if p != "depth_memory_layer"]
    node["depth_memory_layer"] = {
        "plugin": "nav2_costmap_2d::StaticLayer", "map_topic": "/team/depth_memory_grid",
        "map_subscribe_transient_local": True, "subscribe_to_updates": False,
    }
    node["use_maximum"] = True
    out = tempfile.NamedTemporaryFile("w", suffix="_nav2_params_local_depth.yaml", delete=False, encoding="utf-8")
    yaml.safe_dump(params, out, allow_unicode=True)
    out.close()
    return out.name


# 實車局部即時深度層（D47）：ObstacleLayer（clearing False）標了就永遠留著，第七趟轉動時投影歪掉的格把車困住。
# 換成 STVL，體素 voxel_decay 秒後自己消失（線性）；深度記憶（depth_memory_layer）是確認過的位置，不衰減。
_REAL_LOCAL_DEPTH_DECAY_S = 5.0
STVL_PLUGIN = "spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer"


def _with_local_stvl(nav2_params_path: str) -> str:
    """實車：局部 costmap 的 depth_layer 換成 STVL（線性衰減 _REAL_LOCAL_DEPTH_DECAY_S 秒、只標記不清除）。
    高度、距離門檻沿用 nav2_params.yaml 原本 depth_layer.depth 的值，數值只寫在一個地方；全域與模擬不動（模擬容器沒裝 STVL）。"""
    with open(nav2_params_path, encoding="utf-8") as f:
        params = yaml.safe_load(f)
    node = params["local_costmap"]["local_costmap"]["ros__parameters"]
    old = node["depth_layer"]["depth"]
    node["depth_layer"] = {
        "plugin": STVL_PLUGIN, "enabled": True,
        "voxel_decay": _REAL_LOCAL_DEPTH_DECAY_S, "decay_model": 0,       # 0＝線性，voxel_decay 單位 s
        "voxel_size": float(_REAL_LOCAL_COSTMAP_RESOLUTION_M), "track_unknown_space": False,
        "mark_threshold": 0, "update_footprint_enabled": True, "combination_method": 1,   # 1＝取最大
        "origin_z": 0.0, "publish_voxel_map": False, "transform_tolerance": 0.2, "mapping_mode": False,
        "map_save_duration": 60.0, "observation_sources": "depth",
        "depth": {
            "data_type": "PointCloud2", "topic": old["topic"], "marking": True, "clearing": False,
            "obstacle_range": float(old["obstacle_max_range"]),
            "min_obstacle_height": float(old["min_obstacle_height"]),
            "max_obstacle_height": float(old["max_obstacle_height"]),
            "expected_update_rate": 0.0, "observation_persistence": 0.0, "inf_is_valid": False,
            "filter": "passthrough", "voxel_min_points": 0, "clear_after_reading": True,
        },
    }
    out = tempfile.NamedTemporaryFile("w", suffix="_nav2_params_local_stvl.yaml", delete=False, encoding="utf-8")
    yaml.safe_dump(params, out, allow_unicode=True)
    out.close()
    return out.name


def _depth_memory_filter(nav2_params_path: str) -> dict:
    """深度記憶節點的高度與距離門檻，取自全域 depth_layer 的即時深度來源，兩邊才不會不一致；
    格網視窗大小取自局部 costmap 的 width、height（D44）。"""
    with open(nav2_params_path, encoding="utf-8") as f:
        params = yaml.safe_load(f)
    depth = params["global_costmap"]["global_costmap"]["ros__parameters"]["depth_layer"]["depth"]
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    return {"min_height_m": float(depth["min_obstacle_height"]), "max_height_m": float(depth["max_obstacle_height"]),
            "min_range_m": float(depth["obstacle_min_range"]), "max_range_m": float(depth["obstacle_max_range"]),
            "grid_half_size_m": 0.5 * max(float(local["width"]), float(local["height"])) + _DEPTH_GRID_MARGIN_M}


_REAL_KEYFRAME_PARAMS = {
    "depth_camera_info_topic": "/camera/depth/camera_info", "register_stride": 2,
    "fallback_fx": 889.0, "fallback_fy": 889.0, "fallback_cx": 640.0, "fallback_cy": 360.0,
}


def _robot_layer(context, *args, **kwargs):
    """依 robot 讀幾何，發布旋轉中心 TF，並啟動用換算後 footprint 的 Nav2。"""
    robot = LaunchConfiguration("robot").perform(context)
    if robot not in _ROBOTS:
        raise RuntimeError(f"robot 只能是 {'|'.join(_ROBOTS)}，收到 {robot!r}")
    use_sim_time = LaunchConfiguration("use_sim_time")
    g = load_geometry(LaunchConfiguration("geometry_file").perform(context), robot)
    footprint = footprint_about_rotation_center(g)
    lattice = os.path.join(get_package_share_directory("nav2_smac_planner"), *LATTICE)
    if not os.path.isfile(lattice):
        raise RuntimeError(f"找不到 Smac lattice 檔：{lattice}")

    rotation_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="rotation_center_tf",
        arguments=["--x", str(g["rotation_center_x_m"]), "--y", str(g["rotation_center_y_m"]),
                   "--z", "0", "--frame-id", "base_link", "--child-frame-id", ROTATION_FRAME],
        parameters=[{"use_sim_time": use_sim_time}],
    )
    padding = LaunchConfiguration("obstacle_padding").perform(context).lower() == "true"
    rewrites = {"footprint": footprint, "inflation_radius": inflation_radius(g), "lattice_filepath": lattice,
                **static_map_topic_rewrite(padding),    # 完整路徑：不能用 "map_topic" 鍵名（會連膨脹帶那一層一起改掉）
                "default_nav_to_pose_bt_xml": os.path.join(
                    get_package_share_directory("wildbot_team_ros"), "config",
                    "navigate_with_planner_fallback.xml")}
    if robot == "real":
        rewrites["rotate_to_heading_angular_vel"] = _REAL_ROTATE_TO_HEADING_RADPS
        rewrites["global_costmap.global_costmap.ros__parameters.depth_layer.observation_sources"] = (
            _REAL_GLOBAL_DEPTH_SOURCES)
        rewrites["local_costmap.local_costmap.ros__parameters.depth_layer.observation_sources"] = (
            _REAL_LOCAL_DEPTH_SOURCES)
        rewrites["max_rotational_vel"] = _REAL_SPIN_MAX_RADPS
        rewrites["local_costmap.local_costmap.ros__parameters.resolution"] = _REAL_LOCAL_COSTMAP_RESOLUTION_M
        if LaunchConfiguration("grid_navfn").perform(context).lower() == "true":
            # D40：備援用的 NavFn（id 不變，行為樹不用改）換成格網最低成本版
            rewrites["planner_server.ros__parameters.NavFn.plugin"] = "wildbot_navfn_grid::GridNavfnPlanner"
        rewrites["default_nav_to_pose_bt_xml"] = os.path.join(
            get_package_share_directory("wildbot_team_ros"), "config", "navigate_real_recovery.xml")
    source = LaunchConfiguration("nav2_params_file").perform(context)
    if robot == "real":
        source = _with_local_stvl(_with_local_depth_memory(source))
    if robot == "real" and padding:
        source = _with_depth_inflation(source)
    nav2_params = RewrittenYaml(
        source_file=source,
        param_rewrites=rewrites,
        convert_types=True,      # inflation_radius 要是 float；footprint 轉不成數字，維持字串
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"])),
        launch_arguments={
            "params_file": nav2_params,
            "use_sim_time": use_sim_time,
            "autostart": "true",
        }.items(),
    )
    actions = [rotation_tf, nav2]
    if padding:
        actions.append(Node(
            package="wildbot_team_ros", executable="obstacle_padding_node", name="obstacle_padding_node",
            output="screen",
            parameters=[PathJoinSubstitution([FindPackageShare("wildbot_team_ros"), "config",
                                              "obstacle_padding.yaml"]), {"use_sim_time": use_sim_time}],
        ))

    sim_odom = LaunchConfiguration("sim_odom").perform(context)
    if sim_odom not in _SIM_ODOM:
        raise RuntimeError(f"sim_odom 只能是 {'|'.join(_SIM_ODOM)}，收到 {sim_odom!r}")
    # robot:=real 的 EKF 屬機器人層（bringup.launch.py），這裡不重複啟動。
    if robot == "sim" and sim_odom == "commanded":
        actions.append(Node(
            package="robot_localization", executable="ekf_node", name="ekf_filter_node",
            output="screen",
            parameters=[PathJoinSubstitution([FindPackageShare("wildbot_team_ros"), "config", "ekf.yaml"]),
                        {"use_sim_time": use_sim_time}],
        ))
    if LaunchConfiguration("record_keyframes").perform(context).lower() == "true":
        keyframe_params = {"use_sim_time": use_sim_time, "keyframe_dir": LaunchConfiguration("keyframe_dir")}
        if robot == "real":
            # 實車深度 1280×800 沒對齊彩色 1280×720、彩色內參是 0（2026-12-13）：軟體對齊，內參備用值同 target_localizer_field.yaml
            keyframe_params.update(_REAL_KEYFRAME_PARAMS)
        actions.append(Node(
            package="wildbot_team_ros", executable="keyframe_recorder_node", name="keyframe_recorder_node",
            output="screen", parameters=[keyframe_params],
        ))
    if LaunchConfiguration("depth_obstacles").perform(context).lower() == "true":
        depth_topic = LaunchConfiguration("depth_image_topic").perform(context)
        if not depth_topic:
            raise RuntimeError("depth_obstacles:=true 要同時給 depth_image_topic:=<對齊深度圖 topic>")
        actions.append(Node(
            package="depth_image_proc",
            executable="point_cloud_xyz_node",
            name="depth_cloud_node",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
            remappings=[("image_rect", depth_topic), ("points", "/team/depth_cloud_raw")],
        ))
        actions.append(Node(
            package="wildbot_team_ros", executable="self_filter_node", name="self_filter_node", output="screen",
            parameters=[PathJoinSubstitution([FindPackageShare("wildbot_team_ros"), "config", "self_filter.yaml"]),
                        {"use_sim_time": use_sim_time, **(_REAL_ROTATION_GATE if robot == "real" else {})}],
        ))
        memory_filter = _depth_memory_filter(LaunchConfiguration("nav2_params_file").perform(context))
        actions.append(Node(
            package="wildbot_team_ros", executable="depth_memory_node", name="depth_memory_node",
            output="screen", parameters=[memory_filter, {
                "use_sim_time": use_sim_time,
                # 深度記憶清除（D43）預設關：bag 重放無法證明不會清掉雷射看不到的低矮障礙；depth_clear:=true 才開
                "clear_min_misses": ParameterValue(PythonExpression(
                    ["3 if '", LaunchConfiguration("depth_clear"), "'.lower() == 'true' else 0"]), value_type=int)}],
        ))
    return actions


def generate_launch_description() -> LaunchDescription:
    pkg = FindPackageShare("wildbot_team_ros")
    robot = LaunchConfiguration("robot")
    use_sim_time = LaunchConfiguration("use_sim_time")
    slam_params = LaunchConfiguration("slam_params_file")
    explore_params = LaunchConfiguration("explore_params_file")

    args = [
        DeclareLaunchArgument("robot", default_value="sim", description="sim 或 real（決策 D10）"),
        # Unity 不發布 /clock，UnityBridgeNode 用節點時間蓋時間戳，所以模擬也用 false。
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("slam_params_file",
                              default_value=PathJoinSubstitution([pkg, "config", "slam_toolbox.yaml"])),
        DeclareLaunchArgument("nav2_params_file",
                              default_value=PathJoinSubstitution([pkg, "config", "nav2_params.yaml"])),
        DeclareLaunchArgument("geometry_file",
                              default_value=PathJoinSubstitution([pkg, "config", "robot_geometry.yaml"])),
        DeclareLaunchArgument("explore_params_file",
                              default_value=PathJoinSubstitution([pkg, "config", "explore.yaml"])),
        DeclareLaunchArgument("bridge_params_file",
                              default_value=PathJoinSubstitution([pkg, "config", "unity_bridge_sim.yaml"])),
        DeclareLaunchArgument("sim_odom", default_value="imu_heading",
                              description="只在 robot:=sim 有用：imu_heading（D18）｜commanded（IMU＋EKF）｜physics"),
        DeclareLaunchArgument("explore", default_value="true",
                              description="false 時只跑 slam_toolbox＋Nav2，方便單獨除錯"),
        DeclareLaunchArgument("patrol", default_value="true",
                              description="探索完成後巡邏沒近距離看過的空地再回起點"),
        DeclareLaunchArgument("coverage_params_file",
                              default_value=PathJoinSubstitution([pkg, "config", "coverage.yaml"])),
        DeclareLaunchArgument("obstacle_padding", default_value="true",
                              description="全域 costmap 讀加寬孤立小障礙後的地圖（決策 D19）"),
        DeclareLaunchArgument("grid_navfn", default_value="true",
                              description="實車：備援規劃器 NavFn 換成 wildbot_navfn_grid（格網最低成本，決策 D40）；需先建置該套件，寫 false 用原版"),
        DeclareLaunchArgument("planner", default_value="navfn",
                              description="navfn＝只用 NavFn，不用 Smac Lattice（預設，2026-12-20 起：Lattice 在實車橋入口繞路原地轉，見 docs/test_log.md）；"
                                          "lattice＝先 GridBased（Smac Lattice）失敗再退 NavFn（D20）（行為樹的 PlannerSelector 由 /planner_selector 指定 NavFn，探索代理的預檢也只問 NavFn）"),
        DeclareLaunchArgument("depth_clear", default_value="false",
                              description="深度記憶清除（D43）：true＝視線連續 3 次穿過已確認的格就移除（odom 漂移留下的舊複製、被搬走的物體）；"
                                          "預設 false，bag 重放無法證明不會清掉看不到的低矮障礙"),
        DeclareLaunchArgument("depth_obstacles", default_value="true",
                              description="預設啟動深度圖轉點雲節點（決策 D17、D31）；明確寫 false 才關"),
        DeclareLaunchArgument("depth_image_topic", default_value="/camera/depth/image_raw",
                              description="深度圖 topic；depth_obstacles 為 true 時使用"),
        DeclareLaunchArgument("record_keyframes", default_value="true",
                              description="預設存影格供地標辨識（S19）；明確寫 false 才關。要從起始區啟動（第一筆位姿存成 home）"),
        DeclareLaunchArgument("keyframe_dir",
                              default_value=["keyframes/", robot, time.strftime("_%Y%m%d_%H%M%S")]),
        DeclareLaunchArgument("record", default_value="true", description="錄 rosbag2（決策 D13）"),
    ]

    bridge = Node(
        package="wildbot_team_ros",
        executable="unity_bridge_node",
        name="unity_bridge_node",
        output="screen",
        parameters=[LaunchConfiguration("bridge_params_file"),
                    {"use_sim_time": use_sim_time, "sim_odom": LaunchConfiguration("sim_odom")}],
        condition=IfCondition(EqualsSubstitution(robot, "sim")),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("slam_toolbox"), "launch", "online_async_launch.py"])),
        launch_arguments={
            "slam_params_file": slam_params,
            "use_sim_time": use_sim_time,   # 上游預設是 true，一定要明確傳
            "autostart": "true",
        }.items(),
    )

    resample = Node(
        package="wildbot_team_ros",
        executable="scan_resample_node",
        name="scan_resample_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
    )

    explore = Node(
        package="explore_lite",
        executable="explore",
        name="explore_node",
        output="screen",
        parameters=[explore_params, {
            "use_sim_time": use_sim_time,
            "return_to_init": ParameterValue(NotSubstitution(LaunchConfiguration("patrol")), value_type=bool),
            # 邊界讀 Nav2 靜態層用的 /team/padded_map（D19 加寬後）。
            # /map_updates 是原圖的局部更新，套到加寬圖上會把加寬的格子蓋回去，所以改指向不存在的 topic，
            # 只吃整張圖（/team/padded_map 每次 /map 更新都整張重發）。
            "costmap_topic": ParameterValue(PythonExpression(
                ["'/team/padded_map' if '", LaunchConfiguration("obstacle_padding"),
                 "'.lower() == 'true' else '/map'"]), value_type=str),
            "costmap_updates_topic": ParameterValue(PythonExpression(
                ["'/team/padded_map_updates' if '", LaunchConfiguration("obstacle_padding"),
                 "'.lower() == 'true' else '/map_updates'"]), value_type=str),
        }],
        # 實車：目標先經 ExploreGoalProxyNode（挪到可停靠格、依序處理取消與新目標）再給 Nav2
        remappings=[("navigate_to_pose", PythonExpression(
            ["'explore_navigate_to_pose' if '", robot, "' == 'real' else 'navigate_to_pose'"]))],
        condition=IfCondition(LaunchConfiguration("explore")),
    )

    explore_proxy = Node(
        package="wildbot_team_ros", executable="explore_goal_proxy_node", name="explore_goal_proxy_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time, "robot": robot, "geometry_file": LaunchConfiguration("geometry_file"),
                     # 探索目標：沒有恢復行為、只看位置到達的行為樹（D34）；失敗後由代理節點沿軌跡倒退
                     "explore_bt": os.path.join(get_package_share_directory("wildbot_team_ros"), "config",
                                                "navigate_real_explore.xml"),
                     # planner:=navfn 時預檢也只問 NavFn（不經 Smac Lattice）
                     "precheck_planners": ParameterValue(PythonExpression(
                         ["'[\"NavFn\"]' if '", LaunchConfiguration("planner"), "' == 'navfn' else '[\"GridBased\", \"NavFn\"]'"]),
                         value_type=List[str])}],
        condition=IfCondition(PythonExpression(
            ["'", robot, "' == 'real' and '", LaunchConfiguration("explore"), "'.lower() == 'true'"])),
    )

    # planner:=navfn：行為樹的 PlannerSelector（default_planner="GridBased"、topic_name="planner_selector"）訂閱 /planner_selector，
    # 收到字串就改用那個規劃器；Nav2 以 transient_local 訂閱，所以要持續發（發布者結束後鎖存值也跟著消失）。
    planner_selector = ExecuteProcess(
        cmd=["ros2", "topic", "pub", "-r", "1", "--qos-durability", "transient_local", "--qos-reliability", "reliable",
             "/planner_selector", "std_msgs/msg/String", "{data: NavFn}"],
        output="log",
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration("planner"), "' == 'navfn'"])),
    )

    patrol = Node(
        package="wildbot_team_ros",
        executable="coverage_patrol_node",
        name="coverage_patrol_node",
        output="screen",
        parameters=[LaunchConfiguration("coverage_params_file"),
                    {"use_sim_time": use_sim_time, "robot": robot,
                     "geometry_file": LaunchConfiguration("geometry_file"),
                     # 實車且有探索代理時，巡邏目標也經代理（D36）；沒有代理（explore:=false）就直送 Nav2
                     "goal_action": ParameterValue(PythonExpression(
                         ["'patrol_navigate_to_pose' if '", robot, "' == 'real' and '", LaunchConfiguration("explore"),
                          "'.lower() == 'true' else 'navigate_to_pose'"]), value_type=str)}],
        condition=IfCondition(LaunchConfiguration("patrol")),
    )

    bag_name = ["mapping_", robot, time.strftime("_%Y%m%d_%H%M%S")]
    # 系統負載旁路記錄（D34）：0.1～0.3 s 的全系統停頓（實車 2026-12-17 run2：/tf、/scan、控制器同時中斷）要能對照
    # CPU、磁碟與記憶體壓力。每 0.2 s 一行：時間、/proc/pressure（cpu、io、memory 的累計停滯微秒）、磁碟累計扇區與忙碌 ms；
    # 每 1 s 一份 top（前 22 行，行首加 TOP；依 CPU 排序）。檔名＝bag 名稱＋_sysmon.log，與 bag 放在一起。
    sysmon = ExecuteProcess(
        cmd=["bash", "-c", _SYSMON_SCRIPT, "sysmon", PathJoinSubstitution(["bags", [*bag_name, "_sysmon.log"]])],
        output="log",
        condition=IfCondition(LaunchConfiguration("record")),
    )

    bag = ExecuteProcess(
        cmd=["ros2", "bag", "record", "-o",
             PathJoinSubstitution(["bags", bag_name]),
             "--qos-profile-overrides-path",
             os.path.join(get_package_share_directory("wildbot_team_ros"), "config", "bag_qos_overrides.yaml"),
             *_BAG_TOPICS],
        output="screen",
        condition=IfCondition(LaunchConfiguration("record")),
    )

    return LaunchDescription([*args, OpaqueFunction(function=_robot_layer),
                              bridge, resample, slam, explore_proxy, planner_selector, explore, patrol, sysmon, bag])

