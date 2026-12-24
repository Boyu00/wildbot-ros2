"""用已存地圖定位與導航：map_server＋AMCL＋Nav2（S03；決策 D02、D04、D17；負責：B）。

由 bringup.launch.py include，不單獨啟動機器人層（要先有 /scan 與 odom→base_link）。

- 定位（AMCL）讀雷射地圖 map:=<名稱>.yaml，發布在 /map。
- 路徑規劃讀同一次建圖存的 <名稱>_nav.yaml（雷射看不到的低矮障礙，例如橋端），由第二個
  map_server 發布 /team/nav_map；沒有這個檔就啟動失敗，不退回雷射地圖。
- localizer:=slam_toolbox（S22 備案，預設 amcl）：用 <名稱>.posegraph 定位，位姿同樣發布在 /amcl_pose；
  只能配 mission:=false，nav2_overlay 的 amcl 段落對它沒有作用。
- nav2_overlay:=<config/ 內的檔名或絕對路徑>：把小檔疊在 nav2_params.yaml 上（S22），預設不疊。
- obstacle_padding:=true（預設，D19）時全域 costmap 讀加寬孤立小障礙後的 /team/padded_map。
- 開場要給初始位姿（Nav2Navigator.set_initial_pose 或 Foxglove 的 /initialpose），AMCL 才會發布 map→odom。
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

from wildbot_team_ros._nav2_setup import (LATTICE, ROTATION_FRAME, check_localizer,
                                           footprint_about_rotation_center, inflation_radius,
                                           load_geometry, merge_overlay, overridden_keys,
                                           planning_map_path, slam_localization_params)

PACKAGE = "wildbot_team_ros"
# 到達判定比的是 AMCL 估計位姿，定位誤差實測 2–7 cm（docs/test_log.md 2026-12-11：容許 0.15 m 時真值誤差多落在 0.14–0.23 m），
# 曾收緊到 0.08 m／0.12 rad。2026-12-20 第一次 N02 實車改回 S03 門檻（0.15 m、0.26 rad）：實車原地轉一段車會平移
# 4–18 cm（平均 8 cm，雷射比對 15 段，EKF 看不到），收緊後轉向到一半就被推出容差圈，重新規劃再轉，120 s 內位置與朝向從未同時達標。
# 代價：判定到達時的真值誤差可能比 2026-12-11 的結果大，要驗收就要另外實量（捲尺）。
_GOAL_XY_M = "0.15"
_GOAL_YAW_RAD = "0.26"
# 到點原地轉向的速度：1.0 rad/s 時判定到達後停車延遲讓車再轉約 18°（bag 實測 2026-12-11）
_ROTATE_TO_HEADING_RADPS = "0.4"
# 規劃器預設容許 0.5 m，路徑終點停在目標附近就會被當成到達
_PLANNER_TOLERANCE_M = "0.05"


def _planner_rewrites(context, robot: str) -> dict:
    """任務用的全域規劃器（D24）。navfn：只規劃位置，到點後由控制器原地轉到指定朝向。"""
    # 實車預設也改 NavFn（2026-12-20 N02：Lattice 在橋入口會先繞到 x≈1.5 原地轉再折回，離線重現 50/80 條規劃如此；
    # 見 docs/test_log.md）。要用 Lattice：planner:=lattice
    planner = LaunchConfiguration("planner").perform(context) or "navfn"
    if planner not in ("navfn", "lattice"):
        raise RuntimeError(f"planner 只能是 navfn 或 lattice，收到 {planner!r}")
    if planner == "lattice":
        return {}
    return {"planner_server.ros__parameters.GridBased.plugin": "nav2_navfn_planner::NavfnPlanner"}


def _bool(context, name: str) -> bool:
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ("true", "false"):
        raise RuntimeError(f"{name} 只能是 true 或 false，收到 {value!r}")
    return value == "true"


def _with_overlay(source: str, overlay_file: str, rewrites: dict) -> str:
    """回傳疊好 overlay 的參數檔路徑；會被 launch 覆寫的鍵直接失敗，避免以為改了其實沒生效。"""
    with open(source, encoding="utf-8") as f:
        base = yaml.safe_load(f)
    with open(overlay_file, encoding="utf-8") as f:
        overlay = yaml.safe_load(f)
    merged = merge_overlay(base, overlay)
    ignored = overridden_keys(overlay, rewrites)
    if ignored:
        raise RuntimeError(f"{overlay_file} 的 {', '.join(ignored)} 會被 navigation.launch.py 覆寫，改了不生效")
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False, encoding="utf-8") as f:
        yaml.safe_dump(merged, f, allow_unicode=True, sort_keys=False)
    return f.name


def _setup(context, *_args, **_kwargs):
    share = get_package_share_directory(PACKAGE)
    robot = LaunchConfiguration("robot").perform(context)
    geometry_file = (LaunchConfiguration("geometry_file").perform(context)
                     or os.path.join(share, "config", "robot_geometry.yaml"))
    geometry = load_geometry(geometry_file, robot)
    map_yaml = LaunchConfiguration("map").perform(context)
    if not map_yaml:
        if robot != "sim":
            raise RuntimeError("robot:=real 要指定 map:=<地圖 yaml>")
        map_yaml = os.path.join(share, "maps", "task2_3_bridge_door.yaml")   # D22
    nav_map = LaunchConfiguration("nav_map").perform(context) or planning_map_path(map_yaml)
    if not os.path.isfile(map_yaml):
        raise RuntimeError(f"找不到地圖：{map_yaml}")
    if not os.path.isfile(nav_map):
        raise RuntimeError(f"找不到規劃用地圖：{nav_map}")
    lattice = os.path.join(get_package_share_directory("nav2_smac_planner"), *LATTICE)
    if not os.path.isfile(lattice):
        raise RuntimeError(f"找不到 Smac lattice 檔：{lattice}")
    localizer = LaunchConfiguration("localizer").perform(context)
    check_localizer(localizer, LaunchConfiguration("mission", default="false").perform(context))
    use_sim_time = LaunchConfiguration("use_sim_time")
    padding = _bool(context, "obstacle_padding")

    rewrites = {
        "footprint": footprint_about_rotation_center(geometry),
        "inflation_radius": inflation_radius(geometry),
        "lattice_filepath": lattice,
        "map_topic": "/team/padded_map" if padding else "/team/nav_map",
        "default_nav_to_pose_bt_xml": os.path.join(share, "config", "navigate_with_planner_fallback.xml"),
        "planner_server.ros__parameters.NavFn.tolerance": _PLANNER_TOLERANCE_M,
        "planner_server.ros__parameters.GridBased.tolerance": _PLANNER_TOLERANCE_M,
        # 建圖時 NavFn 用行進方向當終點朝向（D20）；任務要照指定朝向抵達
        "use_final_approach_orientation": "false",
        # 只改 general_goal_checker；不分層的 key 名稱會連 explore_goal_checker（只看位置：yaw 3.15）一起蓋成 0.12 rad，
        # 讓「只看位置」的檢查器失效（2026-12-20 第一次 N02 實車量到容器內 explore 的 yaw 是 0.12）
        "controller_server.ros__parameters.general_goal_checker.xy_goal_tolerance": _GOAL_XY_M,
        "controller_server.ros__parameters.general_goal_checker.yaw_goal_tolerance": _GOAL_YAW_RAD,
        # 原地轉向超過 10 s 時，只看位移的檢查會誤判卡住
        "controller_server.ros__parameters.progress_checker.plugin": "nav2_controller::PoseProgressChecker",
        **_planner_rewrites(context, robot),
        "rotate_to_heading_angular_vel": _ROTATE_TO_HEADING_RADPS,
    }
    source = (LaunchConfiguration("nav2_params_file").perform(context)
              or os.path.join(share, "config", "nav2_params.yaml"))
    overlay = LaunchConfiguration("nav2_overlay").perform(context)
    if overlay:
        source = _with_overlay(source, os.path.join(share, "config", overlay), rewrites)
    params = RewrittenYaml(source_file=source, param_rewrites=rewrites, convert_types=True)

    actions = [
        Node(package="tf2_ros", executable="static_transform_publisher", name="rotation_center_tf",
             arguments=["--x", str(geometry["rotation_center_x_m"]), "--y", str(geometry["rotation_center_y_m"]),
                        "--z", "0", "--frame-id", "base_link", "--child-frame-id", ROTATION_FRAME],
             parameters=[{"use_sim_time": use_sim_time}]),
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=[{"yaml_filename": map_yaml, "use_sim_time": use_sim_time}]),
        Node(package="nav2_map_server", executable="map_server", name="nav_map_server", output="screen",
             parameters=[{"yaml_filename": nav_map, "topic_name": "/team/nav_map", "use_sim_time": use_sim_time}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_localization",
             output="screen", parameters=[{"use_sim_time": use_sim_time, "autostart": True,
                                           "node_names": ["map_server", "nav_map_server", localizer]}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py")),
            launch_arguments={"params_file": params, "use_sim_time": use_sim_time, "autostart": "true"}.items()),
    ]
    if localizer == "amcl":
        actions.append(Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen",
                            parameters=[params, {"use_sim_time": use_sim_time}]))
    else:
        # 位姿改用 AMCL 的 topic 名稱，任務、檢查腳本與 rosbag 不用改；它自己的 /map 讓給 map_server
        actions.append(Node(
            package="slam_toolbox", executable="localization_slam_toolbox_node", name="slam_toolbox",
            output="screen",
            parameters=[os.path.join(share, "config", "slam_toolbox.yaml"),
                        {**slam_localization_params(map_yaml), "use_sim_time": use_sim_time}],
            remappings=[("pose", "/amcl_pose"), ("/map", "/team/slam_map"),
                        ("/map_metadata", "/team/slam_map_metadata")]))
    if padding:
        actions.append(Node(
            package=PACKAGE, executable="obstacle_padding_node", name="obstacle_padding_node", output="screen",
            parameters=[os.path.join(share, "config", "obstacle_padding.yaml"), {"use_sim_time": use_sim_time}],
            remappings=[("/map", "/team/nav_map")]))
    if _bool(context, "depth_obstacles"):
        depth_topic = LaunchConfiguration("depth_image_topic").perform(context)
        if not depth_topic:
            raise RuntimeError("depth_obstacles:=true 要同時給 depth_image_topic:=<對齊深度圖 topic>")
        actions.append(Node(
            package="depth_image_proc", executable="point_cloud_xyz_node", name="depth_cloud_node",
            output="screen", parameters=[{"use_sim_time": use_sim_time}],
            remappings=[("image_rect", depth_topic), ("points", "/team/depth_cloud_raw")]))
        actions.append(Node(
            package=PACKAGE, executable="self_filter_node", name="self_filter_node", output="screen",
            parameters=[os.path.join(share, "config", "self_filter.yaml"), {"use_sim_time": use_sim_time}]))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="sim", description="sim｜real"),
        DeclareLaunchArgument("map", default_value="",
                              description="雷射地圖 yaml；robot:=sim 預設套件內的 task2_3_bridge_door.yaml"),
        DeclareLaunchArgument("nav_map", default_value="", description="規劃用地圖 yaml；預設 map 旁的 <名稱>_nav.yaml"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("nav2_params_file", default_value=""),
        DeclareLaunchArgument("localizer", default_value="amcl",
                              description="amcl｜slam_toolbox（備案，只能配 mission:=false）"),
        DeclareLaunchArgument("nav2_overlay", default_value="",
                              description="疊在 nav2 參數上的小檔（config/ 內檔名或絕對路徑）；空字串不疊"),
        DeclareLaunchArgument("geometry_file", default_value=""),
        DeclareLaunchArgument("planner", default_value="",
                              description="navfn｜lattice；空字串：sim 用 navfn、real 用 lattice（D24）"),
        DeclareLaunchArgument("obstacle_padding", default_value="true"),
        DeclareLaunchArgument("depth_obstacles", default_value="false",
                              description="true 時局部與全域 costmap 另讀即時深度點雲（D17）"),
        DeclareLaunchArgument("depth_image_topic", default_value=""),
        OpaqueFunction(function=_setup),
    ])
