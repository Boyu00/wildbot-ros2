"""bringup.launch.py：模擬與實車共用的啟動檔（決策 D10）。

    ros2 launch wildbot_team_ros bringup.launch.py robot:=sim mission_profile:=sim_task2
    ros2 launch wildbot_team_ros bringup.launch.py robot:=sim mission:=false           # 只開導航
    ros2 launch wildbot_team_ros bringup.launch.py robot:=sim sim_odom:=commanded   # S15 EKF 演練
    ros2 launch wildbot_team_ros bringup.launch.py robot:=sim mission_profile:=sim_task3 sim_odom_noise:=true  # S18 正式試跑與錄影
    ros2 launch wildbot_team_ros bringup.launch.py robot:=real nav2:=true map:=<地圖 yaml>

包含的節點（元件圖）：
- robot:=sim：UnityBridgeNode（config/unity_bridge_sim.yaml）；sim_odom:=commanded 時另啟 EKF（config/ekf.yaml）。
  sim_odom_noise:=true（S18，只配 sim_odom:=imu_heading）時橋接節點的里程加雜訊；預設關閉，
  S04、S09、S13 的 5 次正式試跑與錄影要開啟（tasks.csv S18）。
- robot:=real：EKF、wit_ros2_imu、base_link→imu_link 靜態 TF（config/imu.yaml，E07）。
  imu_driver:=false：驅動已在別的容器跑時不再啟動（序列埠只能一支程式開）。
- robot:=real 另發布 base_link→camera_link 靜態 TF（config/camera_tf.yaml，E01 實量；camera_tf:=false 關閉）。
- nav2:=true（sim 預設；real 要自己指定）時 include navigation.launch.py：用已存地圖跑 map_server＋AMCL＋Nav2（S03）。
  地圖參數見該檔；robot:=sim 預設套件內的 task2_3_bridge_door。
  depth_obstacles：costmap 另讀深度點雲；預設開（D31），明確寫 false 才關。
- mission:=true（預設）時啟動 MissionNode（M05；config/mission.yaml＋mission_profile、waypoints；
  robot:=real 另疊 config/mission_field.yaml，覆蓋實車的 topic 名稱等，M06）。
  waypoints 空字串時 robot:=sim 用 configs/waypoints_sim_task2_3.yaml，robot:=real 用 configs/waypoints_field.yaml。
- perception:=true 時啟動 A 的 DetectorNode、TargetLocalizerNode（預設 false：兩個節點合併後再改預設）。
  設定檔依 robot：sim 用 config/detector_sim.yaml、target_localizer_sim.yaml；real 用 *_field.yaml。
- record:=true（預設）時錄 rosbag2 到 bags/<mission_profile>_<時間>（D13；bags/ 不進 git）。
  /tf 依 config/bag_qos_overrides.yaml 固定用 VOLATILE 訂閱，否則實車 bag 收不到關節 TF（docs/platform_notes.md「TF」）。
- MissionNode 非 0 結束（被 kill、例外）時整個 launch 一起關：否則 Nav2 的目標沒人取消，車會繼續開到終點
  （E04 對照組：SIGKILL mission_node 後 Nav2 又開了 21.7 s）。正常 DONE（0）不關，bag 繼續錄。
"""
import math
import os
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from wildbot_team_ros._nav2_setup import depth_obstacles_enabled
from wildbot_team_ros._sim_setup import sim_bridge_overrides

_ROBOTS = ("sim", "real")
# D13：每次測試都錄的 topic
_RECORD_TOPICS = [
    "/scan", "/base_controller/cmd_vel", "/base_controller/odom", "/joint_states", "/tf", "/tf_static",
    "/amcl_pose", "/imu/data", "/team/detections", "/team/detections_3d", "/team/target_points",
    "/team/target_cloud", "/team/mission_state", "/team/detector_mode", "/team/estop",
]


def perception_configs(robot: str) -> dict[str, str]:
    """DetectorNode、TargetLocalizerNode 各自的設定檔（config/ 底下的檔名），依 robot 選模擬或實車。"""
    suffix = "sim" if robot == "sim" else "field"
    return {"detector_node": f"detector_{suffix}.yaml", "target_localizer_node": f"target_localizer_{suffix}.yaml"}


def _flag(context, name: str) -> bool:
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ("true", "false"):
        raise RuntimeError(f"{name} 只能是 true 或 false，收到 {value!r}")
    return value == "true"


def _config(name: str):
    return [FindPackageShare("wildbot_team_ros"), "/config/", name]


def _imu_nodes(driver: bool):
    path = os.path.join(get_package_share_directory("wildbot_team_ros"), "config", "imu.yaml")
    with open(path, encoding="utf-8") as f:
        imu = yaml.safe_load(f)
    mount = imu["mount"]
    args = []
    for key in ("x", "y", "z", "yaw"):
        args += [f"--{key}", str(mount[key])]
    nodes = [Node(
        package="tf2_ros", executable="static_transform_publisher", name="imu_static_tf", output="screen",
        arguments=[*args, "--frame-id", "base_link", "--child-frame-id", imu["driver"]["frame_id"]],
    )]
    if driver:
        nodes.append(Node(
            package="wit_ros2_imu", executable="wit_ros2_imu", name="wit_ros2_imu",
            output="screen", parameters=[imu["driver"]],
        ))
    return nodes


def _camera_tf_node():
    """base_link→camera_link 靜態 TF（實車；config/camera_tf.yaml）。上游驅動只發相機內部的 frame。"""
    path = os.path.join(get_package_share_directory("wildbot_team_ros"), "config", "camera_tf.yaml")
    with open(path, encoding="utf-8") as f:
        mount = yaml.safe_load(f)["mount"]
    args = []
    for key in ("x", "y", "z"):
        args += [f"--{key}", str(mount[key])]
    args += ["--pitch", str(math.radians(mount["pitch_deg"]))]
    return Node(
        package="tf2_ros", executable="static_transform_publisher", name="camera_static_tf", output="screen",
        arguments=[*args, "--frame-id", "base_link", "--child-frame-id", "camera_link"],
    )


def _setup(context, *_args, **_kwargs):
    robot = LaunchConfiguration("robot").perform(context)
    sim_odom = LaunchConfiguration("sim_odom").perform(context)
    if robot not in _ROBOTS:
        raise RuntimeError(f"robot 要是 {_ROBOTS} 之一，收到 {robot!r}")
    bridge_overrides = sim_bridge_overrides(sim_odom, LaunchConfiguration("sim_odom_noise").perform(context))

    actions = []
    use_ekf = robot == "real" or sim_odom == "commanded"
    if robot == "sim":
        actions.append(Node(
            package="wildbot_team_ros", executable="unity_bridge_node", name="unity_bridge_node",
            output="screen",
            parameters=[LaunchConfiguration("bridge_params_file").perform(context) or _config("unity_bridge_sim.yaml"),
                        bridge_overrides],
        ))
    if use_ekf:
        actions.append(Node(
            package="robot_localization", executable="ekf_node", name="ekf_filter_node",
            output="screen", parameters=[_config("ekf.yaml")],
        ))
    if robot == "real":
        actions.extend(_imu_nodes(_flag(context, "imu_driver")))
        if _flag(context, "camera_tf"):
            actions.append(_camera_tf_node())
    # 實車要先有地圖與感測器（E07），預設起 Nav2 沒有 map:= 會讓整個啟動檔失敗
    nav2 = LaunchConfiguration("nav2").perform(context).lower() or ("true" if robot == "sim" else "false")
    if nav2 not in ("true", "false"):
        raise RuntimeError(f"nav2 只能是 true 或 false，收到 {nav2!r}")
    if nav2 == "true":
        depth = depth_obstacles_enabled(LaunchConfiguration("depth_obstacles").perform(context), robot,
                                        LaunchConfiguration("mission_profile").perform(context))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource([FindPackageShare("wildbot_team_ros"), "/launch/navigation.launch.py"]),
            launch_arguments={
                "robot": robot, "map": LaunchConfiguration("map"),
                "depth_obstacles": "true" if depth else "false",
                "depth_image_topic": LaunchConfiguration("depth_image_topic"),
            }.items(),
        ))
    for executable, config in perception_configs(robot).items():
        if _flag(context, "perception"):
            actions.append(Node(package="wildbot_team_ros", executable=executable, name=executable, output="screen",
                                parameters=[_config(config)]))
    profile = LaunchConfiguration("mission_profile").perform(context)
    if _flag(context, "record"):
        bag = f"bags/{profile}_{time.strftime('%Y%m%d_%H%M%S')}"
        qos = os.path.join(get_package_share_directory("wildbot_team_ros"), "config", "bag_qos_overrides.yaml")
        actions.append(ExecuteProcess(
            cmd=["ros2", "bag", "record", "-o", bag, "--qos-profile-overrides-path", qos, *_RECORD_TOPICS],
            output="screen"))
    if _flag(context, "mission"):
        waypoints = LaunchConfiguration("waypoints").perform(context) or (
            "configs/waypoints_sim_task2_3.yaml" if robot == "sim" else "configs/waypoints_field.yaml")
        mission = Node(
            package="wildbot_team_ros", executable="mission_node", name="mission_node", output="screen",
            parameters=[_config("mission.yaml"),
                        *([_config("mission_field.yaml")] if robot == "real" else []),
                        {"robot": robot, "mission_profile": profile, "waypoints_path": waypoints,
                         "start_pose": LaunchConfiguration("start_pose").perform(context)}],
        )
        actions.append(mission)
        actions.append(RegisterEventHandler(OnProcessExit(target_action=mission, on_exit=_on_mission_exit)))
    return actions


def _on_mission_exit(event, _context) -> list:
    """MissionNode 非 0 結束 → 關掉整個 launch（Nav2、橋接節點一起停）；0（DONE）→ 不動。"""
    if event.returncode == 0:
        return []
    return [Shutdown(reason=f"mission_node 結束碼 {event.returncode}：關閉整個 launch，避免 Nav2 繼續開車")]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="sim", description="sim｜real"),
        DeclareLaunchArgument("mission_profile", default_value="sim_task2",
                              description="sim_task1–3｜field_task1–3"),
        DeclareLaunchArgument("sim_odom", default_value="imu_heading",
                              description="只在 robot:=sim 有用：imu_heading（預設，D18）｜physics｜commanded（S15 EKF 演練）"),
        DeclareLaunchArgument("sim_odom_noise", default_value="false",
                              description="true｜false：只在 robot:=sim sim_odom:=imu_heading 有用；"
                                          "里程加雜訊（S18），正式試跑與錄影要開"),
        DeclareLaunchArgument("bridge_params_file", default_value="", description="空字串：config/unity_bridge_sim.yaml"),
        DeclareLaunchArgument("nav2", default_value="",
                              description="true｜false；空字串：sim 啟動 Nav2，real 不啟動"),
        DeclareLaunchArgument("map", default_value="", description="雷射地圖 yaml（見 navigation.launch.py）"),
        DeclareLaunchArgument("depth_obstacles", default_value="",
                              description="true｜false；空字串：只有 robot:=sim 的 sim_task1 開深度障礙層"),
        DeclareLaunchArgument("depth_image_topic", default_value="/camera/depth/image_raw",
                              description="對齊深度圖 topic；實車的名稱待 E01 確認"),
        DeclareLaunchArgument("imu_driver", default_value="true",
                              description="true｜false：robot:=real 時啟動 wit_ros2_imu"),
        DeclareLaunchArgument("camera_tf", default_value="true",
                              description="true｜false：robot:=real 時發布 base_link→camera_link（config/camera_tf.yaml）"),
        DeclareLaunchArgument("mission", default_value="true", description="true｜false：啟動 MissionNode（M05）"),
        DeclareLaunchArgument("waypoints", default_value="",
                              description="航點檔（repo 相對或絕對路徑）；空字串依 robot 選預設"),
        DeclareLaunchArgument("start_pose", default_value="",
                              description="開機初始位姿 \"x,y,yaw_deg\"（map 座標）；空字串用航點檔的 home。起點不只一個時用"),
        DeclareLaunchArgument("perception", default_value="false",
                              description="true｜false：啟動 DetectorNode、TargetLocalizerNode（A）"),
        DeclareLaunchArgument("record", default_value="true", description="true｜false：錄 rosbag2（D13）"),
        OpaqueFunction(function=_setup),
    ])
