"""備援建圖：slam_toolbox＋深度管線（人用鍵盤開車），不跑 Nav2、explore_lite、巡邏。

自動建圖（mapping.launch.py）卡住或失敗時用。機器人層（bringup.launch.py robot:=real）要先在跑，
提供 /scan 與 odom→base_link；開車用 tools/teleop_keyboard.py，不要與 Nav2、MissionNode 同時開（D05）。
slam_toolbox 與 scan_resample 的設定和 mapping.launch.py 相同（config/slam_toolbox.yaml，含 D38 的轉角門檻），
所以兩種方式建出的地圖參數一致。
深度管線與 mapping.launch.py 實車相同（D17、D47）：depth_cloud_node → self_filter_node（含轉動閘門
_REAL_ROTATION_GATE）→ depth_memory_node（門檻取自 nav2_params.yaml，_depth_memory_filter），發布 /team/nav_map；
數值直接讀 mapping.launch.py，不在這裡另寫。depth_obstacles:=false 才關。

用法：
  ros2 launch wildbot_team_ros teleop_mapping.launch.py            # 錄 bag 到 bags/teleop_mapping_*
  ros2 launch wildbot_team_ros teleop_mapping.launch.py record:=false
建完圖後另開終端機：tools/save_map.sh <名稱>（存雷射地圖、_nav 規劃用地圖與 posegraph；
 沒錄 keyframes，不會產生 _landmarks，門前點等地標要另外標。depth_obstacles:=false 時才加 --no-nav。）
"""
import importlib.util
import os
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

_BAG_TOPICS = ["/scan", "/tf", "/tf_static", "/imu/data", "/base_controller/odom", "/base_controller/cmd_vel",
               "/odometry/filtered", "/map", "/diagnostics", "/rosout", "/joint_states",
               # 深度（同 mapping.launch.py：不錄點雲，原始深度圖＋內參＋TF 可重建）
               "/team/nav_map", "/team/depth_memory", "/team/depth_memory_grid",
               "/camera/depth/camera_info", "/camera/color/camera_info",
               "/camera/depth/image_raw/compressedDepth", "/camera/color/image_raw/compressed"]


def _mapping_launch():
    """同資料夾的 mapping.launch.py（安裝後也在同一個 share/…/launch），讀它的實車深度設定。"""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mapping.launch.py")
    spec = importlib.util.spec_from_file_location("wildbot_mapping_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _depth_nodes(context, *args, **kwargs):
    if LaunchConfiguration("depth_obstacles").perform(context).lower() != "true":
        return []
    mapping = _mapping_launch()
    pkg = FindPackageShare("wildbot_team_ros")
    memory_filter = mapping._depth_memory_filter(LaunchConfiguration("nav2_params_file").perform(context))
    # self_filter_node 的車體框在 base_rotation_center（mapping.launch.py 的 rotation_center_tf 發布；bringup 沒有）
    g = mapping.load_geometry(LaunchConfiguration("geometry_file").perform(context), "real")
    return [
        Node(package="tf2_ros", executable="static_transform_publisher", name="rotation_center_tf",
             arguments=["--x", str(g["rotation_center_x_m"]), "--y", str(g["rotation_center_y_m"]), "--z", "0",
                        "--frame-id", "base_link", "--child-frame-id", mapping.ROTATION_FRAME]),
        Node(package="depth_image_proc", executable="point_cloud_xyz_node", name="depth_cloud_node", output="screen",
             parameters=[{"use_sim_time": False}],
             remappings=[("image_rect", LaunchConfiguration("depth_image_topic")), ("points", "/team/depth_cloud_raw")]),
        Node(package="wildbot_team_ros", executable="self_filter_node", name="self_filter_node", output="screen",
             parameters=[PathJoinSubstitution([pkg, "config", "self_filter.yaml"]),
                         {"use_sim_time": False, **mapping._REAL_ROTATION_GATE}]),
        Node(package="wildbot_team_ros", executable="depth_memory_node", name="depth_memory_node", output="screen",
             parameters=[memory_filter, {"use_sim_time": False, "clear_min_misses": 0}]),   # D43 清除維持預設關
    ]


def generate_launch_description() -> LaunchDescription:
    pkg = FindPackageShare("wildbot_team_ros")
    args = [
        DeclareLaunchArgument("slam_params_file",
                              default_value=PathJoinSubstitution([pkg, "config", "slam_toolbox.yaml"])),
        DeclareLaunchArgument("record", default_value="true", description="錄 rosbag2（決策 D13）"),
        DeclareLaunchArgument("depth_obstacles", default_value="true", description="深度管線與 /team/nav_map（D17）"),
        DeclareLaunchArgument("depth_image_topic", default_value="/camera/depth/image_raw"),
        DeclareLaunchArgument("geometry_file", default_value=PathJoinSubstitution([pkg, "config", "robot_geometry.yaml"])),
        DeclareLaunchArgument("nav2_params_file",
                              default_value=PathJoinSubstitution([pkg, "config", "nav2_params.yaml"]),
                              description="只讀深度記憶的高度與距離門檻（與 mapping.launch.py 相同來源）"),
    ]
    resample = Node(package="wildbot_team_ros", executable="scan_resample_node", name="scan_resample_node",
                    output="screen", parameters=[{"use_sim_time": False}])
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("slam_toolbox"), "launch", "online_async_launch.py"])),
        launch_arguments={"slam_params_file": LaunchConfiguration("slam_params_file"),
                          "use_sim_time": "false", "autostart": "true"}.items(),
    )
    bag = ExecuteProcess(
        cmd=["ros2", "bag", "record", "-o",
             PathJoinSubstitution(["bags", "teleop_mapping_" + time.strftime("%Y%m%d_%H%M%S")]),
             *_BAG_TOPICS],
        output="screen", condition=IfCondition(LaunchConfiguration("record")),
    )
    return LaunchDescription([*args, resample, slam, OpaqueFunction(function=_depth_nodes), bag])
