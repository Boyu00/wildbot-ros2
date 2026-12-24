from glob import glob

from setuptools import find_packages, setup

package_name = "wildbot_team_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.xml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/maps", [f for f in glob("maps/*") if not f.endswith(".gitkeep")]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="wildbot_team",
    maintainer_email="wildbot-team@example.com",
    description="WildBot 期末專案的 ROS 2 節點",
    license="MIT",
    entry_points={
        "console_scripts": [
            "unity_bridge_node = wildbot_team_ros.unity_bridge_node:main",
            "coverage_patrol_node = wildbot_team_ros.coverage_patrol_node:main",
            "obstacle_padding_node = wildbot_team_ros.obstacle_padding_node:main",
            "explore_goal_proxy_node = wildbot_team_ros.explore_goal_proxy_node:main",
            "depth_memory_node = wildbot_team_ros.depth_memory_node:main",
            "self_filter_node = wildbot_team_ros.self_filter_node:main",
            "keyframe_recorder_node = wildbot_team_ros.keyframe_recorder_node:main",
            "gyro_bias_node = wildbot_team_ros.gyro_bias_node:main",
            "mission_node = wildbot_team_ros.mission_node:main",
            "scan_resample_node = wildbot_team_ros.scan_resample_node:main",
            "detector_node = wildbot_team_ros.detector_node:main",
            "target_localizer_node = wildbot_team_ros.target_localizer_node:main",
        ],
    },
)
