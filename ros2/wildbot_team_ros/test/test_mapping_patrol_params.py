"""mapping.launch.py 給巡邏節點的參數（S22）。需要 ROS 2（容器）。"""
import importlib.util
from pathlib import Path

import yaml
from launch import LaunchContext
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

PACKAGE = Path(__file__).resolve().parents[1]


def patrol_node() -> Node:
    spec = importlib.util.spec_from_file_location("mapping_launch", PACKAGE / "launch" / "mapping.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return next(e for e in module.generate_launch_description().entities
                if isinstance(e, Node) and e.node_executable == "coverage_patrol_node")


def test_patrol_gets_the_same_geometry_file_as_nav2():
    # 脫困倒車用車體外框判斷有沒有貼牆；外框和 Nav2 不同時，Nav2 認定卡住的位置它會認定還有餘裕
    context = LaunchContext()
    context.launch_configurations.update(geometry_file="/tmp/other_geometry.yaml", robot="sim",
                                         use_sim_time="false", coverage_params_file="/tmp/coverage.yaml")
    params = {}
    for item in evaluate_parameters(context, patrol_node()._Node__parameters):
        if isinstance(item, dict):
            params.update(item)
    assert params["geometry_file"] == "/tmp/other_geometry.yaml"


def test_escape_is_on_by_default():
    doc = yaml.safe_load((PACKAGE / "config" / "coverage.yaml").read_text(encoding="utf-8"))
    assert doc["coverage_patrol_node"]["ros__parameters"]["escape_enabled"] is True
