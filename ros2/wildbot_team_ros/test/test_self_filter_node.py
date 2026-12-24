"""SelfFilterNode（D27）：爪子範圍的點不往下傳，其他點原樣保留；查不到 TF 就不發布。"""
import time

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster

from wildbot_team_ros.self_filter_node import SelfFilterNode

# cam 與車體座標軸平行，只平移 (0.10, 0, 0.25)
CLOUD = [(0.26, 0.0, -0.15), (0.35, 0.0, -0.15), (0.26, 0.20, -0.15), (float("nan"),) * 3]


@pytest.fixture
def run():
    created = []

    def _run(with_tf: bool):
        rclpy.init(args=["--ros-args", "-p", "min_x_m:=0.30", "-p", "max_x_m:=0.40",
                         "-p", "half_width_m:=0.10", "-p", "max_z_m:=0.14"])
        node, helper, got = SelfFilterNode(), Node("self_filter_helper"), []
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(helper)
        created.extend([node, helper])
        helper.create_subscription(PointCloud2, "/team/depth_cloud", got.append, qos_profile_sensor_data)
        pub = helper.create_publisher(PointCloud2, "/team/depth_cloud_raw", qos_profile_sensor_data)
        if with_tf:
            tf = TransformStamped()
            tf.header.frame_id, tf.child_frame_id = "base_rotation_center", "cam"
            tf.transform.translation.x, tf.transform.translation.z = 0.10, 0.25
            tf.transform.rotation.w = 1.0
            helper.broadcaster = StaticTransformBroadcaster(helper)
            helper.broadcaster.sendTransform(tf)
        end = time.monotonic() + 3.0
        while time.monotonic() < end and not got:
            pub.publish(point_cloud2.create_cloud_xyz32(Header(frame_id="cam"), CLOUD))
            executor.spin_once(timeout_sec=0.05)
        return got

    yield _run
    for node in created:
        node.destroy_node()
    rclpy.shutdown()


def test_claw_points_are_dropped(run):
    got = run(True)
    assert got and got[0].header.frame_id == "cam"
    points = point_cloud2.read_points_numpy(got[0], field_names=("x", "y", "z"))
    np.testing.assert_allclose(points, [CLOUD[1], CLOUD[2]], atol=1e-6)


def test_without_tf_nothing_is_published(run):
    assert run(False) == []
