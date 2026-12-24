"""CoverageFeed 的 ROS 測試（S23）：要 rclpy、tf2。

用假的 /map、costmap、camera_info 與靜態 TF 驗證：地圖到齊才給搜尋目標、相機視角與朝向有記進覆蓋範圍。
這不是任務驗收；Unity 中的搜尋要等 MissionNode 串接。

執行（repo 根目錄，已 source ROS）：
    PYTHONPATH=$PWD:$PWD/ros2/wildbot_team_ros python3 -m pytest ros2/wildbot_team_ros/test/test_coverage_feed.py -v
"""
import math
import sys
import time
from pathlib import Path

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from tf2_ros import StaticTransformBroadcaster

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO), str(REPO / "ros2" / "wildbot_team_ros")]
from common.coverage import CoveragePlanner, CoverageSearch, Grid  # noqa: E402
from common.types import Pose2D  # noqa: E402
from wildbot_team_ros.coverage_feed import CoverageFeed  # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
W, H, RES = 80, 60, 0.05          # 4 m × 3 m，寬高不同才抓得到轉置
OX, OY = -1.0, 0.5                 # 原點不在 (0, 0)
MID = OX + W * RES / 2             # 左右半邊的分界 x


def _planner() -> CoveragePlanner:
    return CoveragePlanner(1.2, 0.1, 0.2, 40, 4, view_min_m=0.3, driven_radius_m=0.15)


def _map_data() -> np.ndarray:
    data = np.zeros((H, W), dtype=np.int8)
    data[10:50, 40:42] = 100       # 一道牆
    return data


def _cost_data(blocked_left: bool) -> np.ndarray:
    data = np.zeros((H, W), dtype=np.int8)
    data[:, : W // 2] = 90 if blocked_left else 0
    data[:, W // 2 :] = 0 if blocked_left else 90
    return data


def _grid_msg(data: np.ndarray) -> OccupancyGrid:
    msg = OccupancyGrid()
    msg.header.frame_id = "map"
    msg.info.resolution, msg.info.width, msg.info.height = RES, W, H
    msg.info.origin.position.x, msg.info.origin.position.y = OX, OY
    msg.data = data.ravel().tolist()
    return msg


def _tf(child, xyz, quat_xyzw):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = "map", child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    (t.transform.rotation.x, t.transform.rotation.y,
     t.transform.rotation.z, t.transform.rotation.w) = quat_xyzw
    return t


def _spin_until(executor, condition, tick=lambda: None, timeout_s=5.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end and not condition():
        tick()
        executor.spin_once(timeout_sec=0.05)
    return condition()


@pytest.fixture
def rig():
    rclpy.init()
    node = rclpy.create_node("coverage_feed_test")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    planner = _planner()
    search = CoverageSearch(planner)
    feed = CoverageFeed(node, search, map_frame="map", base_frame="base_link",
                        camera_info_topic="/camera/depth/camera_info")
    try:
        yield node, executor, planner, search, feed
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


def test_feed_passes_maps_and_camera_view_to_search(rig):
    node, executor, planner, search, feed = rig
    pose = Pose2D(0.0, 2.0, 0.0)

    def goal():
        try:
            return search.next_goal(pose, lambda g: math.hypot(g.x - pose.x, g.y - pose.y))
        except RuntimeError:
            return None

    assert goal() is None                      # 負對照：什麼都還沒到
    node.create_publisher(OccupancyGrid, "/map", LATCHED).publish(_grid_msg(_map_data()))
    cost_pub = node.create_publisher(OccupancyGrid, "/global_costmap/costmap", LATCHED)
    cost_pub.publish(_grid_msg(_cost_data(blocked_left=True)))

    info = CameraInfo()
    info.header.frame_id = "optical"
    info.width, info.height = 64, 48
    info.k = [32.0, 0.0, 32.0, 0.0, 32.0, 24.0, 0.0, 0.0, 1.0]     # 水平視角 90°
    info_pub = node.create_publisher(CameraInfo, "/camera/depth/camera_info", qos_profile_sensor_data)
    # 光學座標 z 軸（鏡頭前方）對到 map 的 +x
    StaticTransformBroadcaster(node).sendTransform([
        _tf("base_link", (0.0, 2.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        _tf("optical", (0.0, 2.0, 0.3), (-0.5, 0.5, -0.5, 0.5)),
    ])
    empty = Grid(_map_data().astype(np.int16), RES, OX, OY)
    everything = planner.uncovered_m2(empty)

    def tick(camera_in_view):
        info_pub.publish(info)
        feed.update(camera_in_view=camera_in_view)

    # 相機被擋住時（例如夾著東西）：只記車走過的位置，不算看過
    _spin_until(executor, lambda: False, lambda: tick(False), timeout_s=1.0)
    assert not search.ready
    assert goal() is None

    assert _spin_until(executor, lambda: goal() is not None, lambda: tick(True))
    got_map, got_cost = search._maps           # feed 實際交給搜尋的兩張格網
    np.testing.assert_array_equal(got_map.data, _map_data())
    np.testing.assert_array_equal(got_cost.data, _cost_data(blocked_left=True))
    for grid in (got_map, got_cost):
        assert (grid.origin_x_m, grid.origin_y_m, grid.resolution_m) == pytest.approx((OX, OY, RES))
    assert planner.fov_rad == pytest.approx(math.pi / 2)
    assert everything - planner.uncovered_m2(empty) > 0.3
    expected = _planner()
    expected.fov_rad = math.pi / 2
    expected.add_visit(0.0, 2.0)
    expected.add_view(0.0, 2.0, 0.0)           # 朝向、原點或格網方向錯了面積就不會一樣
    assert planner.uncovered_m2(empty) == pytest.approx(expected.uncovered_m2(empty))
    assert goal().x > MID                      # 左半邊代價高

    cost_pub.publish(_grid_msg(_cost_data(blocked_left=False)))
    assert _spin_until(executor, lambda: goal() is not None and goal().x < MID)   # costmap 更新要吃到
