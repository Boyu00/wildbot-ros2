"""coverage_patrol_node 的脫困倒車（S22）。需要 ROS 2（容器）；雷射、TF 是合成資料，不是 Unity。"""
import math
import time

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from common.types import Pose2D
from wildbot_team_ros.coverage_patrol_node import CoveragePatrolNode


def transform(parent, child, x=0.0, stamp=None):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    if stamp is not None:
        t.header.stamp = stamp
    t.transform.translation.x = x
    t.transform.rotation.w = 1.0
    return t


def opening_wall_scan(stamp):
    """左側一道往車尾方向遠離的牆（y = 0.17 - tan15° x），倒退會離牆變遠。"""
    scan = LaserScan()
    scan.header.frame_id, scan.header.stamp = "laser", stamp
    n = 360
    scan.angle_min, scan.angle_increment = -math.pi, math.tau / n
    scan.angle_max = scan.angle_min + (n - 1) * scan.angle_increment
    scan.range_min, scan.range_max = 0.05, 5.0
    ranges = []
    for i in range(n):
        a = scan.angle_min + i * scan.angle_increment
        denom = math.sin(a) + math.tan(math.radians(15)) * math.cos(a)
        r = 0.17 / denom if denom > 1e-6 else float("inf")
        ranges.append(r if r <= 1.0 else float("inf"))
    scan.ranges = ranges
    return scan


class World(Node):
    def __init__(self):
        super().__init__("escape_test_world")
        self.commands = []
        self.x = 0.0            # 車在 odom 的位置；收到倒車指令就往後移
        self.moves = True
        self.send_scan = True
        self.send_tf = True
        self.blind_rear = False
        self.slot = False       # 左右兩側都夾住，轉不開
        self.create_subscription(TwistStamped, "/base_controller/cmd_vel",
                                 lambda m: self.commands.append((m.twist.linear.x, m.twist.angular.z)), 10)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.estop_pub = self.create_publisher(Bool, "/team/estop", 10)
        self.static = StaticTransformBroadcaster(self)
        self.static.sendTransform([transform("map", "odom"), transform("base_rotation_center", "laser")])
        self.tf = TransformBroadcaster(self)
        self.create_timer(0.05, self.tick)

    def tick(self):
        stamp = self.get_clock().now().to_msg()
        if self.moves and self.commands:
            self.x += self.commands[-1][0] * 0.05
        if self.send_tf:
            self.tf.sendTransform(transform("odom", "base_rotation_center", self.x, stamp))
        if self.send_scan:
            scan = opening_wall_scan(stamp)
            if self.slot:
                scan.ranges = [0.23 / abs(math.sin(a)) if abs(math.sin(a)) > 0.23 else float("inf")
                               for a in (scan.angle_min + i * scan.angle_increment
                                         for i in range(len(scan.ranges)))]
            if self.blind_rear:
                ranges = list(scan.ranges)
                ranges[:10] = [float("nan")] * 10
                scan.ranges = ranges
            self.scan_pub.publish(scan)


class FakeHandle:
    def __init__(self):
        self.cancelled = 0

    def cancel_goal_async(self):
        self.cancelled += 1


@pytest.fixture
def make():
    created = []

    def _make(enabled: bool):
        rclpy.init(args=["--ros-args", "-p", f"escape_enabled:={str(enabled).lower()}"])
        node, world = CoveragePatrolNode(), World()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(world)
        created.extend([executor, node, world])

        def spin(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=0.02)

        def fail_goal(handle=True, unreachable=False):
            node._state, node._ready_at = "patrol", 0.0
            node._update_pose()
            node._sent_pose, node._sent_at = node._pose, node.get_clock().now().nanoseconds * 1e-9 - 30.0
            node._goal = Pose2D(2.0, 0.0, 0.0)
            node._handle = FakeHandle() if handle else None
            node._unreachable = unreachable
            node._finish(False)

        spin(1.0)
        return node, world, spin, fail_goal

    yield _make
    if created:
        created[1].destroy_node()
        created[2].destroy_node()
        rclpy.shutdown()


def test_enabled_reverses_then_sends_zero(make):
    node, world, spin, fail_goal = make(True)
    fail_goal()
    spin(5.0)
    assert min(v for v, _ in world.commands) == pytest.approx(-0.10)
    assert all(w == 0.0 for _, w in world.commands)
    assert world.commands[-1] == (0.0, 0.0)
    assert -0.40 < world.x < -0.25


def test_trapped_car_backs_out_along_its_trail(make):
    node, world, spin, fail_goal = make(True)
    world.slot = True
    for i in range(41):                     # 開進來：odom x 從 0 到 0.8
        world.x = 0.02 * i
        spin(0.15)
    fail_goal(unreachable=True)             # 夾住時規劃器回的是「到不了」
    spin(9.0)
    assert min(v for v, _ in world.commands) == pytest.approx(-0.10)
    assert world.commands[-1] == (0.0, 0.0)
    assert -0.05 < world.x < 0.2


def test_disabled_publishes_nothing(make):
    node, world, spin, fail_goal = make(False)
    fail_goal()
    spin(2.0)
    assert world.commands == []


def test_stale_scan_publishes_nothing(make):
    node, world, spin, fail_goal = make(True)
    world.send_scan = False
    spin(1.0)
    fail_goal()
    spin(1.0)
    assert world.commands == []


def test_estop_stops_reverse(make):
    node, world, spin, fail_goal = make(True)
    world.moves = False
    fail_goal()
    spin(0.5)
    assert world.commands and world.commands[-1][0] < 0
    world.estop_pub.publish(Bool(data=True))
    spin(0.5)
    count = len(world.commands)
    assert world.commands[-1] == (0.0, 0.0)
    spin(0.5)
    assert len(world.commands) == count


@pytest.mark.parametrize("kwargs", [{"unreachable": True}, {"handle": False}])
def test_planner_failures_do_not_reverse(make, kwargs):
    node, world, spin, fail_goal = make(True)
    fail_goal(**kwargs)
    spin(1.0)
    assert world.commands == []


def test_stale_odom_tf_publishes_nothing(make):
    node, world, spin, fail_goal = make(True)
    world.send_tf = False
    spin(1.0)
    fail_goal()
    spin(1.0)
    assert world.commands == []


def test_unknown_rays_behind_publish_nothing(make):
    node, world, spin, fail_goal = make(True)
    world.blind_rear = True
    spin(0.5)
    fail_goal()
    spin(1.0)
    assert world.commands == []


def test_estop_cancels_goal_and_holds_patrol(make):
    node, world, spin, fail_goal = make(True)
    handle = FakeHandle()
    node._goal, node._handle = Pose2D(2.0, 0.0, 0.0), handle
    world.estop_pub.publish(Bool(data=True))
    spin(0.5)
    assert handle.cancelled == 1
    node._finish(False)
    node._state, node._ready_at = "returning", 0.0
    spin(1.0)
    assert node._goal is None and world.commands == []
