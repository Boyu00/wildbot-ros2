"""建圖脫困、急停與 Ctrl+C（N01）。需要 ROS 2（容器）。

節點是真的；底盤、Nav2 與規劃器是假的。障礙是實車第二趟卡死當下實錄的雷射點與局部 costmap 致命格
（tests/data/n01_run2_stuck_points.json），車照節點送的速度移動，所以量得到有沒有真的離開、有沒有撞到。
"""
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav2_msgs.action import BackUp, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

import common
from common.types import Pose2D
from wildbot_team_ros.coverage_patrol_node import CoveragePatrolNode
from wildbot_team_ros.explore_goal_proxy_node import ExploreGoalProxyNode

REPO = Path(common.__file__).resolve().parents[1]
GEOMETRY = REPO / "ros2" / "wildbot_team_ros" / "config" / "robot_geometry.yaml"
DATA = json.loads((REPO / "tests" / "data" / "n01_run2_stuck_points.json").read_text(encoding="utf-8"))
LASER, COSTMAP, TRAIL = (np.array(DATA[k]) for k in ("laser", "costmap", "trail"))
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FRONT, REAR, HALF = 0.3475, 0.203, 0.173
RADIUS = math.hypot(FRONT, HALF)


def tf(parent, child, x=0.0, y=0.0, yaw=0.0, stamp=None):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    if stamp is not None:
        t.header.stamp = stamp
    t.transform.translation.x, t.transform.translation.y = float(x), float(y)
    t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return t


class World(Node):
    """假底盤＋假 Nav2。laser、costmap 是 odom 座標的點；costmap 每 0.5 s 發一張（與 Nav2 設定相同）。"""

    def __init__(self, laser, costmap):
        super().__init__("escape_world")
        self.laser, self.costmap = np.asarray(laser, float), np.asarray(costmap, float)
        self.pose = [0.0, 0.0, 0.0]
        self.commands, self.hit = [], False
        self.goals, self.cancelled, self.backups, self.spins, self.spin_cancelled = [], 0, 0, [], 0
        self.mode = "fail"
        self.closing = False         # 測試收尾：假 action 不要等到逾時
        self._cmd, self._cmd_at = (0.0, 0.0), 0.0
        group = ReentrantCallbackGroup()
        self.create_subscription(TwistStamped, "/base_controller/cmd_vel", self._on_cmd, 10)
        self._scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self._cost_pub = self.create_publisher(OccupancyGrid, "/local_costmap/costmap", LATCHED)
        self.estop = self.create_publisher(Bool, "/team/estop", 10)
        self._static = StaticTransformBroadcaster(self)
        self._static.sendTransform([tf("map", "odom"), tf("base_rotation_center", "lidar")])
        self._tf = TransformBroadcaster(self)
        self.create_timer(0.02, self._tick)
        self.create_timer(0.1, self._scan)
        self.create_timer(0.5, self._cost)
        self._servers = [
            ActionServer(self, NavigateToPose, "navigate_to_pose", self._navigate, callback_group=group,
                         cancel_callback=lambda _: CancelResponse.ACCEPT),
            ActionServer(self, BackUp, "backup", self._backup, callback_group=group),
            ActionServer(self, Spin, "spin", self._spin, callback_group=group,
                         cancel_callback=lambda _: CancelResponse.ACCEPT)]

    def _on_cmd(self, m):
        self._cmd, self._cmd_at = (m.twist.linear.x, m.twist.angular.z), time.monotonic()
        self.commands.append(self._cmd)

    def local(self, points):
        x, y, a = self.pose
        c, s = math.cos(a), math.sin(a)
        return (points - (x, y)) @ np.array([[c, -s], [s, c]])

    def room(self):
        return float(np.hypot(*self.local(np.vstack([self.laser, self.costmap])).T).min())

    def _tick(self):
        v, w = self._cmd if time.monotonic() - self._cmd_at < 0.5 else (0.0, 0.0)     # 同實車 cmd_vel_timeout
        self.pose[2] += w * 0.02
        self.pose[0] += v * math.cos(self.pose[2]) * 0.02
        self.pose[1] += v * math.sin(self.pose[2]) * 0.02
        x, y = self.local(np.vstack([self.laser, self.costmap])).T
        self.hit |= bool(((x > -REAR) & (x < FRONT) & (np.abs(y) < HALF)).any())
        self._tf.sendTransform(tf("odom", "base_rotation_center", *self.pose, stamp=self.get_clock().now().to_msg()))

    def _scan(self):
        m = LaserScan()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), "lidar"
        n = 450
        m.angle_min, m.angle_increment, m.range_min, m.range_max = -math.pi, math.tau / n, 0.05, 20.0
        ranges = np.full(n, math.inf)
        x, y = self.local(self.laser).T
        for r, a in zip(np.hypot(x, y), np.arctan2(y, x)):
            i = round((a + math.pi) / m.angle_increment) % n
            ranges[i] = min(ranges[i], r)
        m.ranges = ranges.tolist()
        self._scan_pub.publish(m)

    def _cost(self):
        m = OccupancyGrid()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), "odom"
        m.info.resolution, m.info.width, m.info.height = 0.05, 100, 100
        m.info.origin.position.x = m.info.origin.position.y = -2.5
        grid = np.zeros((100, 100), dtype=np.int8)
        ij = np.floor((self.costmap + 2.5) / 0.05).astype(int)
        ij = ij[((ij >= 0) & (ij < 100)).all(axis=1)]
        grid[ij[:, 1], ij[:, 0]] = 100
        m.data = grid.ravel().tolist()
        self._cost_pub.publish(m)

    def _until_cancel(self, gh, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not self.closing:
            if gh.is_cancel_requested:
                gh.canceled()
                return True
            time.sleep(0.02)
        return False

    def _navigate(self, gh):
        p = gh.request.pose.pose.position
        self.goals.append((round(p.x, 2), round(p.y, 2)))
        if self._until_cancel(gh, 0.2 if self.mode == "fail" else 30.0):
            self.cancelled += 1
            return NavigateToPose.Result()
        gh.abort()
        return NavigateToPose.Result(error_code=104)

    def _backup(self, gh):
        self.backups += 1
        gh.abort()
        return BackUp.Result()

    def _spin(self, gh):
        self.spins.append(gh.request.target_yaw)
        if self._until_cancel(gh, 30.0):
            self.spin_cancelled += 1
        else:
            gh.succeed()
        return Spin.Result()


PROXY_ARGS = ["--ros-args", "-p", f"geometry_file:={GEOMETRY}", "-p", "precheck_enabled:=false",
              "-p", "fallback_wait_s:=0.2", "-p", "home_radius_m:=0.05"]


@pytest.fixture
def ros():
    made = []

    def start(args, world, *factories):
        rclpy.init(args=args)
        nodes = [f() for f in factories]
        world = world()
        executor = MultiThreadedExecutor(num_threads=8)
        for n in (world, *nodes):
            executor.add_node(n)
        threading.Thread(target=executor.spin, daemon=True).start()
        made.append((executor, [world, *nodes]))
        time.sleep(1.2)
        return (world, *nodes)
    yield start
    for executor, nodes in made:
        nodes[0].closing = True
        time.sleep(0.1)
        executor.shutdown(timeout_sec=2.0)
        for n in nodes:
            n.destroy_node()
    rclpy.try_shutdown()


def wait_until(condition, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.02)
    return False


def send(world, x, y, server="patrol_navigate_to_pose"):
    client = ActionClient(world, NavigateToPose, server)
    assert client.wait_for_server(timeout_sec=5.0)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
    goal.pose.pose.orientation.w = 1.0
    accepted = client.send_goal_async(goal)
    assert wait_until(accepted.done, 5.0)
    return accepted.result().get_result_async()


def recorded_world():
    return World(LASER, COSTMAP)


def give_trail(proxy):
    """實車開進來的軌跡（實錄）；由舊到新餵給節點自己的紀錄器。"""
    proxy._trail._trail = [(float(x), float(y), 0.0) for x, y in TRAIL[::-1]]


def test_recorded_stuck_pose_is_escaped_without_touching_anything(ros):
    world, proxy = ros(PROXY_ARGS, recorded_world, ExploreGoalProxyNode)
    give_trail(proxy)
    assert world.room() < RADIUS
    result = send(world, 2.0, 0.0)
    assert wait_until(result.done, 45.0)
    assert result.result().status == GoalStatus.STATUS_ABORTED      # 目標仍算失敗，交給上層換下一個
    assert world.room() >= RADIUS, f"還是轉不開：{world.room():.3f}"
    assert not world.hit
    assert world.backups == 0
    assert world.commands[-1] == (0.0, 0.0)


def test_failed_home_goal_also_escapes(ros):
    world, proxy = ros(PROXY_ARGS, recorded_world, ExploreGoalProxyNode)
    give_trail(proxy)
    proxy._home = (2.0, 0.0)
    result = send(world, 2.0, 0.0)
    assert wait_until(result.done, 45.0)
    assert world.room() >= RADIUS and not world.hit


def test_car_with_room_to_rotate_does_not_escape(ros):
    """負對照：四周 0.6 m 內沒東西，目標失敗也不該自己亂走（只用原本的備案）。"""
    a = np.linspace(-math.pi, math.pi, 200)
    ring = np.c_[0.6 * np.cos(a), 0.6 * np.sin(a)]
    world, proxy = ros(PROXY_ARGS, lambda: World(ring, ring), ExploreGoalProxyNode)
    result = send(world, 2.0, 0.0)
    assert wait_until(result.done, 10.0)
    assert all(c == (0.0, 0.0) for c in world.commands)
    assert world.backups == 1


def test_estop_cancels_nav2_goal_and_holds_new_goals_until_released(ros):
    world, proxy = ros(PROXY_ARGS, recorded_world, ExploreGoalProxyNode)
    world.mode = "drive"
    send(world, 2.0, 0.0)
    assert wait_until(lambda: len(world.goals) == 1, 5.0)
    world.estop.publish(Bool(data=True))
    assert wait_until(lambda: world.cancelled == 1, 1.0), "急停後 Nav2 目標沒有被取消"
    assert wait_until(lambda: (0.0, 0.0) in world.commands, 1.0)
    send(world, 1.0, 1.0)
    time.sleep(1.0)
    assert len(world.goals) == 1, "急停中還送新目標"
    world.estop.publish(Bool(data=False))
    assert wait_until(lambda: len(world.goals) == 2, 3.0), "解除急停後沒有繼續"


def test_estop_stops_escape_in_progress(ros):
    world, proxy = ros(PROXY_ARGS, recorded_world, ExploreGoalProxyNode)
    give_trail(proxy)
    send(world, 2.0, 0.0)
    assert wait_until(lambda: any(c != (0.0, 0.0) for c in world.commands), 5.0)
    world.estop.publish(Bool(data=True))
    assert wait_until(lambda: world.commands[-1] == (0.0, 0.0), 1.0)
    time.sleep(0.3)
    at, count = list(world.pose), len([c for c in world.commands if c != (0.0, 0.0)])
    time.sleep(1.0)
    assert world.pose == at
    assert len([c for c in world.commands if c != (0.0, 0.0)]) == count


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_signal_during_escape_sends_zero_and_exits_cleanly(ros, sig):
    (world,) = ros([], recorded_world)
    log = subprocess.Popen(
        [sys.executable, "-m", "wildbot_team_ros.explore_goal_proxy_node", *PROXY_ARGS],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env={**os.environ})
    try:
        time.sleep(3.0)
        # 這個行程沒有實錄軌跡，用「倒退就出得去」的場景：左右各一個點，車後是空的
        side = np.array([[0.15, 0.24], [0.15, -0.24]])
        world.laser = world.costmap = side
        time.sleep(1.2)
        send(world, 2.0, 0.0)
        assert wait_until(lambda: world.commands and world.commands[-1] != (0.0, 0.0), 8.0), "沒有開始脫困"
        time.sleep(0.4)
        log.send_signal(sig)
        out, _ = log.communicate(timeout=8.0)
    finally:
        if log.poll() is None:
            log.kill()
    time.sleep(0.3)
    assert world.commands[-1] == (0.0, 0.0), f"最後一個指令 {world.commands[-1]}\n{out}"
    assert "Traceback" not in out, out
    assert log.returncode == 0, out


PATROL_ARGS = ["--ros-args", "-p", "goal_action:=patrol_navigate_to_pose", "-p", "robot:=real",
               "-p", f"geometry_file:={GEOMETRY}"]


def patrol_world(points):
    return lambda: World(np.asarray(points, float), np.asarray(points, float))


def test_patrol_looks_the_free_way_round(ros):
    world, node = ros(PATROL_ARGS, patrol_world([[0.25, 0.25]]), CoveragePatrolNode)   # 左前角錐
    node._update_pose()
    node._look(1.75)
    assert wait_until(lambda: world.spins, 3.0)
    assert world.spins[0] == pytest.approx(1.75 - math.tau, abs=0.02)


def test_patrol_skips_look_when_boxed(ros):
    world, node = ros(PATROL_ARGS, patrol_world([[0.25, 0.25], [0.18, -0.31]]), CoveragePatrolNode)
    node._update_pose()
    node._look(1.75)
    time.sleep(0.5)
    assert world.spins == [] and not node._looking


def test_patrol_estop_cancels_spin_behind_proxy(ros):
    world, node = ros(PATROL_ARGS, patrol_world([[2.0, 0.0]]), CoveragePatrolNode)
    node._update_pose()
    node._look(1.75)
    assert wait_until(lambda: world.spins, 3.0)
    world.estop.publish(Bool(data=True))
    assert wait_until(lambda: world.spin_cancelled == 1, 2.0), "急停後還在轉"


def test_patrol_stuck_detection_ignores_recovery_time_behind_proxy(ros):
    world, node = ros(PATROL_ARGS, patrol_world([[2.0, 0.0]]), CoveragePatrolNode)
    node._update_pose()
    node._sent_pose = node._pose
    node._sent_at = node._now() - 40.0          # 代理恢復完才回報，早就超過 5 s
    assert node._car_stuck()
    node._sent_pose = Pose2D(node._pose.x - 0.5, node._pose.y, 0.0)
    assert not node._car_stuck()
