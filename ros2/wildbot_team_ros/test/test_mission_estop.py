"""MissionNode 的急停路徑（M06，2026-12-18 實車導航中 /team/estop 沒反應）。

1. 感測器資料很多時仍收得到 /team/estop（0.5 s 內）。
2. 背景 executor 被某個 callback 的例外弄死時，MissionNode 不能繼續跑（否則之後急停都收不到）：
   要停車並以例外結束。用一則只有夾爪名稱、沒有 position 的 /joint_states 觸發
   RosIO._on_joint_states 的 IndexError（真的會發生在 callback 裡的例外，不是 mock）。

需要 ROS 2（容器）與 nav2_simple_commander、control_msgs、vision_msgs；不需要 Nav2 伺服器、Unity 或實車。
感測器是另一個行程送的合成資料（深度圖、壓縮影像、雷射、camera_info、/tf），量級照實車
（深度 640×400 16UC1、30 Hz；/joint_states 90 Hz）。不送 /tf，所以 MissionNode 停在 INIT 等感測器；
INIT 時急停直接 DONE（D15），用 /team/mission_state 變成 DONE 的時間當作「收到急停」的時間。

實車的 CPU 比開發機慢，這裡用很多感測器行程把 CPU 吃滿來重現；在多核開發機上負載不夠時
「對照組」（全部擠在同一個 callback group）不一定會失敗，所以對照組只記錄、不當成通過條件。
"""
import multiprocessing as mp
import os
import threading
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from wildbot_team_ros.mission_node import REPO_ROOT, MissionNode

ESTOP_DEADLINE_S = 0.5          # E04／M06：0.5 s 內停車
LOAD_PROCESSES = int(os.environ.get("ESTOP_TEST_LOAD_PROCESSES", "3"))


def _sensor_load(stop, index):
    """另一個行程：照實車量級一直送感測器資料（不含 /tf）。"""
    import numpy as np
    import rclpy as r
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState, LaserScan

    r.init()
    node = r.create_node(f"estop_test_load_{index}")
    depth_pub = node.create_publisher(Image, "/camera/depth/image_raw", qos_profile_sensor_data)
    image_pub = node.create_publisher(CompressedImage, "/camera/color/image_raw/compressed", qos_profile_sensor_data)
    info_pub = node.create_publisher(CameraInfo, "/camera/color/camera_info", qos_profile_sensor_data)
    scan_pub = node.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
    joint_pub = node.create_publisher(JointState, "/joint_states", 10)
    joints = JointState(name=["arm_1_joint", "arm_2_joint", "gripper_joint"], position=[2.0, 2.0, 3.0])
    depth = Image(height=400, width=640, encoding="16UC1", step=1280)
    depth.data = np.zeros(400 * 1280, dtype=np.uint8).tobytes()
    image = CompressedImage(format="jpeg", data=bytes(40000))
    scan = LaserScan(angle_min=-3.14, angle_increment=0.0175, range_min=0.05, range_max=8.0, ranges=[1.0] * 360)
    period = 1.0 / 30.0
    next_t = time.monotonic()
    k = 0
    while not stop.is_set():
        stamp = node.get_clock().now().to_msg()
        for msg in (depth, image, info := CameraInfo(), scan):
            msg.header.stamp = stamp
        depth.header.frame_id = image.header.frame_id = info.header.frame_id = "camera"
        scan.header.frame_id = "laser"
        depth_pub.publish(depth)
        image_pub.publish(image)
        info_pub.publish(info)
        if k % 3 == 0:
            scan_pub.publish(scan)
        for _ in range(3):
            joints.header.stamp = stamp
            joint_pub.publish(joints)
        k += 1
        next_t += period
        time.sleep(max(0.0, next_t - time.monotonic()))
    node.destroy_node()
    r.shutdown()


class Operator(Node):
    """操作員：照 tools/e04_stop_check.py 連送 /team/estop，看 /team/mission_state。"""

    def __init__(self):
        super().__init__("estop_test_operator")
        self.states = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/team/mission_state",
                                 lambda m: self.states.append((time.monotonic(), m.data)), latched)
        self.estop_pub = self.create_publisher(Bool, "/team/estop", 10)
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.commands = []
        self.create_subscription(TwistStamped, "/base_controller/cmd_vel",
                                 lambda m: self.commands.append((time.monotonic(), m.twist.linear.x)), 50)


@pytest.fixture
def mission(request):
    load_processes = getattr(request, "param", LOAD_PROCESSES)
    rclpy.init(args=[
        "--ros-args",
        "--params-file", str(REPO_ROOT / "ros2/wildbot_team_ros/config/mission.yaml"),
        "-p", "robot:=sim", "-p", "mission_profile:=sim_task2",
        "-p", f"waypoints_path:={REPO_ROOT / 'configs/waypoints_sim_task2_3.yaml'}",
    ])
    ctx = mp.get_context("spawn")
    stop = ctx.Event()
    loads = [ctx.Process(target=_sensor_load, args=(stop, i), daemon=True) for i in range(load_processes)]
    for p in loads:
        p.start()
    node = MissionNode()
    node.result = None

    def run():
        try:
            node.result = node.run()
        except Exception as error:  # noqa: BLE001 — 測試要看到 run() 以例外結束
            node.result = error

    runner = threading.Thread(target=run, daemon=True)
    operator = Operator()
    executor = SingleThreadedExecutor()
    executor.add_node(operator)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    runner.start()
    yield node, operator
    stop.set()
    for p in loads:
        p.join(timeout=5.0)
    executor.shutdown(timeout_sec=1.0)
    operator.destroy_node()
    rclpy.shutdown()
    runner.join(timeout=3.0)
    node._node.destroy_node()


def _wait(predicate, timeout_s):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.01)
    return predicate()


def test_estop_received_under_sensor_load(mission):
    node, operator = mission
    assert _wait(lambda: operator.states and operator.states[-1][1] == "INIT", 10.0), "MissionNode 沒進 INIT"
    assert _wait(lambda: operator.estop_pub.get_subscription_count() > 0, 5.0), "MissionNode 沒訂閱 /team/estop"
    time.sleep(3.0)     # 讓感測器資料先塞滿，像實車導航中
    sent = time.monotonic()
    done_at = None
    while time.monotonic() - sent < 3.0:      # 和實車 run4 一樣：10 Hz 連送 3 s
        operator.estop_pub.publish(Bool(data=True))
        if operator.states[-1][1] == "DONE":
            done_at = operator.states[-1][0]
            break
        time.sleep(0.1)
    assert done_at is not None, f"連送 3 s 急停，MissionNode 沒反應（狀態 {operator.states[-1][1]}）"
    latency = done_at - sent
    print(f"急停到 DONE：{latency:.3f} s（感測器行程 {LOAD_PROCESSES} 個）")
    assert latency <= ESTOP_DEADLINE_S, f"急停到 DONE 花了 {latency:.3f} s，超過 {ESTOP_DEADLINE_S} s"


@pytest.mark.parametrize("mission", [0], indirect=True)
def test_dead_executor_stops_mission(mission):
    node, operator = mission
    assert _wait(lambda: operator.states and operator.states[-1][1] == "INIT", 10.0), "MissionNode 沒進 INIT"
    assert _wait(lambda: operator.joint_pub.get_subscription_count() > 0, 5.0)
    time.sleep(0.5)
    broken = time.monotonic()
    operator.joint_pub.publish(JointState(name=["gripper_joint"]))   # 沒有 position：callback 裡 IndexError
    ended = _wait(lambda: node.result is not None, 2.0)
    assert ended, "executor 死掉後 MissionNode 還在跑：之後的 /team/estop 都收不到"
    assert isinstance(node.result, RuntimeError), node.result
    assert "executor" in str(node.result)
    zeros = [t for t, v in operator.commands if t >= broken and v == 0.0]
    assert zeros, "結束時沒有送零速"
