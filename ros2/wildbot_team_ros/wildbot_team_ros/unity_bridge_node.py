"""UnityBridgeNode：Unity 本機測試腳本（9090–9093 WebSocket）↔ 與實車相同的 ROS 2 介面（S01）。

只在 robot:=sim 啟動（決策 D10）。Unity 的四個腳本是 WebSocket 客戶端，每 3 s 重連；
本節點是伺服器，一個埠一次只接一個連線，新連線會取代舊的。

對外介面：
- 訂閱 /base_controller/cmd_vel（TwistStamped）→ 9090 /wheel_speed；S18 照實車控制器：
  速度夾到 configs/safety.yaml 的上限（D25），cmd_vel_timeout_s 沒有新指令就送零速
- S18：/scan 只保留 scan_angle_*_deg 範圍並加距離雜訊；sim_odom_noise 打開時 imu_heading 里程
  用帶雜訊的 IMU 轉角、位移乘上 odom_noise_distance_scale（錄影前帶雜訊的導航測試用）
- 9092 /student/lidar/scan → /scan（LaserScan）、/base_controller/odom、odom→base_link TF、
  /imu/data（S15，加雜訊與零偏）、base_link→imu_link 靜態 TF
- sim_odom（S15，決策 D03）：physics＝odom 取自 Unity 物理（被擋住就不增加），本節點發 odom→base_link；
  commanded＝odom 由送出的輪速指令開迴路推算（像實車），odom→base_link 交給 robot_localization EKF；
  imu_heading（D18，模擬建圖與任務的預設）＝同 physics，但航向改累加 IMU 轉角
- 9091 /student/camera/image → 壓縮彩色影像與 camera_info；S16 起同一則訊息另含對齊深度
  → 深度影像（16UC1，mm）與深度 camera_info（與彩色同解析度、同 frame、同時間戳）
- action /arm_controller/follow_joint_trajectory → 9093 /student/arm/control；/joint_states

Unity 掃描器位置欄位是真值，依決策 D12 不讀、不發布。
"""
from __future__ import annotations

import asyncio
import base64
import json
import math
import threading
import time
from pathlib import Path

import rclpy
import websockets
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, JointState, LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from wildbot_team_ros.unity_codec import (ArmSimMapping, CmdVelGate, CommandedOdometry,
                                          DepthNoiseModel, ImuHeadingOdometry, ImuNoiseModel,
                                          ScanNoiseModel, UnityCodec, _camera_optical_quaternion)

_LIDAR_TOPIC = "/student/lidar/scan"
_CAMERA_TOPIC = "/student/camera/image"
_ARM_CONTROL_TOPIC = "/student/arm/control"
_ARM_RESULT_TOPIC = "/student/arm/control_result"
_SIM_ODOM_MODES = ("physics", "commanded", "imu_heading")


def _repo_configs_dir() -> Path:
    # unity_bridge_node.py 在 <repo>/ros2/wildbot_team_ros/wildbot_team_ros/；
    # colcon --symlink-install 時 resolve() 會回到原始碼位置。
    return Path(__file__).resolve().parents[3] / "configs"


def _default_arm_mapping_path() -> Path:
    return _repo_configs_dir() / "arm_sim_mapping.yaml"



def _yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class _UnityPort:
    """一個 WebSocket 埠：保存目前的 Unity 連線，收到的訊息交給 on_message。"""

    def __init__(self, name: str, logger, on_message=None, on_connect=None) -> None:
        self.name = name
        self._logger = logger
        self._on_message = on_message
        self._on_connect = on_connect
        self._socket = None

    @property
    def connected(self) -> bool:
        return self._socket is not None

    async def handler(self, socket, *_args) -> None:
        old = self._socket
        self._socket = socket
        if old is not None:
            self._logger.warning(f"{self.name}：新的 Unity 連線取代舊連線")
            await old.close()
        else:
            self._logger.info(f"{self.name}：Unity 已連線")
        if self._on_connect is not None:
            self._on_connect()
        try:
            async for raw in socket:
                if self._on_message is None:
                    continue
                try:
                    message = json.loads(raw)
                except (TypeError, ValueError):
                    self._logger.warning(f"{self.name}：收到無法解析的訊息，略過")
                    continue
                if isinstance(message, dict):
                    self._on_message(message)
        except websockets.ConnectionClosed:
            pass
        finally:
            if self._socket is socket:
                self._socket = None
                self._logger.warning(f"{self.name}：Unity 連線中斷，等待 Unity 重連（每 3 s）")

    async def send(self, payload: dict) -> bool:
        socket = self._socket
        if socket is None:
            return False
        try:
            await socket.send(json.dumps(payload))
            return True
        except websockets.ConnectionClosed:
            return False


class UnityBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("unity_bridge_node")
        p = self._declare_parameters()
        self._p = p
        self._codec = UnityCodec(p["full_scale_linear_mps"], p["full_scale_angular_radps"],
                                 p["laser_x_m"])
        self._drive_ready = p["full_scale_linear_mps"] > 0.0 and p["full_scale_angular_radps"] != 0.0
        if not self._drive_ready:
            self.get_logger().error("輪速尚未標定（full_scale_* 為 0），不會送輪速；"
                                    "標定步驟見 config/unity_bridge_sim.yaml")
        self._gate_lock = threading.Lock()
        # S18：速度上限只讀 configs/safety.yaml（D14 單一來源）；讀不到就不送輪速，不自己猜數值。
        safety_path = Path(p["safety_config_path"]) if p["safety_config_path"] else _repo_configs_dir() / "safety.yaml"
        try:
            self._cmd_gate = CmdVelGate.from_safety_yaml(str(safety_path), p["cmd_vel_timeout_s"])
            self.get_logger().info(f"速度上限 {self._cmd_gate.max_linear_mps} m/s、"
                                   f"{self._cmd_gate.max_angular_radps} rad/s（{safety_path}）；"
                                   f"cmd_vel {p['cmd_vel_timeout_s']} s 沒更新就停車")
        except (OSError, ValueError, TypeError) as error:
            self._cmd_gate = None
            self._drive_ready = False
            self.get_logger().error(f"讀不到速度上限，不會送輪速：{safety_path}：{error}")

        if p["sim_odom"] not in _SIM_ODOM_MODES:
            raise ValueError(f"sim_odom 要是 {_SIM_ODOM_MODES} 之一，收到 {p['sim_odom']!r}")
        self._commanded_mode = p["sim_odom"] == "commanded"
        self._odom_noise = p["sim_odom_noise"]
        if self._odom_noise and p["sim_odom"] != "imu_heading":
            raise ValueError("sim_odom_noise 只支援 sim_odom:=imu_heading")
        self._imu_heading = (ImuHeadingOdometry((p["unity_root_to_base_x_m"], p["unity_root_to_base_y_m"]),
                                                p["odom_noise_distance_scale"] if self._odom_noise else 1.0)
                             if p["sim_odom"] == "imu_heading" else None)
        if self._odom_noise:
            self.get_logger().warning(f"sim_odom_noise 開啟：里程位移 ×{p['odom_noise_distance_scale']}、"
                                      "航向用帶雜訊與零偏的 IMU（S18）")
        scan_seed = p["scan_noise_seed"]
        self._scan_noise = ScanNoiseModel(math.radians(p["scan_angle_min_deg"]),
                                          math.radians(p["scan_angle_max_deg"]),
                                          p["scan_range_noise_std_m"],
                                          None if scan_seed < 0 else scan_seed)
        # commanded 時 odom→base_link 由 EKF 發布，同時只能有一個發布者（元件圖）。
        self._publish_odom_tf = p["publish_odom_tf"] and not self._commanded_mode
        if self._commanded_mode and p["publish_odom_tf"]:
            self.get_logger().info("sim_odom:=commanded：不發布 odom→base_link，交給 EKF")
        self._commanded = CommandedOdometry()
        self._commanded_lock = threading.Lock()
        # 兩次掃描之間的指令片段 [(linear, angular, 節點 monotonic 秒數)]，掃描到時再依 Unity 時間縮放後積分。
        self._commanded_segments: list[tuple[float, float, float]] = []
        self._commanded_segment_start = time.monotonic()
        self._imu_noise = ImuNoiseModel(
            p["imu_gyro_noise_std_radps"], p["imu_gyro_bias_std_radps"],
            p["imu_accel_noise_std_mps2"], p["imu_accel_bias_std_mps2"],
            seed=None if p["imu_seed"] < 0 else p["imu_seed"])
        self.get_logger().info(
            f"sim_odom:={p['sim_odom']}；IMU 零偏 gyro={self._imu_noise.gyro_bias_radps} rad/s、"
            f"accel={self._imu_noise.accel_bias_mps2} m/s²")
        self._imu_missing_warned = False

        self._arm_mapping = self._load_arm_mapping(p["arm_mapping_path"])
        self._joint_positions: list[float] | None = None
        self._arm_lock = threading.Lock()
        self._arm_busy = False
        self._arm_result_future: asyncio.Future | None = None
        # Unity 偏移的基準（target - 送出的偏移），第一次結果後快取，之後不一致就警告（見 from_unity_result 的限制）
        self._arm_base_deg: list[float] | None = None

        group = ReentrantCallbackGroup()
        self._scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self._odom_pub = self.create_publisher(Odometry, "/base_controller/odom", 10)
        self._image_pub = self.create_publisher(CompressedImage, p["camera_topic"],
                                                qos_profile_sensor_data)
        self._info_pub = self.create_publisher(CameraInfo, p["camera_info_topic"],
                                               qos_profile_sensor_data)
        self._depth_pub = self.create_publisher(Image, p["depth_topic"], qos_profile_sensor_data)
        self._depth_info_pub = self.create_publisher(CameraInfo, p["depth_info_topic"],
                                                     qos_profile_sensor_data)
        seed = p["depth_noise_seed"]
        self._depth_noise = DepthNoiseModel(p["depth_min_m"], p["depth_max_m"],
                                            p["depth_noise_coeff_per_m"],
                                            None if seed < 0 else seed)
        self._depth_missing = False  # 只在有→無、無→有時各記一次
        self._joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        # 與 wit_ros2_imu 相同用預設（reliable）QoS；EKF 以 SensorDataQoS 訂閱，兩者相容。
        self._imu_pub = self.create_publisher(Imu, "/imu/data", 10)
        self._tf = TransformBroadcaster(self)
        self._static_tf = StaticTransformBroadcaster(self)
        self._publish_static_tfs()

        # S18：實車 base_controller 的 cmd_vel 訂閱端是 BEST_EFFORT（E01），模擬照做，
        # 否則 BEST_EFFORT 的發布者在模擬連得上、在實車連不上（或反過來）的差異會被藏住。
        self.create_subscription(TwistStamped, "/base_controller/cmd_vel", self._on_cmd_vel,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
                                 callback_group=group)
        self.create_timer(1.0 / p["cmd_vel_check_rate_hz"], self._check_cmd_vel_timeout,
                          callback_group=group)
        self._arm_action = ActionServer(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory",
            execute_callback=self._execute_arm_goal, goal_callback=self._on_arm_goal,
            # Unity 端無法中途取消手臂指令，所以拒絕取消（模擬限制）。
            cancel_callback=lambda _goal: CancelResponse.REJECT, callback_group=group)
        self.create_timer(1.0 / p["joint_states_rate_hz"], self._publish_joint_states,
                          callback_group=group)
        if p["camera_vertical_fov_deg"] <= 0.0:
            self.get_logger().warning("camera_vertical_fov_deg 未設定，不發布 camera_info")

        self._last_odom: tuple[float, tuple[float, float, float]] | None = None
        self._scan_reply: asyncio.Future | None = None
        self._camera_reply: asyncio.Future | None = None

        self._wheel = _UnityPort("9090 輪速", self.get_logger())
        self._camera = _UnityPort("9091 相機", self.get_logger(), self._on_camera_message)
        self._lidar = _UnityPort("9092 LiDAR", self.get_logger(), self._on_lidar_message,
                                 self._on_lidar_connect)
        self._lidar_connected_at = time.monotonic()
        self._arm = _UnityPort("9093 手臂", self.get_logger(), self._on_arm_message,
                               self._on_arm_connect)

        self._loop = asyncio.new_event_loop()
        self._loop_thread = threading.Thread(target=self._run_loop, daemon=True)
        self._loop_thread.start()

    # ---------- 參數 ----------

    def _declare_parameters(self) -> dict:
        defaults = {
            "host": "0.0.0.0", "wheel_port": 9090, "camera_port": 9091,
            "lidar_port": 9092, "arm_port": 9093,
            "full_scale_linear_mps": 0.0, "full_scale_angular_radps": 0.0,
            "scan_rate_hz": 10.0, "camera_rate_hz": 5.0, "request_timeout_s": 1.0,
            "odom_frame": "odom", "base_frame": "base_link", "laser_frame": "laser",
            "laser_x_m": 0.0, "laser_z_m": 0.29, "publish_odom_tf": True,
            "camera_frame": "camera_color_optical_frame",
            "camera_topic": "/camera/color/image_raw/compressed",
            "camera_info_topic": "/camera/color/camera_info",
            "camera_vertical_fov_deg": 0.0,
            "publish_camera_tf": True, "camera_x_m": 0.0, "camera_y_m": 0.0, "camera_z_m": 0.0,
            "camera_pitch_deg": 0.0,
            "depth_topic": "/camera/depth/image_raw",
            "depth_info_topic": "/camera/depth/camera_info",
            "depth_min_m": 0.0, "depth_max_m": 10.0,
            "depth_noise_coeff_per_m": 0.0, "depth_noise_seed": -1,
            "arm_mapping_path": "", "arm_result_timeout_s": 8.0,
            "arm_goal_tolerance_deg": 3.0, "gripper_goal_tolerance_deg": -1.0,
            "arm_init_on_connect": True, "arm_init_offsets_deg": [0.0, 0.0, 0.0],
            "joint_states_rate_hz": 10.0,
            "scan_warmup_s": 1.0,
            "sim_odom": "physics", "imu_frame": "imu_link",
            "unity_root_to_base_x_m": 0.0, "unity_root_to_base_y_m": 0.0,
            "imu_gyro_noise_std_radps": 0.0, "imu_gyro_bias_std_radps": 0.0,
            "imu_accel_noise_std_mps2": 0.0, "imu_accel_bias_std_mps2": 0.0, "imu_seed": -1,
            "commanded_twist_linear_var": 0.01, "commanded_twist_angular_var": 0.1,
            "safety_config_path": "", "cmd_vel_timeout_s": 0.5, "cmd_vel_check_rate_hz": 20.0,
            "scan_angle_min_deg": -180.0, "scan_angle_max_deg": 180.0,
            "scan_range_noise_std_m": 0.0, "scan_noise_seed": -1,
            "sim_odom_noise": False, "odom_noise_distance_scale": 1.0,
        }
        return {name: self.declare_parameter(name, value).value for name, value in defaults.items()}

    def _load_arm_mapping(self, path_param: str) -> ArmSimMapping | None:
        path = Path(path_param) if path_param else _default_arm_mapping_path()
        try:
            return ArmSimMapping.from_yaml(str(path))
        except (OSError, ValueError) as error:
            self.get_logger().error(f"手臂換算表無法使用，不接受手臂指令：{path}：{error}")
            return None

    def _publish_static_tfs(self) -> None:
        stamp = self.get_clock().now().to_msg()
        laser = TransformStamped()
        laser.header.stamp = stamp
        laser.header.frame_id = self._p["base_frame"]
        laser.child_frame_id = self._p["laser_frame"]
        laser.transform.translation.x = self._p["laser_x_m"]
        laser.transform.translation.z = self._p["laser_z_m"]
        laser.transform.rotation.w = 1.0
        # S15：Unity 端 IMU 的座標軸與車體相同；角速度與位置無關，所以 imu_link 與 base_link 重合。
        imu = TransformStamped()
        imu.header.stamp = stamp
        imu.header.frame_id = self._p["base_frame"]
        imu.child_frame_id = self._p["imu_frame"]
        imu.transform.rotation.w = 1.0
        transforms = [laser, imu]
        if self._p["publish_camera_tf"]:
            # 彩色與對齊深度共用 camera_frame（S16）；實車由上游或 V05 量測後發布，模擬這裡關掉即可。
            cam = TransformStamped()
            cam.header.stamp = stamp
            cam.header.frame_id = self._p["base_frame"]
            cam.child_frame_id = self._p["camera_frame"]
            cam.transform.translation.x = self._p["camera_x_m"]
            cam.transform.translation.y = self._p["camera_y_m"]
            cam.transform.translation.z = self._p["camera_z_m"]
            (cam.transform.rotation.x, cam.transform.rotation.y, cam.transform.rotation.z,
             cam.transform.rotation.w) = _camera_optical_quaternion(
                math.radians(self._p["camera_pitch_deg"]))
            transforms.append(cam)
        # StaticTransformBroadcaster 一次送全部，分開送會互相覆蓋
        self._static_tf.sendTransform(transforms)

    # ---------- asyncio 執行緒 ----------

    def _run_loop(self) -> None:
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._serve())
        except Exception as error:  # noqa: BLE001 橋接斷掉時不能讓節點假裝還在運作
            self.get_logger().fatal(f"Unity 橋接執行緒失敗，節點結束：{error!r}")
            if rclpy.ok():
                rclpy.shutdown()

    async def _serve(self) -> None:
        host = self._p["host"]
        self._stopping = asyncio.Event()
        ports = [(self._wheel, "wheel_port"), (self._camera, "camera_port"),
                 (self._lidar, "lidar_port"), (self._arm, "arm_port")]
        servers = []
        try:
            for port, key in ports:
                # 埠被占用（例如 rosbridge_server 已占 9090）時 OSError 會往上丟，節點結束。
                servers.append(await websockets.serve(port.handler, host, self._p[key],
                                                      max_size=None))
                self.get_logger().info(f"{port.name}：在 ws://{host}:{self._p[key]} 等待 Unity")
            polls = [asyncio.ensure_future(self._poll_lidar()),
                     asyncio.ensure_future(self._poll_camera())]
            stop = asyncio.ensure_future(self._stopping.wait())
            done, _ = await asyncio.wait(polls + [stop], return_when=asyncio.FIRST_COMPLETED)
            for task in polls + [stop]:
                task.cancel()
            await asyncio.gather(*polls, stop, return_exceptions=True)
            for task in done:
                if task is not stop and not task.cancelled() and task.exception() is not None:
                    raise task.exception()
        finally:
            for server in servers:
                server.close()
                await server.wait_closed()

    async def _request(self, port: _UnityPort, topic: str, attr: str) -> dict | None:
        """送一次 request，等對應的 publish 回來（逾時回傳 None）。"""
        future = self._loop.create_future()
        setattr(self, attr, future)
        if not await port.send({"op": "request", "topic": topic}):
            return None
        try:
            return await asyncio.wait_for(future, self._p["request_timeout_s"])
        except asyncio.TimeoutError:
            return None
        finally:
            setattr(self, attr, None)

    async def _poll(self, port: _UnityPort, topic: str, attr: str, rate_hz: float, publish) -> None:
        period = 1.0 / rate_hz
        # 以絕對時間排程，避免每圈的排程誤差累積讓平均頻率低於 rate_hz（S16 實測 4.98 Hz）；
        # 落後超過一個週期（Unity 回覆慢）時不補送，從現在重新起算。
        next_start = time.monotonic()
        while True:
            if port.connected:
                msg = await self._request(port, topic, attr)
                if msg is not None:
                    try:
                        publish(msg)
                    except (KeyError, TypeError, ValueError, AssertionError) as error:
                        # 單一訊息格式錯誤只略過這一筆；其他例外往上丟，讓節點結束。
                        self.get_logger().warning(f"{port.name}：訊息格式錯誤：{error!r}")
            next_start += period
            now = time.monotonic()
            if now - next_start > period:
                next_start = now
            await asyncio.sleep(max(0.0, next_start - now))

    async def _poll_lidar(self) -> None:
        await self._poll(self._lidar, _LIDAR_TOPIC, "_scan_reply", self._p["scan_rate_hz"],
                         self._publish_scan)

    async def _poll_camera(self) -> None:
        await self._poll(self._camera, _CAMERA_TOPIC, "_camera_reply", self._p["camera_rate_hz"],
                         self._publish_image)

    def _resolve(self, attr: str, msg: dict) -> None:
        future = getattr(self, attr)
        if future is not None and not future.done():
            future.set_result(msg)

    def _on_lidar_message(self, message: dict) -> None:
        if message.get("topic") == _LIDAR_TOPIC and isinstance(message.get("msg"), dict):
            self._resolve("_scan_reply", message["msg"])

    def _on_camera_message(self, message: dict) -> None:
        if message.get("topic") == _CAMERA_TOPIC and isinstance(message.get("msg"), dict):
            self._resolve("_camera_reply", message["msg"])

    def _on_arm_message(self, message: dict) -> None:
        future = self._arm_result_future
        if (message.get("topic") == _ARM_RESULT_TOPIC and isinstance(message.get("msg"), dict)
                and future is not None and not future.done()):
            future.set_result(message["msg"])

    # ---------- LiDAR、odom ----------

    def _on_lidar_connect(self) -> None:
        self._lidar_connected_at = time.monotonic()
        if self._imu_heading is not None:
            self._imu_heading.reset()

    def _publish_scan(self, msg: dict) -> None:
        # Unity 剛 Play／剛連上時前約 0.5 s 的掃描全是 inf 或不完整（S01 實測），丟掉不發布。
        if time.monotonic() - self._lidar_connected_at < self._p["scan_warmup_s"]:
            return
        scan = self._scan_noise.apply(self._codec.parse_scan(msg))
        stamp = self.get_clock().now()
        out = LaserScan()
        out.header.stamp = stamp.to_msg()
        out.header.frame_id = self._p["laser_frame"]
        out.angle_min = scan.angle_min_rad
        out.angle_increment = scan.angle_increment_rad
        out.angle_max = scan.angle_min_rad + scan.angle_increment_rad * (len(scan.ranges_m) - 1)
        out.scan_time = 1.0 / self._p["scan_rate_hz"]
        out.range_min = scan.range_min_m
        out.range_max = scan.range_max_m
        out.ranges = scan.ranges_m
        self._scan_pub.publish(out)
        noisy_imu = self._publish_imu(stamp, scan.imu)
        if self._commanded_mode:
            self._publish_commanded_odom(stamp, scan.imu.window_s if scan.imu is not None else None)
        else:
            # physics 模式不用開迴路 odom，丟掉累積的指令片段，避免無限增長。
            with self._commanded_lock:
                self._commanded_segments.clear()
                self._commanded_segment_start = time.monotonic()
            if scan.odom_pose is not None:
                pose = scan.odom_pose
                if self._imu_heading is not None:
                    if scan.imu is None:  # 不退回指令航向：沒有 IMU 就不發 odom
                        self.get_logger().error("sim_odom:=imu_heading 需要 IMU 欄位（Unity 套用 S15 的 unity_patch），不發布 odom",
                                                throttle_duration_sec=10.0)
                        return
                    clean_turn = scan.imu.angular_velocity_radps[2] * scan.imu.window_s
                    noise_turn = 0.0
                    if self._odom_noise and noisy_imu is not None:
                        noise_turn = noisy_imu.angular_velocity_radps[2] * scan.imu.window_s - clean_turn
                    pose = self._imu_heading.step(pose, clean_turn, noise_turn)
                self._publish_odom(stamp, pose)

    def _publish_imu(self, stamp, imu):
        """發布 /imu/data，回傳加過雜訊的 IMU（sim_odom_noise 時 imu_heading 用同一筆）。"""
        if imu is None:
            if not self._imu_missing_warned:
                self._imu_missing_warned = True
                self.get_logger().warning("LiDAR 訊息沒有 IMU 欄位，不發布 /imu/data（Unity 要套用 S15 的 unity_patch）")
            return None
        noisy = self._imu_noise.apply(imu)
        msg = Imu()
        # 數值是過去 window_s 的平均，時間戳放在視窗中點。
        msg.header.stamp = (stamp - Duration(seconds=imu.window_s / 2.0)).to_msg()
        msg.header.frame_id = self._p["imu_frame"]
        # 不提供姿態（EKF 只融合角速度，決策 D03）；REP 145：covariance[0] = -1。
        msg.orientation_covariance[0] = -1.0
        (msg.angular_velocity.x, msg.angular_velocity.y,
         msg.angular_velocity.z) = noisy.angular_velocity_radps
        (msg.linear_acceleration.x, msg.linear_acceleration.y,
         msg.linear_acceleration.z) = noisy.linear_acceleration_mps2
        gyro_var = self._p["imu_gyro_noise_std_radps"] ** 2 + self._p["imu_gyro_bias_std_radps"] ** 2
        accel_var = self._p["imu_accel_noise_std_mps2"] ** 2 + self._p["imu_accel_bias_std_mps2"] ** 2
        for i in (0, 4, 8):
            msg.angular_velocity_covariance[i] = gyro_var
            msg.linear_acceleration_covariance[i] = accel_var
        self._imu_pub.publish(msg)
        return noisy

    def _publish_commanded_odom(self, stamp, unity_dt_s: float | None) -> None:
        """S15：依送出的輪速指令累加位姿。

        每段指令的長度用節點 monotonic 時鐘記（_on_cmd_vel 換指令時切段），掃描到時把這些片段
        依 Unity 物理時間（IMU 視窗長度）等比例縮放後積分，避開 WSL 時鐘間歇變慢 5–11%（docs/platform_notes.md）。
        比例超出 0.8–1.25（例如中間有掃描逾時被丟掉，Unity 視窗變短）或 Unity 沒送 IMU 時，直接用 monotonic 時間。
        """
        now = time.monotonic()
        with self._commanded_lock:
            current = (self._commanded.linear_mps, self._commanded.angular_radps)
            segments = self._commanded_segments + [
                (*current, max(0.0, now - self._commanded_segment_start))]
            self._commanded_segments = []
            self._commanded_segment_start = now
            total = sum(d for _, _, d in segments)
            scale = 1.0
            if unity_dt_s is not None and total > 0.0 and 0.8 <= unity_dt_s / total <= 1.25:
                scale = unity_dt_s / total
            for linear, angular, duration in segments:
                self._commanded.set_command(linear, angular)
                self._commanded.step(duration * scale)
            self._commanded.set_command(*current)
            pose = self._commanded.pose
            vx, wz = current
        q = _yaw_to_quaternion(pose[2])
        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = self._p["odom_frame"]
        odom.child_frame_id = self._p["base_frame"]
        odom.pose.pose.position.x = pose[0]
        odom.pose.pose.position.y = pose[1]
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
         odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        # 待確認（E07）：實車上游 odom 的 covariance；EKF 只用 vx、vy（ekf.yaml）。
        linear_var = self._p["commanded_twist_linear_var"]
        angular_var = self._p["commanded_twist_angular_var"]
        odom.twist.covariance[0] = linear_var
        odom.twist.covariance[7] = linear_var
        odom.twist.covariance[35] = angular_var
        self._odom_pub.publish(odom)

    def _publish_odom(self, stamp, pose: tuple[float, float, float]) -> None:
        now_s = stamp.nanoseconds * 1e-9
        vx = vy = wz = 0.0
        if self._last_odom is not None:
            last_s, (lx, ly, lyaw) = self._last_odom
            dt = now_s - last_s
            if dt > 0.0:
                dx, dy = pose[0] - lx, pose[1] - ly
                # 位移轉到車體座標系
                vx = (math.cos(lyaw) * dx + math.sin(lyaw) * dy) / dt
                vy = (-math.sin(lyaw) * dx + math.cos(lyaw) * dy) / dt
                wz = math.atan2(math.sin(pose[2] - lyaw), math.cos(pose[2] - lyaw)) / dt
        self._last_odom = (now_s, pose)

        q = _yaw_to_quaternion(pose[2])
        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = self._p["odom_frame"]
        odom.child_frame_id = self._p["base_frame"]
        odom.pose.pose.position.x = pose[0]
        odom.pose.pose.position.y = pose[1]
        (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
         odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        self._odom_pub.publish(odom)

        if self._publish_odom_tf:
            t = TransformStamped()
            t.header = odom.header
            t.child_frame_id = odom.child_frame_id
            t.transform.translation.x = pose[0]
            t.transform.translation.y = pose[1]
            t.transform.rotation = odom.pose.pose.orientation
            self._tf.sendTransform(t)

    # ---------- 相機 ----------

    def _publish_image(self, msg: dict) -> None:
        stamp = self.get_clock().now().to_msg()
        image = CompressedImage()
        image.header.stamp = stamp
        image.header.frame_id = self._p["camera_frame"]
        image.format = str(msg.get("format", "jpeg"))
        image.data = base64.b64decode(msg["data"])
        self._image_pub.publish(image)

        info = self._camera_info(stamp, int(msg["width"]), int(msg["height"]))
        if info is not None:
            self._info_pub.publish(info)
        self._publish_depth(stamp, msg)

    def _camera_info(self, stamp, width: int, height: int) -> CameraInfo | None:
        fov_deg = self._p["camera_vertical_fov_deg"]
        if fov_deg <= 0.0:
            return None
        # Unity Camera.fieldOfView 是垂直視角；像素為正方形，fx = fy。
        f = (height / 2.0) / math.tan(math.radians(fov_deg) / 2.0)
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self._p["camera_frame"]
        info.width, info.height = width, height
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        cx, cy = (width - 1) / 2.0, (height - 1) / 2.0
        info.k = [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def _publish_depth(self, stamp, msg: dict) -> None:
        """對齊深度：深度相機與彩色相機同位置、同視角、同解析度（S16），所以沿用彩色的 frame 與內參。"""
        depth = self._codec.parse_depth(msg)
        if depth is None:
            if not self._depth_missing:
                self._depth_missing = True
                self.get_logger().warning("Unity 影像沒有深度欄位（Unity 未套用 S16 的 unity_patch，"
                                          "或 StudentCameraBridge 的 sendDepth 已關閉），不發布深度")
            return
        if self._depth_missing:
            self._depth_missing = False
            self.get_logger().info("Unity 影像恢復深度欄位，繼續發布深度")
        depth = self._depth_noise.apply(depth)
        height, width = depth.shape
        out = Image()
        out.header.stamp = stamp
        out.header.frame_id = self._p["camera_frame"]
        out.height, out.width = height, width
        out.encoding = "16UC1"
        out.is_bigendian = 0
        out.step = width * 2
        out.data = depth.astype("<u2").tobytes()
        self._depth_pub.publish(out)
        info = self._camera_info(stamp, width, height)
        if info is not None:
            self._depth_info_pub.publish(info)

    # ---------- 輪速 ----------

    def _on_cmd_vel(self, msg: TwistStamped) -> None:
        if not self._drive_ready:
            return
        linear, angular = msg.twist.linear.x, msg.twist.angular.z
        if not (math.isfinite(linear) and math.isfinite(angular)):
            self.get_logger().error("收到非有限值的 cmd_vel，改送零速")
        # S18：夾到控制器上限（任一軸非有限值就兩軸都送 0），並重新計時逾時停車。
        # 與逾時檢查共用一把鎖：避免剛收到的新指令被同時判定逾時的零速蓋掉（兩個 callback 可並行）。
        with self._gate_lock:
            self._drive(*self._cmd_gate.accept(linear, angular, time.monotonic()))

    def _check_cmd_vel_timeout(self) -> None:
        """S18：照實車控制器，cmd_vel_timeout_s 沒有新指令就停車（每次逾時送一次零速）。"""
        if self._cmd_gate is None or not self._drive_ready:
            return
        with self._gate_lock:
            if not self._cmd_gate.expired(time.monotonic()):
                return
            self._drive(0.0, 0.0)
        self.get_logger().info(f"cmd_vel {self._p['cmd_vel_timeout_s']} s 沒有更新，停車",
                               throttle_duration_sec=5.0)

    def _drive(self, linear: float, angular: float) -> None:
        payload = self._codec.wheel_command(linear, angular)
        sent = self._codec.sent_velocity(linear, angular)
        with self._commanded_lock:
            # 舊指令到現在為止算一段，掃描到時再積分（見 _publish_commanded_odom）。
            now = time.monotonic()
            self._commanded_segments.append((self._commanded.linear_mps, self._commanded.angular_radps,
                                             max(0.0, now - self._commanded_segment_start)))
            self._commanded_segment_start = now
            self._commanded.set_command(*sent)
        asyncio.run_coroutine_threadsafe(self._wheel.send(payload), self._loop)

    def _send_zero_velocity(self, timeout_s: float = 0.5) -> None:
        """程式結束時送零速（AGENTS.md 原則 III-2）。"""
        if not self._drive_ready or not self._loop.is_running():
            return
        payload = self._codec.wheel_command(0.0, 0.0)
        future = asyncio.run_coroutine_threadsafe(self._wheel.send(payload), self._loop)
        try:
            future.result(timeout_s)
        except Exception:  # noqa: BLE001 結束時盡力而為
            pass

    # ---------- 手臂 ----------

    def _on_arm_goal(self, _goal) -> GoalResponse:
        if self._arm_mapping is None:
            return GoalResponse.REJECT
        with self._arm_lock:
            # Unity 觀察 5 s 期間收到的新指令會被丟掉（決策 D10），所以一次只收一個目標。
            if self._arm_busy:
                self.get_logger().warning("手臂正在執行上一個指令，拒絕新目標")
                return GoalResponse.REJECT
            self._arm_busy = True
        return GoalResponse.ACCEPT

    def _execute_arm_goal(self, goal_handle):
        result = FollowJointTrajectory.Result()
        try:
            return self._run_arm_goal(goal_handle, result)
        finally:
            with self._arm_lock:
                self._arm_busy = False

    def _run_arm_goal(self, goal_handle, result):
        trajectory = goal_handle.request.trajectory
        names = list(trajectory.joint_names)
        mapping = self._arm_mapping
        if not trajectory.points or sorted(names) != sorted(mapping.joint_names):
            result.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
            result.error_string = f"關節要是 {mapping.joint_names}，收到 {names}"
            goal_handle.abort()
            return result
        # Unity 只能設定最終姿態，取軌跡最後一點。
        last = trajectory.points[-1].positions
        if len(last) != len(names):
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = f"最後一點有 {len(last)} 個角度，關節有 {len(names)} 個"
            goal_handle.abort()
            return result
        positions = [last[names.index(name)] for name in mapping.joint_names]
        try:
            offsets = mapping.to_unity(positions)
        except ValueError as error:
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = str(error)
            goal_handle.abort()
            return result

        future = asyncio.run_coroutine_threadsafe(self._arm_control(offsets), self._loop)
        try:
            reply = future.result(self._p["arm_result_timeout_s"] + 1.0)
        except Exception as error:  # noqa: BLE001 逾時或連線錯誤都回報失敗
            reply = None
            self.get_logger().error(f"手臂指令失敗：{error!r}")
        if reply is None:
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = "Unity 沒有回報手臂結果（未連線或逾時）"
            goal_handle.abort()
            return result

        reached = self._apply_arm_result(reply, offsets)
        errors = [abs(a - b) for a, b in zip(reached, positions)]
        # 夾爪夾到東西時本來就到不了目標；gripper_goal_tolerance_deg < 0 表示不檢查夾爪（E01 對照實車 JTC 設定）。
        tolerances = []
        for name in mapping.joint_names:
            key = "gripper_goal_tolerance_deg" if name == mapping.gripper_joint else "arm_goal_tolerance_deg"
            tol_deg = self._p[key]
            tolerances.append(math.inf if tol_deg < 0.0 else math.radians(tol_deg))
        if any(e > t for e, t in zip(errors, tolerances)):
            result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
            result.error_string = ("未到位（度）：" + "、".join(
                f"{n}={math.degrees(e):.1f}" for n, e in zip(mapping.joint_names, errors)))
            goal_handle.abort()
            return result
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        goal_handle.succeed()
        return result

    def _apply_arm_result(self, reply: dict, offsets: dict[str, float]) -> list[float]:
        mapping = self._arm_mapping
        base = [float(reply["targetDegrees"][i]) - offsets[axis]
                for i, axis in enumerate(("axis1", "axis2", "gripper"))]
        if self._arm_base_deg is None:
            self._arm_base_deg = base
        elif max(abs(a - b) for a, b in zip(base, self._arm_base_deg)) > 0.5:
            self.get_logger().warning(
                f"Unity 手臂偏移基準改變（可能被 Unity 夾限）：{self._arm_base_deg} → {base}，"
                "回報的關節角可能不準")
        reached = mapping.from_unity_result(reply, offsets)
        self._joint_positions = reached
        return reached

    def _on_arm_connect(self) -> None:
        """Unity 手臂連上時送一次 arm_init_offsets_deg，取得初始 /joint_states。

        Unity 只在指令結束時回報角度；不這樣做的話第一個指令前沒有 /joint_states，
        MissionNode 的 INIT 會判定感測器缺少（docs/01 第 2 節）。
        Unity 的偏移是絕對角度（重複送不會累加），送 0 會把手臂拉到全 0，
        所以這裡送設定檔裡的匯入姿勢，讓手臂留在原位。
        """
        if not self._p["arm_init_on_connect"] or self._arm_mapping is None:
            return
        with self._arm_lock:
            if self._arm_busy:
                return
            self._arm_busy = True
        init = [float(v) for v in self._p["arm_init_offsets_deg"]]
        if len(init) != 3 or not all(math.isfinite(v) for v in init):
            self.get_logger().error(f"arm_init_offsets_deg 要是 3 個有限數值：{init}，不送初始手臂指令")
            with self._arm_lock:
                self._arm_busy = False
            return
        offsets = dict(zip(("axis1", "axis2", "gripper"), init))

        async def run() -> None:
            try:
                reply = await self._arm_control(offsets)
                if reply is None:
                    self.get_logger().warning("初始手臂指令沒有回覆，等第一個手臂目標後才有 /joint_states")
                else:
                    self._apply_arm_result(reply, offsets)
                    self.get_logger().info("已取得初始關節角")
            finally:
                with self._arm_lock:
                    self._arm_busy = False

        self._loop.create_task(run())

    async def _arm_control(self, offsets: dict[str, float]) -> dict | None:
        self._arm_result_future = self._loop.create_future()
        try:
            sent = await self._arm.send({"op": "request", "topic": _ARM_CONTROL_TOPIC,
                                         "msg": dict(offsets)})
            if not sent:
                return None
            return await asyncio.wait_for(self._arm_result_future,
                                          self._p["arm_result_timeout_s"])
        except asyncio.TimeoutError:
            return None
        finally:
            self._arm_result_future = None

    def _publish_joint_states(self) -> None:
        # Unity 只在手臂指令結束時回報角度；第一個指令完成前沒有關節狀態可發布。
        positions = self._joint_positions
        if positions is None or self._arm_mapping is None:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self._arm_mapping.joint_names)
        msg.position = list(positions)
        self._joint_pub.publish(msg)

    def _shutdown(self) -> None:
        self._send_zero_velocity()
        if self._loop.is_running() and hasattr(self, "_stopping"):
            self._loop.call_soon_threadsafe(self._stopping.set)
        self._loop_thread.join(timeout=2.0)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = UnityBridgeNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
