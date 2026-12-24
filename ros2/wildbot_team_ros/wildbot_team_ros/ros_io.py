"""RosIO（C，M05）：common.types.RobotIO 的 ROS 2 實作，對應 class_mission_ros.puml 的 RosIO。

observe() 把最新的感測資料組成 Observation：
- pose：TF map→base_link（AMCL 定位後才有；還沒有時用上一次的位姿，從來沒有就丟 LookupError）。
- odom_pose：TF odom→base_link（連續、不受 AMCL 修正跳動；TargetApproach 用它算走了多遠）。查不到時為 None，
  使用者退回 pose。
- front_min_m、rear_min_m：/scan 在雷射座標前方、後方扇區（front_half_angle、rear_half_angle）的最近距離；
  ranges_m、angles_rad 是原始掃描（雷射座標）。上游只取 0.1°–350.9°，後方扇區只有一部分有讀值。
- detections：/team/detections（框，影像座標）與 /team/detections_3d（base_link 的點）依 header.stamp 與 id 配對；
  3D 點比下一張框晚到時仍用框和點都到的最新一張（choose_pair_key），
  起始區內與車前貼地的假目標（reject_target，只看 target_label）連框一起丟掉；
  distance_m 是平面距離；配不到 3D 點時 None（位置不明，不能排除）。超過 detection_timeout_s 沒更新就是空的。
- image_width：camera_info 的 width。gripper_rad：/joint_states 的夾爪角度。
- gripper_temp_c：一律 None（/arm_joint_temperatures 的型別待 E01 確認）。

send(cmd)：cmd.arm_pose 跟上一次不同時，先送零速、ArmSkills.move_to()（會卡住到手臂做完），這一次不送底盤速度
（速度是用手臂動作前的觀測算的，下一次 tick 重新觀測、經 SafetyGate 再送）；其他時候以 TwistStamped 送底盤速度。
速度要先經 SafetyGate（MissionRunner 負責），而且只在 Nav2 閒置時送（D05：MissionRunner 只在行為與 RECOVERY 狀態送）。
stop()：送零速。missing_sensors()：INIT 用，列出逾時沒收到的輸入。
"""
from __future__ import annotations

import math
import threading
import time

from geometry_msgs.msg import Point, PointStamped, TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Header
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState, LaserScan
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray, Detection3DArray

from common.types import Command, Detection, Observation, Pose2D
from wildbot_team_ros._ros_io_math import (
    box_xyxy, choose_pair_key, pair_detections, reject_target, sector_min, trim_cache, yaw_from_quaternion,
)
from wildbot_team_ros.arm_skills import ArmSkills

CMD_VEL_TOPIC = "/base_controller/cmd_vel"
SENSOR_NAMES = ("scan", "image", "depth", "camera_info", "joint_states", "tf")


class RosIO:
    def __init__(
        self,
        node: Node,
        arm: ArmSkills,
        *,
        map_frame: str,
        odom_frame: str,
        base_frame: str,
        image_topic: str,
        depth_topic: str,
        camera_info_topic: str,
        gripper_joint: str,
        front_half_angle_rad: float,
        rear_half_angle_rad: float,
        sensor_timeout_s: float,
        detection_timeout_s: float,
        required_sensors: list[str],
        target_label: str = "",
        home_xy: tuple[float, float] | None = None,
        home_radius_m: float = 0.0,
        near_range_m: float = 0.0,
        near_min_z_m: float = 0.0,
    ) -> None:
        unknown = set(required_sensors) - set(SENSOR_NAMES)
        if unknown:
            raise ValueError(f"required_sensors 有不認得的項目 {sorted(unknown)}，可用 {SENSOR_NAMES}")
        self._node = node
        self._arm = arm
        self._map_frame = map_frame
        self._odom_frame = odom_frame
        self._base_frame = base_frame
        self._gripper_joint = gripper_joint
        self._front_half = front_half_angle_rad
        self._rear_half = rear_half_angle_rad
        self._sensor_timeout_s = sensor_timeout_s
        self._detection_timeout_s = detection_timeout_s
        self._required = list(required_sensors)
        self._target_label = target_label
        self._reject_args = (home_xy, home_radius_m, near_range_m, near_min_z_m)

        self._lock = threading.Lock()
        self._received: dict[str, float] = {}      # 感測器名稱 → 收到的時間（time.monotonic）
        self._scan: LaserScan | None = None
        self._image_width = 0
        self._gripper_rad: float | None = None
        # 依收到的順序判斷最新一張，不比 stamp 大小：WSL 時鐘會往回跳 2–3 s（docs/platform_notes.md）
        self._boxes: dict[tuple, list] = {}         # (sec, nanosec) → [(id, label, conf, box)]，插入順序＝收到順序
        self._shown: tuple | None = None            # 目前 _last_detections 用的 (key, 有沒有 3D 點)
        self._points: dict[tuple, dict] = {}        # (sec, nanosec) → {id: (x, y, z)}
        self._last_pair_s: float | None = None
        self._last_detections: list[Detection] = []
        self._pose: Pose2D | None = None
        self._arm_pose: str | None = None

        self._tf_buffer = Buffer()
        # node 由 MissionNode 的背景 executor 轉，TF 不另開執行緒（spin_thread=True 會把 node 加進另一個 executor）
        self._tf_listener = TransformListener(self._tf_buffer, node, spin_thread=False)
        self._cmd_pub = node.create_publisher(TwistStamped, CMD_VEL_TOPIC, 10)
        sensor_qos = qos_profile_sensor_data
        node.create_subscription(LaserScan, "/scan", self._on_scan, sensor_qos)
        node.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        node.create_subscription(CompressedImage, image_topic, lambda _m: self._mark("image"), sensor_qos)
        node.create_subscription(Image, depth_topic, lambda _m: self._mark("depth"), sensor_qos)
        node.create_subscription(CameraInfo, camera_info_topic, self._on_camera_info, sensor_qos)
        node.create_subscription(Detection2DArray, "/team/detections", self._on_detections, 10)
        node.create_subscription(Detection3DArray, "/team/detections_3d", self._on_detections_3d, 10)

    # ------------------------------------------------------------------ RobotIO

    def observe(self) -> Observation:
        pose = self._lookup_pose()
        odom_pose = self._lookup_odom_pose()
        with self._lock:
            scan = self._scan
            detections = list(self._last_detections)
            if self._last_pair_s is None or time.monotonic() - self._last_pair_s > self._detection_timeout_s:
                detections = []
            image_width = self._image_width
            gripper = self._gripper_rad
        front = rear = math.inf
        ranges: list[float] = []
        angles: list[float] = []
        if scan is not None:
            ranges = list(scan.ranges)
            angles = [scan.angle_min + i * scan.angle_increment for i in range(len(ranges))]
            args = (ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
            front = sector_min(*args, center=0.0, half_width=self._front_half)
            rear = sector_min(*args, center=math.pi, half_width=self._rear_half)
        return Observation(
            stamp_s=self._node.get_clock().now().nanoseconds * 1e-9,
            pose=pose, front_min_m=front, rear_min_m=rear, ranges_m=ranges, angles_rad=angles,
            detections=detections, image_width=image_width, gripper_rad=gripper, gripper_temp_c=None,
            odom_pose=odom_pose,
            odom_yaw_rad=self._lookup_odom_yaw(),
        )

    def send(self, cmd: Command) -> None:
        if cmd.arm_pose is not None and cmd.arm_pose != self._arm_pose:
            self.stop()
            if self._arm.move_to(cmd.arm_pose):
                self._arm_pose = cmd.arm_pose
            else:
                self._arm_pose = None
                self._node.get_logger().error(f"手臂到不了 {cmd.arm_pose}", throttle_duration_sec=2.0)
            return
        self._publish(cmd.v_mps, cmd.w_radps)

    def stop(self) -> None:
        self._publish(0.0, 0.0)

    def missing_sensors(self) -> list[str]:
        now = time.monotonic()
        missing = []
        with self._lock:
            received = dict(self._received)
        for name in self._required:
            if name == "tf":
                if not self._tf_buffer.can_transform(self._odom_frame, self._base_frame, Time()):
                    missing.append(f"TF {self._odom_frame}→{self._base_frame}")
                continue
            stamp = received.get(name)
            # camera_info 只要收過一次
            if stamp is None or (name != "camera_info" and now - stamp > self._sensor_timeout_s):
                missing.append(name)
        return missing

    # ------------------------------------------------------------------ 內部

    def _publish(self, v: float, w: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = self._base_frame
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self._cmd_pub.publish(msg)

    def _lookup_odom_yaw(self) -> float | None:
        """odom→base_link 的朝向（EKF 融合 IMU）；查不到回 None，呼叫端改用定位朝向。"""
        if self._odom_frame == self._map_frame:      # 無地圖腳本把兩者設成同一個 frame，沒有分別
            return None
        try:
            q = self._tf_buffer.lookup_transform(self._odom_frame, self._base_frame, Time()).transform.rotation
        except TransformException:
            return None
        return yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def _lookup_pose(self) -> Pose2D:
        try:
            tf = self._tf_buffer.lookup_transform(self._map_frame, self._base_frame, Time())
        except TransformException as error:
            if self._pose is None:
                raise LookupError(f"查不到 TF {self._map_frame}→{self._base_frame}：{error}") from error
            self._node.get_logger().warning(f"查不到 {self._map_frame}→{self._base_frame}，用上一次的位姿",
                                            throttle_duration_sec=2.0)
            return self._pose
        t, q = tf.transform.translation, tf.transform.rotation
        self._pose = Pose2D(t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        return self._pose

    def _lookup_odom_pose(self) -> Pose2D | None:
        """TF odom→base_link；查不到回 None（不用舊值：舊值會讓「走了多遠」停在 0）。"""
        try:
            tf = self._tf_buffer.lookup_transform(self._odom_frame, self._base_frame, Time())
        except TransformException as error:
            self._node.get_logger().warning(f"查不到 {self._odom_frame}→{self._base_frame}，位移改用 map 位姿：{error}",
                                            throttle_duration_sec=2.0)
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return Pose2D(t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def _mark(self, name: str) -> None:
        with self._lock:
            self._received[name] = time.monotonic()

    def _on_scan(self, msg: LaserScan) -> None:
        with self._lock:
            self._scan = msg
            self._received["scan"] = time.monotonic()

    def _on_camera_info(self, msg: CameraInfo) -> None:
        with self._lock:
            self._image_width = int(msg.width)
            self._received["camera_info"] = time.monotonic()

    def _on_joint_states(self, msg: JointState) -> None:
        self._mark("joint_states")
        self._arm._on_joint_states(list(msg.name), list(msg.position))
        if self._gripper_joint in msg.name:
            position = msg.position[list(msg.name).index(self._gripper_joint)]
            with self._lock:
                self._gripper_rad = position
            self._arm._on_gripper(position)

    def _on_detections(self, msg: Detection2DArray) -> None:
        boxes = []
        for det in msg.detections:
            if not det.results:
                continue
            hyp = det.results[0].hypothesis
            c = det.bbox.center.position
            boxes.append((det.id, hyp.class_id, float(hyp.score), box_xyxy(c.x, c.y, det.bbox.size_x, det.bbox.size_y)))
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        with self._lock:
            self._boxes.pop(key, None)
            self._boxes[key] = boxes
            self._pair(key)

    def _on_detections_3d(self, msg: Detection3DArray) -> None:
        points = {}
        for d in msg.detections:
            p = d.bbox.center.position
            is_target = bool(d.results) and d.results[0].hypothesis.class_id == self._target_label
            points[d.id] = None if is_target and self._rejected(p, msg.header) else (p.x, p.y, p.z)
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        with self._lock:
            self._points[key] = points
            self._pair(key)

    def _rejected(self, point: Point, header: Header) -> bool:
        """目標點（base_link 或 map 座標，看 header.frame_id）該不該排除；規則在 reject_target。"""
        other = self._map_frame if header.frame_id == self._base_frame else self._base_frame
        moved = self._to_frame(point, header, other)
        in_base, in_map = (point, moved) if other == self._map_frame else (moved, point)
        return reject_target(
            None if in_base is None else (in_base.x, in_base.y, in_base.z),
            None if in_map is None else (in_map.x, in_map.y), *self._reject_args)

    def _to_frame(self, point: Point, header: Header, frame: str) -> Point | None:
        """用影像時間的 TF 換座標（車在轉時用最新的會偏）；那個時間查不到就用最新的，都沒有回 None。"""
        for stamp in (Time.from_msg(header.stamp), Time()):
            try:
                tf = self._tf_buffer.lookup_transform(frame, header.frame_id, stamp)
            except TransformException:
                continue
            return do_transform_point(PointStamped(header=header, point=point), tf).point
        self._node.get_logger().warning(f"查不到 {header.frame_id}→{frame}，目標排除少檢查一項",
                                        throttle_duration_sec=2.0)
        return None

    def _pair(self, key: tuple) -> None:
        """框或 3D 點到了就重新挑要用的那張（choose_pair_key：框和點都到的最新一張優先）。
        暫存各留 PAIR_CACHE_SIZE 張（trim_cache）：實車 3D 點晚 5–13 張框才到，留太少會永遠配不到距離。"""
        for cache in (self._boxes, self._points):
            trim_cache(cache)
        chosen = choose_pair_key(list(self._boxes), self._points)
        if chosen[0] is None or chosen == self._shown:
            return   # 例如較舊影像的 3D 點晚到、但更新的一張已經配好：不蓋掉
        paired = pair_detections(self._boxes[chosen[0]], self._points.get(chosen[0], {}))
        self._last_detections = [Detection(label, conf, box, dist) for label, conf, box, dist in paired]
        self._last_pair_s = time.monotonic()
        self._shown = chosen
