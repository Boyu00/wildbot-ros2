"""TargetLocalizerNode（A，S12）：偵測框＋對齊深度 → 目標位置（D07 的 depth 模式，模擬與實車同一份程式）。

流程（每組時間對得上的 /team/detections 與深度影像）：
1. 框中央 50% 有效深度的中位數（PinholeCamera.box_depth；深度無效或超出範圍 → 這個框不輸出）。
2. 框中心用彩色相機內參（camera_info）反投影，得到相機光學座標的點。深度必須已對齊彩色影像：
   深度影像的寬高與 camera_info 不同時報錯、整組略過（沒對齊的深度會算出錯的位置，不能默默輸出）。
3. 用影像時間查 TF：轉到 base_frame 發 /team/detections_3d（Detection3D.id 沿用 Detection2D.id），
   target_labels 內的再轉到 map_frame 發 /team/target_points（PoseArray）。查不到 TF 就不輸出。
4. 離 base_frame 原點（平面距離）小於 ignore_within_m 的點不發到 /team/target_points：
   夾在夾爪上的目標仍會被偵測到（Unity 實測），寫進 TargetMemory 會在搬運途中變成新的 SEEN 目標。
   /team/detections_3d 不受影響，對位最後一段仍拿得到距離。
5. target_labels 的框用深度換算實際高度（common.geometry.plausible_height），不在
   [min_object_height_m, max_object_height_m] 內的兩個 topic 都不發（實車擋掉被認成罐子的紅色小方塊等）。
   預設 0＝不檢查；框貼著影像上下緣時只檢查上限。
6. 實車相機的備案（預設關閉，實車設定檔打開；2026-12-13 車上彩色 camera_info 的內參是 0、深度沒對齊彩色）：
   - fallback_fx/fy/cx/cy：camera_info 的焦距是 0 時改用這組內參（影像寬高仍用 camera_info 的）。
   - depth_camera_info_topic 非空字串時做軟體對齊：用深度相機的內參與 TF（深度 frame → 彩色 frame）
     把深度影像換到彩色視角（common.geometry.register_depth）。空字串＝深度已對齊彩色（模擬 S16）。

深度編碼：16UC1 是 mm、32FC1 是 m，其他編碼拒絕。
點在物體朝向相機的表面上，不是物體中心（鋁罐約差一個半徑）；需要時再加補償。

尚未在模擬驗證：模擬的深度（S16）、base_link→相機 TF（相機外參）、map→odom（AMCL）都還沒有。
"""
from __future__ import annotations

import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, Pose, PoseArray
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray, Detection3D, Detection3DArray, ObjectHypothesisWithPose

from common.geometry import PinholeCamera, plausible_height, quaternion_to_matrix, register_depth


class TargetLocalizerNode(Node):
    def __init__(self) -> None:
        super().__init__("target_localizer_node")
        p = self._declare_parameters()
        if p["mode"] != "depth":
            raise RuntimeError(f"mode 只支援 depth（D07），收到 {p['mode']!r}")
        self.mode = p["mode"]
        self._p = p
        self._camera: PinholeCamera | None = None
        self._image_size: tuple[int, int] | None = None   # camera_info 的（高, 寬）
        self._depth_camera: PinholeCamera | None = None
        self._depth_to_color: tuple[np.ndarray, np.ndarray] | None = None   # 深度 frame → 彩色 frame 的 R、t
        self._fallback_logged = False
        self._tf_buffer = Buffer()
        # 獨立執行緒收 TF：callback 裡等 TF 時，同一個 executor 收不到新的 TF
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=True)

        self._det3d_pub = self.create_publisher(Detection3DArray, "/team/detections_3d", 10)
        self._points_pub = self.create_publisher(PoseArray, "/team/target_points", 10)
        self.create_subscription(CameraInfo, p["camera_info_topic"], self._on_camera_info,
                                 qos_profile_sensor_data)
        if p["depth_camera_info_topic"]:
            self.create_subscription(CameraInfo, p["depth_camera_info_topic"], self._on_depth_camera_info,
                                     qos_profile_sensor_data)
        detections = Subscriber(self, Detection2DArray, "/team/detections")
        depth = Subscriber(self, Image, p["depth_topic"], qos_profile=qos_profile_sensor_data)
        self._sync = ApproximateTimeSynchronizer([detections, depth], queue_size=10, slop=p["sync_slop_s"])
        self._sync.registerCallback(self._on_detections)
        self.get_logger().info(f"深度 {p['depth_topic']}，目標類別 {p['target_labels']}")

    def _declare_parameters(self) -> dict:
        defaults = {
            "mode": "depth",
            "depth_topic": "/camera/depth/image_raw",        # 待確認：E01（實車對齊深度）、S16（模擬）
            "camera_info_topic": "/camera/color/camera_info",
            "base_frame": "base_link",
            "map_frame": "map",
            "target_labels": ["purple_panda_figure"],        # 發到 /team/target_points 的類別
            "min_depth_m": 0.15,                             # 初值；E01 查相機最近可量距離
            "max_depth_m": 4.0,
            "sync_slop_s": 0.1,                              # 偵測與深度的時間差上限
            "tf_timeout_s": 0.1,
            "ignore_within_m": 0.0,                         # 夾爪範圍；0 表示不過濾（S13、M02 實測後在設定檔給）
            "min_object_height_m": 0.0,                     # 目標的實際高度範圍；0 表示那一邊不檢查（實車在設定檔給）
            "max_object_height_m": 0.0,
            "fallback_fx": 0.0,                             # camera_info 焦距是 0 時的備用內參（px）；0 表示不用
            "fallback_fy": 0.0,
            "fallback_cx": 0.0,
            "fallback_cy": 0.0,
            "depth_camera_info_topic": "",                  # 非空：深度沒對齊彩色，用這個內參與 TF 做軟體對齊
            "register_stride": 2,                           # 軟體對齊每幾個深度像素取一個
        }
        return {name: self.declare_parameter(name, value).value for name, value in defaults.items()}

    def _on_camera_info(self, msg: CameraInfo) -> None:
        k = msg.k
        if k[0] > 0 and k[4] > 0:
            self._camera = PinholeCamera(fx=k[0], fy=k[4], cx=k[2], cy=k[5])
        elif self._p["fallback_fx"] > 0 and self._p["fallback_fy"] > 0:
            self._camera = PinholeCamera(fx=self._p["fallback_fx"], fy=self._p["fallback_fy"],
                                         cx=self._p["fallback_cx"], cy=self._p["fallback_cy"])
            if not self._fallback_logged:
                self._fallback_logged = True
                self.get_logger().warning(f"camera_info 的焦距是 0，改用備用內參 {self._camera}")
        else:
            self.get_logger().warning("camera_info 的焦距 ≤ 0，略過", throttle_duration_sec=5.0)
            return
        self._image_size = (int(msg.height), int(msg.width))

    def _on_depth_camera_info(self, msg: CameraInfo) -> None:
        k = msg.k
        if k[0] <= 0 or k[4] <= 0:
            self.get_logger().warning("深度 camera_info 的焦距 ≤ 0，略過", throttle_duration_sec=5.0)
            return
        self._depth_camera = PinholeCamera(fx=k[0], fy=k[4], cx=k[2], cy=k[5])

    def _register(self, depth_m: np.ndarray, depth_frame: str, color_frame: str) -> np.ndarray | None:
        """軟體對齊到彩色視角；還沒有深度內參或 TF 時回傳 None。兩顆鏡頭固定在一起，TF 只查一次。"""
        if self._depth_camera is None:
            self.get_logger().warning("還沒收到深度 camera_info，略過", throttle_duration_sec=5.0)
            return None
        if self._depth_to_color is None:
            try:
                tf = self._tf_buffer.lookup_transform(color_frame, depth_frame, Time())
            except TransformException as error:
                self.get_logger().warning(f"查不到 {depth_frame} → {color_frame}：{error}", throttle_duration_sec=5.0)
                return None
            r, q = tf.transform.translation, tf.transform.rotation
            self._depth_to_color = (quaternion_to_matrix(q.x, q.y, q.z, q.w), np.array([r.x, r.y, r.z]))
        rotation, translation = self._depth_to_color
        return register_depth(depth_m, self._depth_camera, self._camera, rotation, translation,
                              self._image_size, self._p["register_stride"])

    def _on_detections(self, dets: Detection2DArray, depth_msg: Image) -> None:
        if self._camera is None:
            self.get_logger().warning("還沒收到 camera_info，略過", throttle_duration_sec=5.0)
            return
        try:
            depth_m = _depth_to_m(depth_msg)
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)
            return
        # 用彩色影像的 frame：點是用彩色相機內參反投影的（深度已對齊彩色，或在這裡用軟體對齊）
        frame = dets.header.frame_id or depth_msg.header.frame_id
        if self._p["depth_camera_info_topic"]:
            depth_m = self._register(depth_m, depth_msg.header.frame_id, frame)
            if depth_m is None:
                return
        if depth_m.shape != self._image_size:   # 軟體對齊的輸出也要過這一關
            h, w = depth_m.shape
            self.get_logger().error(f"深度影像 {w}×{h} 與 camera_info {self._image_size[1]}×{self._image_size[0]} "
                                    "大小不同（深度沒對齊彩色？），略過", throttle_duration_sec=5.0)
            return
        out3d = Detection3DArray()
        out3d.header.stamp = dets.header.stamp
        out3d.header.frame_id = self._p["base_frame"]
        points = PoseArray()
        points.header.stamp = dets.header.stamp
        points.header.frame_id = self._p["map_frame"]
        for det in dets.detections:
            if not det.results:
                continue
            cx, cy = det.bbox.center.position.x, det.bbox.center.position.y
            hw, hh = det.bbox.size_x / 2.0, det.bbox.size_y / 2.0
            d = PinholeCamera.box_depth(depth_m, (cx - hw, cy - hh, cx + hw, cy + hh),
                                        self._p["min_depth_m"], self._p["max_depth_m"])
            if d is None:
                continue
            is_target = det.results[0].hypothesis.class_id in self._p["target_labels"]
            if is_target and not plausible_height(cy - hh, cy + hh, float(self._image_size[0]), d, self._camera.fy,
                                                  self._p["min_object_height_m"], self._p["max_object_height_m"]):
                continue
            optical = PointStamped()
            optical.header.stamp = dets.header.stamp
            optical.header.frame_id = frame
            optical.point.x, optical.point.y, optical.point.z = self._camera.deproject(cx, cy, d)
            in_base = self._transform(optical, self._p["base_frame"])
            if in_base is None:
                continue
            out3d.detections.append(_to_detection3d(out3d.header, det, in_base.point))
            near = math.hypot(in_base.point.x, in_base.point.y) < self._p["ignore_within_m"]
            if is_target and not near:
                in_map = self._transform(optical, self._p["map_frame"])
                if in_map is not None:
                    pose = Pose()
                    pose.position = in_map.point
                    pose.orientation.w = 1.0
                    points.poses.append(pose)
        if not self.context.ok():
            return   # 處理途中按了 Ctrl+C：context 已關閉，publish 會丟 RCLError
        self._det3d_pub.publish(out3d)
        if points.poses:
            self._points_pub.publish(points)

    def _transform(self, point: PointStamped, target_frame: str) -> PointStamped | None:
        try:
            tf = self._tf_buffer.lookup_transform(target_frame, point.header.frame_id,
                                                  Time.from_msg(point.header.stamp),
                                                  timeout=Duration(seconds=self._p["tf_timeout_s"]))
        except TransformException as error:
            self.get_logger().warning(f"查不到 TF {point.header.frame_id} → {target_frame}：{error}",
                                      throttle_duration_sec=5.0)
            return None
        return do_transform_point(point, tf)


def _depth_to_m(msg: Image) -> np.ndarray:
    """sensor_msgs/Image → H×W 的公尺陣列（不需要 cv_bridge）。"""
    if msg.encoding in ("16UC1", "mono16"):
        dtype, scale = np.uint16, 0.001
    elif msg.encoding == "32FC1":
        dtype, scale = np.float32, 1.0
    else:
        raise ValueError(f"不支援的深度編碼 {msg.encoding!r}（只接受 16UC1 的 mm 或 32FC1 的 m）")
    data = np.frombuffer(bytes(msg.data), dtype=np.dtype(dtype).newbyteorder(">" if msg.is_bigendian else "<"))
    per_row = msg.step // np.dtype(dtype).itemsize
    if per_row < msg.width or data.size < per_row * msg.height:
        raise ValueError(f"深度影像大小不符：{msg.width}×{msg.height}，step {msg.step}，{len(msg.data)} bytes")
    return data[: per_row * msg.height].reshape(msg.height, per_row)[:, : msg.width].astype(np.float64) * scale


def _to_detection3d(header, det, point: Point) -> Detection3D:
    out = Detection3D()
    out.header = header
    out.id = det.id
    out.bbox.center.position = point
    out.bbox.center.orientation.w = 1.0
    hyp = ObjectHypothesisWithPose()
    hyp.hypothesis = det.results[0].hypothesis
    hyp.pose.pose.position = point
    hyp.pose.pose.orientation.w = 1.0
    out.results.append(hyp)
    return out


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = TargetLocalizerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
        # 關閉途中 callback 才丟的錯（例如 publish 時 context 剛好失效）：已經在結束，不印 traceback
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
