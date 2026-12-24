"""KeyframeRecorderNode（B，S19）：建圖時存彩色＋深度影格與起始位姿，供 tools/find_landmarks.py 離線辨識。

- 彩色與深度時間對得上、且車子比上次存的位姿移動或轉動超過 configs/landmarks.yaml 的門檻才存。
- 相機位姿用影像時間查 map → 影像 frame 的 TF；查不到就不存。
- 第一次查到 map → base_link 就存成 home.json，所以要從起始區啟動建圖。
- 實車（2026-12-13 查）：深度 1280×800 沒有對齊彩色 1280×720，彩色 camera_info 的內參是 0。
  depth_camera_info_topic 非空時用深度內參與 TF（深度 frame → 彩色 frame）軟體對齊（common.geometry.register_depth，
  和 TargetLocalizerNode 同一份），存下來的深度一律是彩色大小；fallback_f* 非 0 時，彩色內參讀到 0 就用備用值。
"""
from __future__ import annotations

import io
import math
from pathlib import Path

import numpy as np
import rclpy
import yaml
from PIL.Image import open as Image_open
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from tf2_ros import Buffer, TransformException, TransformListener

import common
from common.geometry import PinholeCamera, quaternion_to_matrix, register_depth
from common.landmarks import Keyframe, KeyframeStore, LandmarkParams
from common.types import Pose2D


class KeyframeRecorderNode(Node):
    def __init__(self) -> None:
        super().__init__("keyframe_recorder_node")
        p = {name: self.declare_parameter(name, value).value for name, value in {
            "keyframe_dir": "",
            "landmarks_config": "configs/landmarks.yaml",       # 相對路徑以 repo 根目錄為準
            "image_topic": "/camera/color/image_raw/compressed",
            "depth_topic": "/camera/depth/image_raw",
            "camera_info_topic": "/camera/color/camera_info",
            "base_frame": "base_link",
            "map_frame": "map",
            "depth_camera_info_topic": "",      # 非空：深度沒對齊彩色，存之前先軟體對齊
            "register_stride": 1,               # 對齊時每幾個深度像素取一個（1＝全取，存檔不趕時間）
            "fallback_fx": 0.0, "fallback_fy": 0.0, "fallback_cx": 0.0, "fallback_cy": 0.0,   # 0＝不用備用內參
            "sync_slop_s": 0.1,
            "tf_timeout_s": 0.2,
        }.items()}
        if not p["keyframe_dir"]:
            raise RuntimeError("需要 keyframe_dir")
        config = Path(p["landmarks_config"])
        if not config.is_absolute():
            config = Path(common.__file__).resolve().parents[1] / config
        self._params = LandmarkParams.from_dict(yaml.safe_load(config.read_text(encoding="utf-8")))
        self._p = p
        self._store = KeyframeStore(p["keyframe_dir"])
        self._camera: PinholeCamera | None = None
        self._depth_camera: PinholeCamera | None = None
        self._depth_to_color: tuple[np.ndarray, np.ndarray] | None = None   # 兩顆鏡頭固定在一起，TF 只查一次
        if p["fallback_fx"] > 0 and p["fallback_fy"] > 0:
            self._fallback = PinholeCamera(p["fallback_fx"], p["fallback_fy"], p["fallback_cx"], p["fallback_cy"])
        else:
            self._fallback = None
        self._last: Pose2D | None = None
        self._home_saved = False
        self._saved = 0
        self._tf_buffer = Buffer()
        # 傳 None 讓 listener 用自己的節點：傳 self 會把整個節點交給 TF 執行緒，callback 等 TF 時就收不到 TF
        self._tf_listener = TransformListener(self._tf_buffer, None, spin_thread=True)
        self.create_subscription(CameraInfo, p["camera_info_topic"], self._on_camera_info, qos_profile_sensor_data)
        if p["depth_camera_info_topic"]:
            self.create_subscription(CameraInfo, p["depth_camera_info_topic"], self._on_depth_camera_info,
                                     qos_profile_sensor_data)
        color = Subscriber(self, CompressedImage, p["image_topic"], qos_profile=qos_profile_sensor_data)
        depth = Subscriber(self, Image, p["depth_topic"], qos_profile=qos_profile_sensor_data)
        self._sync = ApproximateTimeSynchronizer([color, depth], queue_size=10, slop=p["sync_slop_s"])
        self._sync.registerCallback(self._on_images)
        self.create_timer(0.5, self._record_home)
        self.get_logger().info(f"影格存到 {self._store.root.resolve()}")

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if msg.k[0] > 0 and msg.k[4] > 0:
            self._camera = PinholeCamera(fx=msg.k[0], fy=msg.k[4], cx=msg.k[2], cy=msg.k[5])
        elif self._fallback is not None and self._camera is None:
            self._camera = self._fallback
            self.get_logger().warning("彩色 camera_info 的內參是 0，改用備用內參（fallback_f*）")

    def _on_depth_camera_info(self, msg: CameraInfo) -> None:
        if msg.k[0] > 0 and msg.k[4] > 0:
            self._depth_camera = PinholeCamera(fx=msg.k[0], fy=msg.k[4], cx=msg.k[2], cy=msg.k[5])

    def _align(self, depth_mm: np.ndarray, depth_frame: str, color_frame: str, color_hw: tuple[int, int]):
        """深度（mm，深度相機視角）→ 彩色視角、彩色大小的 uint16 mm；還沒有深度內參或 TF 時回傳 None。"""
        if self._depth_camera is None:
            self.get_logger().warning("還沒收到深度 camera_info，不存", throttle_duration_sec=5.0)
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
        aligned_m = register_depth(depth_mm.astype(float) * 0.001, self._depth_camera, self._camera,
                                   rotation, translation, color_hw, self._p["register_stride"])
        return np.clip(np.rint(aligned_m * 1000.0), 0, 65535).astype(np.uint16)

    def _record_home(self) -> None:
        if self._home_saved:
            return
        pose = self._base_pose(Time())
        if pose is not None:
            self._store.save_home(pose)
            self._home_saved = True
            self.get_logger().info(f"起始位姿 {pose}")

    def _lookup(self, frame: str, stamp: Time):
        try:
            return self._tf_buffer.lookup_transform(self._p["map_frame"], frame, stamp,
                                                    timeout=Duration(seconds=self._p["tf_timeout_s"])).transform
        except TransformException as error:
            self.get_logger().warning(f"查不到 TF {frame} → {self._p['map_frame']}：{error}",
                                      throttle_duration_sec=5.0)
            return None

    def _base_pose(self, stamp: Time) -> Pose2D | None:
        tf = self._lookup(self._p["base_frame"], stamp)
        if tf is None:
            return None
        q = tf.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return Pose2D(tf.translation.x, tf.translation.y, yaw)

    def _on_images(self, color: CompressedImage, depth: Image) -> None:
        if self._camera is None:
            self.get_logger().warning("還沒收到 camera_info，不存", throttle_duration_sec=5.0)
            return
        if depth.encoding not in ("16UC1", "mono16"):
            self.get_logger().error(f"深度編碼要是 16UC1（mm），收到 {depth.encoding!r}", throttle_duration_sec=5.0)
            return
        stamp = Time.from_msg(color.header.stamp)
        pose = self._base_pose(stamp)
        step = self._params
        if pose is None or not KeyframeStore.should_record(self._last, pose, step.keyframe_step_m,
                                                           step.keyframe_step_rad):
            return
        color_frame = color.header.frame_id or depth.header.frame_id
        tf = self._lookup(color_frame, stamp)
        if tf is None:
            return
        dtype = np.dtype(np.uint16).newbyteorder(">" if depth.is_bigendian else "<")
        rows = np.frombuffer(bytes(depth.data), dtype).reshape(depth.height, depth.step // 2)
        depth_mm = rows[:, : depth.width].astype(np.uint16)
        if self._p["depth_camera_info_topic"]:
            with Image_open(io.BytesIO(bytes(color.data))) as jpeg:
                color_hw = (jpeg.height, jpeg.width)
            depth_mm = self._align(depth_mm, depth.header.frame_id, color_frame, color_hw)
            if depth_mm is None:
                return
        self._store.save(Keyframe(
            stamp_s=stamp.nanoseconds * 1e-9, jpeg=bytes(color.data),
            depth_mm=depth_mm, map_from_camera=_matrix(tf), camera=self._camera))
        self._last = pose
        self._saved += 1


def _matrix(tf) -> np.ndarray:
    x, y, z, w = tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w
    out = np.eye(4)
    out[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                   [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                   [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    out[:3, 3] = [tf.translation.x, tf.translation.y, tf.translation.z]
    return out


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = KeyframeRecorderNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
        # 關閉途中 callback 才丟的錯（context 剛好失效）：已經在結束
    finally:
        if node is not None:
            node.get_logger().info(f"共存了 {node._saved} 張影格")
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
