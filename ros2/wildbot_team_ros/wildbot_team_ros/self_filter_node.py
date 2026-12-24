"""把 /team/depth_cloud_raw 去掉自己的爪子與深度飛點後發布 /team/depth_cloud（決策 D27、D41；負責：B）。

飛點（深度不連續處內插出的假障礙）要在原始點雲還保有影像結構（height > 1）時濾掉：先依深度圖鄰域極差濾除
（FlyingPixelFilter），再每 stride 個像素取一個點，最後才丟掉 NaN 與爪子。flying_window＝0 停用濾除。
只影響障礙點雲；抓取目標定位直接讀深度圖，不經過這裡。查不到相機到車體的 TF 就不發布。
車在轉（含剛停下 rotation_settle_s 內）時整張不發布（RotationGate，D47）：深度時間戳延遲，轉動時投影會歪。
rotation_max_radps 0＝停用；角速度讀 rotation_odom_topic 的 twist.angular.z。
"""
from __future__ import annotations

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from common.obstacles import FlyingPixelFilter, RotationGate, SelfFilter

_BASE_FRAME = "base_rotation_center"


class SelfFilterNode(Node):
    def __init__(self) -> None:
        super().__init__("self_filter_node")
        # 沒有預設值：框只寫在 config/self_filter.yaml，缺了就啟動失敗。
        self._filter = SelfFilter(*(self._required(n) for n in ("min_x_m", "max_x_m", "half_width_m", "max_z_m")))
        window = int(self._required("flying_window"))
        self._flying = FlyingPixelFilter(window, self._required("flying_abs_m"), self._required("flying_rel")) if window else None
        self._stride = max(1, int(self._required("stride")))
        self._gate = RotationGate(self._required("rotation_max_radps"), self._required("rotation_settle_s"))
        self._gated = 0
        if self._gate.max_angular_radps > 0:
            odom_topic = self.declare_parameter("rotation_odom_topic", "/odometry/filtered").value
            self.create_subscription(Odometry, odom_topic, self._on_odom, 50)
            self.get_logger().info(f"轉動閘門（D47）：|wz| ≥ {self._gate.max_angular_radps} rad/s 或停下 "
                                   f"{self._gate.settle_s} s 內不發布深度點雲（{odom_topic}）")
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._pub = self.create_publisher(PointCloud2, "/team/depth_cloud", qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/team/depth_cloud_raw", self._on_cloud, qos_profile_sensor_data)

    def _required(self, name: str) -> float:
        value = self.declare_parameter(name, float("nan")).value
        if not np.isfinite(value):
            raise RuntimeError(f"缺少參數 {name}（在 config/self_filter.yaml）")
        return float(value)

    def _on_odom(self, msg: Odometry) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._gate.add(stamp, msg.twist.twist.angular.z)

    def _on_cloud(self, msg: PointCloud2) -> None:
        if self._gate.max_angular_radps > 0:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if not self._gate.has_data(stamp):
                self.get_logger().warning("轉動閘門沒有角速度資料，放行深度點雲", throttle_duration_sec=10.0)
            elif not self._gate.ok(stamp):
                self._gated += 1
                self.get_logger().info(f"車在轉，略過深度點雲（累計 {self._gated} 張）", throttle_duration_sec=5.0)
                return
        try:
            tf = self._tf.lookup_transform(_BASE_FRAME, msg.header.frame_id, Time()).transform
        except TransformException as error:
            self.get_logger().warning(f"查不到相機 TF，不發布深度點雲：{error}", throttle_duration_sec=10.0)
            return
        cloud = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=False)
        if self._flying is not None and msg.height > 1 and cloud.shape[0] == msg.height * msg.width:
            image = np.zeros((msg.height, msg.width), dtype=bool)
            image[::self._stride, ::self._stride] = self._flying.keep(cloud[:, 2].reshape(msg.height, msg.width))[::self._stride, ::self._stride]
            points = cloud[image.ravel()]
        else:
            if self._flying is not None:
                self.get_logger().warning("點雲沒有影像結構（height=1），跳過飛點濾除", throttle_duration_sec=30.0)
            points = cloud[np.isfinite(cloud).all(axis=1)]
        q, t = tf.rotation, tf.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        rotation = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                             [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                             [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        keep = self._filter.keep(points @ rotation.T + (t.x, t.y, t.z))
        self._pub.publish(point_cloud2.create_cloud_xyz32(msg.header, points[keep]))


def main() -> None:
    rclpy.init()
    node = SelfFilterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
