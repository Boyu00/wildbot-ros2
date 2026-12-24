"""把看過多次的深度障礙定期發布成 /team/depth_memory，供全域 costmap 的 depth_layer 讀（決策 D17；負責：B）。

另把記住的格子疊到 /map 上發布 /team/nav_map，供 save_map.sh 存成規劃用地圖。

同一批記憶另外發布 /team/depth_memory_grid（D44）：以車為中心的一塊 map 座標占據格網（記憶格 100、其餘 0），
給**局部** costmap 的取代式層（StaticLayer）讀。局部 costmap 在 odom 座標，ObstacleLayer 標過的格子不會自己消失，
map 座標的記憶每次 SLAM 修正後轉到不同的 odom 位置再標一次，舊的留成殘影（第五趟：lethal 格 14–47% 沒有現在的感測支持）；
StaticLayer 每次整張取代，並用最新的 map→odom 轉換，深度障礙隨 SLAM 修正對齊、舊位置不殘留。全域 costmap 仍讀點雲 /team/depth_memory。

記憶要能清除（D43）：每個影格把所有深度點（不分高度、每 clear_subsample 個取一個）交給 DepthMemory.clear_seen，
視線穿過已確認的格、連續 clear_min_misses 次打到更遠處就移除（SLAM 修正留下的舊的一批、被搬走的物體）；
被擋住、沒有深度資料、還看得到的不清。clear_min_misses 0＝停用。

輸入 /team/depth_cloud（相機座標），用 TF 轉到 map 後依高度與距離過濾。高度與距離門檻由
mapping.launch.py 從 nav2_params.yaml 的全域 depth_layer 讀出傳入，不在別處重複定義。
輸出是 map 座標、原點在地圖原點，所以 costmap 端對這個來源不能再做距離過濾。
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from common.coverage import Grid
from common.obstacles import DepthMemory

_MARK_Z_M = 0.1          # 發布點的高度：只要落在 depth_layer 的高度範圍內即可
_STATUS_PERIOD_S = 20.0
_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
_TF_RETRY_S = 0.05        # 深度影格常比同一時間的 TF 早到，排隊等 TF
_TF_WAIT_S = 1.0          # 等超過這麼久仍查不到就丟掉該影格


def _rotation_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class DepthMemoryNode(Node):
    def __init__(self) -> None:
        super().__init__("depth_memory_node")
        resolution_m = self.declare_parameter("resolution_m", 0.05).value
        min_hits = self.declare_parameter("min_hits", 3).value
        min_interval_s = self.declare_parameter("min_interval_s", 0.5).value
        publish_period_s = self.declare_parameter("publish_period_s", 1.0).value
        # 沒有預設值：要和 nav2_params.yaml 的全域 depth_layer 一致，缺了就啟動失敗。
        self._min_height_m, self._max_height_m, self._min_range_m, self._max_range_m = (
            self._required(n) for n in ("min_height_m", "max_height_m", "min_range_m", "max_range_m"))
        self._frame = "map"
        self._robot_frame = self.declare_parameter("robot_frame", "base_link").value
        # 沒有預設值：由 mapping.launch.py 從局部 costmap 的大小算（D44），缺了就啟動失敗。
        self._grid_half_size_m = self._required("grid_half_size_m")
        # 位姿限制（D41）預設關閉：第四趟 bag 重放，開了會讓真障礙群的確認率掉到 72%（車被困時看不到不同位置）。
        min_move_m = self.declare_parameter("min_move_m", 0.0).value
        min_turn_rad = self.declare_parameter("min_turn_rad", 0.0).value
        clear_misses = int(self.declare_parameter("clear_min_misses", 0).value)
        self._clear_subsample = max(1, int(self.declare_parameter("clear_subsample", 12).value))
        clear = dict(clear_min_misses=clear_misses,
                     clear_angle_rad=math.radians(float(self.declare_parameter("clear_angle_deg", 2.0).value)),
                     clear_margin_m=float(self.declare_parameter("clear_margin_m", 0.12).value),
                     clear_min_beyond=int(self.declare_parameter("clear_min_beyond", 3).value))
        self._memory = DepthMemory(resolution_m, min_hits, min_interval_s, min_move_m, min_turn_rad, **clear, **self._clear_range())
        self._cleared = 0
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._pending: deque[PointCloud2] = deque()
        self._frames = 0
        self._tf_failures = 0
        self._pub = self.create_publisher(PointCloud2, "/team/depth_memory", 1)
        self._grid_pub = self.create_publisher(OccupancyGrid, "/team/depth_memory_grid", _LATCHED)
        self._map: OccupancyGrid | None = None
        self._map_pub = self.create_publisher(OccupancyGrid, "/team/nav_map", _LATCHED)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, _LATCHED)
        self.create_subscription(PointCloud2, "/team/depth_cloud", self._on_cloud, qos_profile_sensor_data)
        self.create_timer(_TF_RETRY_S, self._process_pending)
        self.create_timer(publish_period_s, self._publish)
        self.create_timer(_STATUS_PERIOD_S, self._log_status)

    def _clear_range(self) -> dict:
        """清除用的高度與距離：和確認用的同一組門檻（由 nav2_params.yaml 帶入）；視線高度取下緣略上與中段，矮障礙也算碰到。"""
        low = self._min_height_m + 0.02
        return dict(clear_heights_m=(low, 0.5 * (self._min_height_m + self._max_height_m)),
                    clear_min_range_m=self._min_range_m, clear_max_range_m=self._max_range_m)

    def _required(self, name: str) -> float:
        value = self.declare_parameter(name, float("nan")).value
        if not np.isfinite(value):
            raise RuntimeError(f"缺少參數 {name}（由 mapping.launch.py 從 nav2_params.yaml 帶入）")
        return float(value)

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = msg

    def _publish_nav_map(self) -> None:
        # 一個深度影格都沒處理過就不發布：否則 save_map.sh 會把沒有任何低矮障礙的圖當成 _nav 存下來。
        if self._map is None or not self._frames:
            return
        info = self._map.info
        data = np.asarray(self._map.data, dtype=np.int8).reshape(info.height, info.width)
        merged = self._memory.merge(Grid(data, info.resolution, info.origin.position.x, info.origin.position.y))
        out = OccupancyGrid(header=self._map.header, info=info)
        out.data = merged.data.ravel().tolist()
        self._map_pub.publish(out)

    def _on_cloud(self, msg: PointCloud2) -> None:
        self._pending.append(msg)

    def _process_pending(self) -> None:
        while self._pending:
            msg = self._pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            try:
                tf = self._tf.lookup_transform(self._frame, msg.header.frame_id, stamp).transform
            except TransformException as error:
                if (self.get_clock().now() - stamp).nanoseconds * 1e-9 < _TF_WAIT_S:
                    return
                self._tf_failures += 1
                self.get_logger().warn(f"查不到 TF，丟掉這個深度影格：{error}", throttle_duration_sec=10.0)
            else:
                self._add(msg, stamp, tf)
            self._pending.popleft()

    def _add(self, msg: PointCloud2, stamp: Time, tf) -> None:
        self._frames += 1
        points = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
        distance = np.linalg.norm(points, axis=1)
        points = points[(distance >= self._min_range_m) & (distance <= self._max_range_m)]
        stamp_s = stamp.nanoseconds * 1e-9
        r, t = tf.rotation, tf.translation
        rotation = _rotation_matrix(r.x, r.y, r.z, r.w)
        world = points @ rotation.T + (t.x, t.y, t.z)
        keep = (world[:, 2] >= self._min_height_m) & (world[:, 2] <= self._max_height_m)
        forward = rotation[:, 2]                                  # 相機光軸在該座標的方向
        self._memory.add(world[keep, :2], stamp_s, (t.x, t.y, float(np.arctan2(forward[1], forward[0]))))
        self._cleared += self._memory.clear_seen(np.array([t.x, t.y, t.z]), world[::self._clear_subsample], stamp_s)

    def _publish(self) -> None:
        self._publish_nav_map()
        self._publish_grid()
        cells = self._memory.confirmed()
        if not len(cells):
            return
        header = Header(frame_id=self._frame, stamp=self.get_clock().now().to_msg())
        points = np.column_stack([cells, np.full(len(cells), _MARK_Z_M)]).astype(np.float32)
        self._pub.publish(point_cloud2.create_cloud_xyz32(header, points))

    def _publish_grid(self) -> None:
        """/team/depth_memory_grid（D44）：以車為中心的視窗。查不到車的位置就不發布（沿用上一份，不清空）。"""
        try:
            pose = self._tf.lookup_transform(self._frame, self._robot_frame, Time()).transform.translation
        except TransformException as error:
            self.get_logger().warn(f"查不到 {self._frame}←{self._robot_frame}，這次不發布深度記憶格網：{error}",
                                   throttle_duration_sec=10.0)
            return
        grid = self._memory.window(pose.x, pose.y, self._grid_half_size_m)
        out = OccupancyGrid()
        out.header = Header(frame_id=self._frame, stamp=self.get_clock().now().to_msg())
        out.info.resolution = float(grid.resolution_m)
        out.info.width, out.info.height = int(grid.data.shape[1]), int(grid.data.shape[0])
        out.info.origin.position.x, out.info.origin.position.y = float(grid.origin_x_m), float(grid.origin_y_m)
        out.info.origin.orientation.w = 1.0
        out.data = grid.data.ravel().tolist()
        self._grid_pub.publish(out)

    def _log_status(self) -> None:
        self.get_logger().info(f"深度影格 {self._frames} 個（TF 失敗 {self._tf_failures} 個），"
                               f"記住 {len(self._memory.confirmed())} 格，"
                               f"累計清掉 {self._cleared} 格")


def main() -> None:
    rclpy.init()
    node = DepthMemoryNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
