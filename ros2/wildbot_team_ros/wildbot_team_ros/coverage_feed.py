"""CoverageFeed（B，S23）：把地圖、costmap、相機視角與 TF 餵給 common.coverage.CoverageSearch。

由 MissionNode 建立（傳入自己的 node），在任務迴圈每次呼叫 update()。
格網轉換與相機朝向的算法和 coverage_patrol_node 相同（D23）。
"""
from __future__ import annotations

import math

import numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from tf2_ros import Buffer, TransformException, TransformListener

from common.coverage import CoverageSearch, Grid
from common.types import Pose2D

_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def _grid(msg: OccupancyGrid) -> Grid:
    info = msg.info
    data = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
    return Grid(data, info.resolution, info.origin.position.x, info.origin.position.y)


class CoverageFeed:
    def __init__(self, node, search: CoverageSearch, *, map_frame: str, base_frame: str,
                 camera_info_topic: str) -> None:
        self._search = search
        self._map_frame = map_frame
        self._base_frame = base_frame
        self._map: Grid | None = None
        self._cost: Grid | None = None
        self._camera_frame: str | None = None
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, node)
        node.create_subscription(OccupancyGrid, "/map", self._on_map, _LATCHED)
        node.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_cost, _LATCHED)
        node.create_subscription(CameraInfo, camera_info_topic, self._on_camera_info, qos_profile_sensor_data)

    def update(self, camera_in_view: bool = True) -> None:
        """記下車與相機目前的位姿；查不到 TF 的那一項略過。

        定位還沒收斂或遺失時不要呼叫（位姿是錯的，記了就不會再去看）。
        相機被擋住時（例如夾著東西）傳 camera_in_view=False：只記車走過的位置。
        """
        try:
            t = self._buffer.lookup_transform(self._map_frame, self._base_frame, Time()).transform
        except TransformException:
            return
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self._search.observe(Pose2D(t.translation.x, t.translation.y, yaw),
                             self._camera_pose() if camera_in_view else None)

    def _camera_pose(self) -> Pose2D | None:
        if self._camera_frame is None:
            return None
        try:
            c = self._buffer.lookup_transform(self._map_frame, self._camera_frame, Time()).transform
        except TransformException:
            return None
        q = c.rotation      # 光學座標的 z 軸朝鏡頭前方
        heading = math.atan2(2 * (q.y * q.z - q.w * q.x), 2 * (q.x * q.z + q.w * q.y))
        return Pose2D(c.translation.x, c.translation.y, heading)

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = _grid(msg)
        self._push_maps()

    def _on_cost(self, msg: OccupancyGrid) -> None:
        self._cost = _grid(msg)
        self._push_maps()

    def _push_maps(self) -> None:
        if self._map is not None and self._cost is not None:
            self._search.update_maps(self._map, self._cost)

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if msg.k[0] > 0.0:
            self._search.set_fov(2.0 * math.atan(msg.width / (2.0 * msg.k[0])))
            self._camera_frame = msg.header.frame_id
