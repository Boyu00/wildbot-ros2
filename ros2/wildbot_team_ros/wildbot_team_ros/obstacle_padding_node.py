"""把 /map 上孤立的小障礙加寬後發布 /team/padded_map，供全域 costmap 的靜態層讀（決策 D19；負責：B）。

只讀 slam_toolbox 的 /map，不讀任何 Unity 真值；/map 本身與存檔的地圖不變。
"""
from __future__ import annotations

import copy

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from common.coverage import Grid
from common.obstacles import ObstaclePadder

_LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ObstaclePaddingNode(Node):
    def __init__(self) -> None:
        super().__init__("obstacle_padding_node")
        max_size_m = self.declare_parameter("max_size_m", 0.8).value
        pad_m = self.declare_parameter("pad_m", 0.09).value
        self._padder = ObstaclePadder(max_size_m, pad_m)
        self._halo = (self.declare_parameter("halo_core_m", 0.35).value, self.declare_parameter("halo_radius_m", 0.60).value,
                      self.declare_parameter("halo_peak", 90).value, self.declare_parameter("halo_scaling", 8.0).value,
                      self.declare_parameter("halo_min_cells", 6).value)
        # 膨脹帶的來源（D39）：costmap＝全域 costmap 的 lethal 格（含深度看到的障礙）；map＝/map 的占據格
        self._halo_source = self.declare_parameter("halo_source", "costmap").value
        # 小障礙的大小改看雷射地圖（D45）：深度把角錐底座加進 costmap 後連通塊會超過 max_size_m，被當成牆而沒有膨脹帶
        self._halo_size_from_map = self.declare_parameter("halo_size_from_map", True).value
        self._laser: Grid | None = None            # 最近一次 /map 的占據格（與 padded_map 同幾何）
        # 膨脹帶要和 /team/padded_map 同一個幾何（原點、大小）發布，而且每次都發（D39）：全域 costmap 的 StaticLayer
        # 收到幾何不同的地圖會把整張 costmap 調整大小並清掉其他靜態層；SLAM 地圖長大或原點變動時主 costmap 也會調整大小、
        # 清空膨脹帶那一層，所以不能「內容沒變就不重發」。
        self._like: Grid | None = None             # 最近一次 /map（＝padded_map）的幾何
        self._like_msg: OccupancyGrid | None = None
        self._lethal: Grid | None = None           # 最近一次全域 costmap 的 lethal 格
        self._pub = self.create_publisher(OccupancyGrid, "/team/padded_map", _LATCHED)
        self._halo_pub = self.create_publisher(OccupancyGrid, "/team/obstacle_halo", _LATCHED)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, _LATCHED)
        if self._halo_source == "costmap":
            self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, 1)

    def _on_map(self, msg: OccupancyGrid) -> None:
        info = msg.info
        data = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        grid = Grid(data, info.resolution, info.origin.position.x, info.origin.position.y)
        self._laser = Grid(np.where(data >= 50, 100, 0).astype(np.int16), info.resolution,
                           info.origin.position.x, info.origin.position.y)
        self._like = Grid(np.zeros((info.height, info.width), dtype=np.int16), info.resolution,
                          info.origin.position.x, info.origin.position.y)
        self._like_msg = OccupancyGrid()
        self._like_msg.header, self._like_msg.info = copy.deepcopy(msg.header), copy.deepcopy(msg.info)
        if self._halo_source == "map":
            self._publish_halo(grid)
        msg.data = self._padder.pad(grid).data.ravel().tolist()
        self._pub.publish(msg)
        if self._halo_source == "costmap" and self._lethal is not None:
            self._publish_halo(self._lethal)        # padded_map 之後立刻補膨脹帶：主 costmap 剛調整大小時它那一層是空的

    def _on_costmap(self, msg: OccupancyGrid) -> None:
        info = msg.info
        data = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        lethal = np.where(data >= 100, 100, 0).astype(np.int16)        # 99（inscribed）以下不算障礙本體；膨脹帶的值 ≤ 98 不會回灌
        self._lethal = Grid(lethal, info.resolution, info.origin.position.x, info.origin.position.y)
        self._publish_halo(self._lethal)

    def _publish_halo(self, grid: Grid) -> None:
        """依 grid 的孤立小障礙算膨脹帶，對到 padded_map 的幾何後發布（每次都發）。還沒有 /map 就不發。"""
        if self._like is None or self._like_msg is None:
            return
        core, radius, peak, scaling, min_cells = self._halo
        aligned = self._padder.regrid(grid, self._like)
        size_ref = self._laser if self._halo_size_from_map and self._halo_source == "costmap" else None
        data = self._padder.halo(aligned, core, radius, peak, scaling, min_cells, size_ref).data.astype(np.int8)
        halo = OccupancyGrid()
        halo.header, halo.info = self._like_msg.header, self._like_msg.info
        halo.data = data.ravel().tolist()
        self._halo_pub.publish(halo)


def main() -> None:
    rclpy.init()
    node = ObstaclePaddingNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
