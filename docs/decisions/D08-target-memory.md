# D08　目標記憶放在 MissionNode；目標以專用 costmap 層避讓

- 狀態：已被 [D50](D50-known-targets-avoided-by-depth-layer.md) 取代（2026-12-23）
- 受影響路徑：common/world.py、ros2/wildbot_team_ros/mission_node.py、config/nav2_params.yaml

## 決定

- `TargetMemory` 由 `MissionNode` 持有，任務狀態只有一份。合併半徑 0.15 m；負對照：相距 0.2 m 的兩個目標不可合併。
- `MissionNode` 把已知目標（不含目前目標、含已送回的）以 PointCloud2 發布到 `/team/target_cloud`，送進 costmap 中只有這個來源的 ObstacleLayer；改變目標後清除 costmap。
- 已送回的目標標成 `DELIVERED`：不再選為目標，但仍放進點雲；放置點在起始區內輪替。

## 理由

LiDAR 掃描平面離地約 0.30 m（實車與模擬相同），高於鋁罐（約 12 cm），掃不到罐子。若和 `/scan` 放在同一層，雷射的清除會把罐子標記清掉。

## 待確認

無。目標層從未接上，後續見 D50。

## 來源

[Nav2 Obstacle Layer](https://docs.nav2.org/configuration/packages/costmap-plugins/obstacle.html)（2026-12-08 查閱）
