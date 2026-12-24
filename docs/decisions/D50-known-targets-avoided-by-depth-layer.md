# D50　目標記憶放在 MissionNode；已知目標不另設 costmap 層，由深度層避讓

- 狀態：採用（2026-12-23，組員 B 決定；取代 D08）
- 受影響路徑：common/world.py、common/mission/runner.py、ros2/wildbot_team_ros/wildbot_team_ros/mission_node.py、ros2/wildbot_team_ros/config/nav2_params.yaml、diagrams/component_*.puml

## 決定

- `TargetMemory` 由 `MissionNode` 持有，任務狀態只有一份。合併半徑 0.15 m；負對照：相距 0.2 m 的兩個目標不可合併。（沿用 D08）
- 已送回的目標標成 `DELIVERED`，不再選為目標。（沿用 D08）
- costmap 不設目標層。地上的罐子由深度障礙層標記（[D17](D17-low-obstacles-depth.md)，預設開啟見 [D31](D31-depth-default-on.md)；高度與距離範圍在 `nav2_params.yaml` 的 `depth_layer`）。
- `/team/target_cloud` 照舊發布（不含目前目標、含已送回的），只供 RViz 與 rosbag 除錯，不影響導航。

## 理由

- LiDAR 掃描平面離地約 0.30 m（實車與模擬相同），高於鋁罐（約 12 cm），掃不到罐子。D08 因此要另設目標層；之後深度層預設開啟，罐子的高度在它的標記範圍內，而且只標不清，相機轉開後標記仍在。
- 目標層只會多避開相機還沒標到、或 `RECOVERY` 清除後還沒重新看到的罐子。
- 代價較大：偵測的假目標會變成假障礙。2026-12-20 實車曾把同一罐記成 11 個目標，全部標記可能堵住路。
- D08 的目標層從未接上（`nav2_params.yaml` 沒有任何一層讀 `/team/target_cloud`），所以這條決策不改變目前的導航行為。

## 代價與待確認

- 深度層沒看到的罐子仍可能被撞倒。送回時的盲走不經 Nav2，也不避讓。
- `depth_obstacles:=false` 時沒有任何東西會避開罐子。
- 還沒有實測導航途中經過非目標罐子的情況。實車若常撞倒罐子，再新開決策接上目標層，並先處理假目標。
