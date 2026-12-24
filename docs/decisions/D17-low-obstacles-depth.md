# D17　低矮障礙：深度點雲進 costmap 專用障礙層

- 狀態：採用（C 於 PR #14 審查同意，2026-12-11）；「`depth_obstacles` 預設關閉」一項已被 D31 取代
- 受影響路徑：ros2/wildbot_team_ros/config/nav2_params.yaml、launch/mapping.launch.py、bringup.launch.py、ros2/docker/

## 決定

- 雷射平面看不到的低矮障礙，用深度相機補：`depth_image_proc` 的 `point_cloud_xyz`（官方套件）把對齊深度圖轉成 PointCloud2 `/team/depth_cloud`，送進 local 與 global costmap 中**只有這個來源**的 `ObstacleLayer`（和雷射分開，避免雷射的清除把低處標記清掉）。
- 這一層只影響 costmap，不進 slam_toolbox 的地圖；SLAM 仍只用 `/scan`。
- 模擬與實車同一份設定（D10）。模擬的深度由 S16 提供；沒有深度 topic 時這一層沒有資料，不影響其他功能，深度節點由 launch 參數 `depth_obstacles` 控制，預設關閉。

- 建圖存檔時另存 `<名稱>_nav`（`/map` 加上記住的深度障礙，`depth_memory_node` 發布 `/team/nav_map`）供任務時路徑規劃；定位（AMCL）仍用雷射地圖，避免掃描對不上。橋面在 `_nav` 地圖上不可走，上橋要由過橋行為直接控制。任務時由 `navigation.launch.py` 另起 `nav_map_server` 發布 `_nav` 為 `/team/nav_map`，全域 costmap 靜態層讀它；沒有 `_nav` 檔就啟動失敗。
- 全域 costmap 會在地圖尺寸改變與恢復行為清除時忘掉標記，這兩者是 Nav2 的標準行為，保留不改。另由 `depth_memory_node` 記住「同一格在 3 個相隔至少 0.5 s 的影格看到」的深度障礙（map 座標），每 1 s 以 `/team/depth_memory` 重送，作為全域 `depth_layer` 的第二個來源。local costmap 不變。
  - 代價：記住的格子不會移除，誤標會留到節點重啟；SLAM 事後修正地圖時，記住的座標不跟著移動。

## 理由

- Task1_Panda 的橋（`Assets/Models/bridge`，長 2.00 m、寬 0.83 m）中段高約 0.34 m，兩端各約 0.5 m 只有約 0.13 m，低於雷射平面（模擬 0.29 m、實車約 0.23 m）。建圖時地圖只有橋中段約 1 m，Nav2 把橋端當空地，兩次試跑中一次車頂到橋端卡住 40 s（`docs/test_log.md`，2026-12-10）。
- 實車 LiDAR 若在相近高度，也會看不到橋端，所以不能只在模擬降低雷射高度。

- 重置的依據：Nav2 1.3.14 原始碼中，地圖尺寸改變時 `LayeredCostmap::resizeMap` 讓每一層重建（`Costmap2D::resizeMap` 會清空）；`clear_entirely_*` 重置所有層，沒有排除單一層的參數。官方預設行為樹 `navigate_to_pose_w_replanning_and_recovery.xml` 同樣會清全域 costmap。

## 待確認

- 深度 topic 名稱、相機高度與俯仰、視角、最近有效距離：E01 實測、S16 實作。這些決定 `min_obstacle_height`／`max_obstacle_height`、地面怎麼濾掉、相機看不到的側邊與後方怎麼辦。
- `depth_image_proc` 要進 Dockerfile（C，E03）。
- 相機只看前方：原地轉與倒車時側後方的低處障礙仍看不到，是否夠用待試。

## 深度來源要提供的介面（S16 與實車都一樣）

PR #10（S16）提供 `/camera/depth/image_raw`、`/camera/depth/camera_info` 與相機靜態 TF，介面相符。

- 對齊彩色的深度圖（`16UC1`，單位 mm；無效值 0），topic 名稱用 launch 參數 `depth_image_topic` 指定。
- 同一層的 `camera_info`（例如深度圖是 `/camera/depth/image_raw`，就要有 `/camera/depth/camera_info`；`image_transport` 的慣例）。
- TF：`base_link` → 深度圖 `header.frame_id`（光學座標）。
- 啟動：`mapping.launch.py … depth_obstacles:=true depth_image_topic:=<topic>`。預設 `false`，等有深度來源再打開。

## 目前驗證到哪裡

用 S16 的 Unity 深度、車靜止：橋低端有進 local costmap（`docs/test_log.md`，2026-12-10）。深度層的 `obstacle_min_range` 設 0.3 m，濾掉車自己的夾爪。深度層改為 `clearing: False`：`clearing: True` 時 costmap 裡看到底部的角錐致命區寬約 0.7 m，之後縮回 0.45 m（雷射切面），底部被越過角錐的視線清掉（bag 分析 2026-12-10）。代價是誤標不會自己消失；改後尚未實跑驗證。

**沒有**測過：實際行駛避開橋端、global costmap、離開視野後標記的清除、其他手臂姿勢（夾爪或手上的鋁罐超過 0.3 m 會被當障礙）、實車深度。點雲實收約 1–2 Hz，低於 S16 的 5 Hz，原因未查。

## 來源

[Nav2 Obstacle Layer](https://docs.nav2.org/configuration/packages/costmap-plugins/obstacle.html)、[depth_image_proc](https://docs.ros.org/en/jazzy/p/depth_image_proc/)；容器內 `apt-get install ros-jazzy-depth-image-proc`（5.0.13）與 `ros2 pkg executables depth_image_proc`（2026-12-10，有 `point_cloud_xyz_node`）
