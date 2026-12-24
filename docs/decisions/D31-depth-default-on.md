# D31　深度感知預設開啟（建圖與任務）

- 狀態：採用（組員 B 決定，2026-12-17）
- 受影響路徑：ros2/wildbot_team_ros/launch/mapping.launch.py、launch/bringup.launch.py、wildbot_team_ros/_nav2_setup.py、tests/test_nav2_setup.py

## 決定

- `mapping.launch.py` 與 `bringup.launch.py` 的 `depth_obstacles` 預設都是 `true`（空字串也視為 `true`），`depth_image_topic` 預設 `/camera/depth/image_raw`。要關閉必須明確寫 `depth_obstacles:=false`。
- 取代 D17 的「`depth_obstacles` 預設關閉、等有深度來源再打開」一項；D17 其餘內容不變。

## 理由

- 2026-12-17 實車建圖第一趟漏了 `depth_obstacles:=true depth_image_topic:=…`：深度圖有看到橋尾（最近 0.22 m），但 depth_image_proc、self_filter、depth_memory 都沒啟動，深度層 0 個標記格，車直接撞上橋尾。雷射高 30 cm 看不到橋端，深度是實車建圖與過橋的必要輸入，不該靠記得加參數。
- 2026-12-17 補參數後車靜止實測：深度節點全部啟動、`depth_layer_raw` 有 117 個標記格（`docs/test_log.md`）。靜態準確度已有紀錄（正對牆深度與雷射差 1–3 cm，2026-12-15）。

## 代價與待確認

- 沒有深度來源時，`depth_image_proc` 與 costmap 深度層沒有資料；不影響其他功能（D17）。
- 實車深度沒有對齊彩色（E01）；現在用深度自己的 frame 加 TF，靜止時對得上，車動時深度記憶偏 0.2–0.5 m（D28／D29 的調查）仍未解。
- 模擬任務二、三原本不開深度，預設開後行為會變；要和舊結果比較時用 `depth_obstacles:=false`。
