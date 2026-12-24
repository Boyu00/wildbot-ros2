# D43　深度記憶的清除（實車；預設關）

- 狀態：提議（組員 B 要求「更新新的、清除舊的」，2026-12-19）。**預設關閉，沒有實車驗證，離線也沒能證明安全**
- 受影響路徑：common/obstacles.py（`DepthMemory.clear_seen`）、ros2/wildbot_team_ros/wildbot_team_ros/depth_memory_node.py、ros2/wildbot_team_ros/launch/mapping.launch.py（`depth_clear`）、diagrams/class_*.puml、tests/test_depth_memory.py

## 決定

- `DepthMemory.clear_seen(origin, points, stamp)`：對每個已確認的格，在 `clear_heights_m`（預設 0.07、0.16 m）朝它看過去，取視線上（夾角 ≤ 2°）的深度點。有點落在格的距離 ±0.12 m 內＝還在，連續次數歸零；視線前方沒有擋住的點、格後面至少 3 個點＝這次「看穿」；連續 `clear_min_misses`（相隔 ≥ `min_interval_s`）次才移除。被擋住、沒有深度、格在 0.3–2.0 m 範圍外都不算證據。`clear_min_misses` 0＝停用。
- `DepthMemoryNode` 對記憶做（D44 之後只剩 map 一份；下面重放評估的 odom 數字是 D42 的 odom 記憶，現已移除）；啟動檔 `depth_clear:=true` 才把 `clear_min_misses` 設 3，**預設 false**。

## 為什麼預設關（第五趟 bag 全程重放，`docs/data/2026-12-19_N01_第五趟膨脹帶讀錯topic/analysis/`）

- 單元測試 11 項通過（含被擋住、沒資料、一次擊中重置、矮障礙、區間過短等負對照）。
- 重放評估（`depth_clear_diag.py`、`clear_local_support.py`，圖 `depth_clear_why_not.png`）：odom 記憶清除 3 次／0.12 m／2° 共清掉 352 格。
  - **移除當下沒有任何雷射支持的 289 格（82%）**：圖上是貼在牆與障礙旁邊、平移約 0.2 m 的整片舊複製——odom 會漂移（這趟 map→odom 總位移 0.69 m），固定在 odom 的記憶跟著漂移的位置離開現在感測器看到的位置。清除正是在處理這個。
  - **移除當下 15 cm 內雷射看得到東西的 63 格（18%）**：雷射只掃 0.29 m 高的平面，看不到低矮障礙，這 63 格是不是真障礙沒有真值，不能說安全；且 120 s 之後越來越多（48／182）。
- **我第一次的評估是錯的**：用整趟累積的雷射當真值，把 346／352 判成「真障礙被砍」（保留率 75.7%）。累積的雷射被同一個 odom 漂移糊開，舊位置也被「支持」。改用移除當下的雷射才是 289／63。兩個基準都有缺陷（累積＝糊、即時＝看不到低矮與被擋住的），只靠重放無法證明清除安全。
- 誤清低矮障礙會讓車撞上去（不安全），沒清則只是 collision ahead 停下（安全），所以預設關。

## 對 D42 的修正

- D42 說局部 costmap 讀 odom 座標記憶「不會有殘影」不完全對：它沒有 SLAM 修正造成的複製，但 odom 本身漂移，固定在 odom 的記憶仍會留下平移的舊複製（上面的 289 格）。D42 少了約 2.8 倍的重複標記，不是零殘影。

## 限制與風險

- 重放只有第五趟一趟；沒有量清除在深度資料不好（暗色物體、遠處）時的行為。
- 清除要用到深度點的所有高度，subsample 12，單格評估 ≈ 數百格 × 8 千點，沒量實車 CPU。
- 下一步：實車開 `depth_clear:=true` 一趟，比對 `/team/depth_memory_odom` 與局部 costmap 的 collision ahead、有沒有撞到矮障礙。
