# D44　局部 costmap 的深度記憶改成「取代式」的層（實車）

- 狀態：提議（組員 B 要求「先寫決策再實作取代式深度記憶層」，2026-12-20）。取代 D42；**離線原型與 Nav2 整合測試通過，尚未實車驗證**
- 受影響路徑：common/obstacles.py（`DepthMemory.window`）、ros2/wildbot_team_ros/wildbot_team_ros/depth_memory_node.py、ros2/wildbot_team_ros/config/nav2_params.yaml、ros2/wildbot_team_ros/launch/mapping.launch.py、diagrams/class_*.puml、diagrams/component_*.puml、tests/test_depth_memory.py、tests/test_depth_memory_topics.py

## 問題

局部 costmap 在 odom 座標，深度記憶在 map 座標。原本局部 costmap 用 `ObstacleLayer` 讀記憶點雲：這種層**累積**，標過的格子只有 raytrace 清除才會擦掉，而記憶點雲沒有感測器視點、深度來源也刻意關了清除（D17），所以 SLAM 修正（map→odom 改變）後，同一批記憶被轉到另一個 odom 位置再標一次，舊的那批留下，成為平移 0.15–0.5 m 的殘影（第五趟：局部 costmap lethal 格 14–47% 沒有現在的感測支持）。

D42 改讀 odom 座標、每格第一次確認時固定的記憶，只是少了 SLAM 修正造成的重複，odom 本身漂移留下的舊複製還在；而且 D42 的設計驗證用整趟累積的雷射當基準，被同一個 odom 漂移糊開，高估了效果（見下）。

## 決定

- **記憶本身已經是完整的一份，costmap 不該再累積一次**。局部 costmap 的深度記憶改用 `nav2_costmap_2d::StaticLayer`（取代式：每次更新整張重畫），讀 `DepthMemoryNode` 發布的 `/team/depth_memory_grid`（`nav_msgs/OccupancyGrid`，**map 座標**，0＝空、100＝記憶的格）。StaticLayer 在 rolling window 的局部 costmap 會用「最新的 map→odom」逐格轉換，所以每次 SLAM 修正後深度障礙自動對齊 map，**costmap 這一側不再累積舊的轉換結果**（不需要 costmap 端的清除邏輯）。記憶本身（map 座標）在修正前後各看到的同一個物體若記成兩批，那兩批都還在記憶裡，要靠 D43 的清除（預設關）處理，本決策不處理。
- `DepthMemory.window(center_x_m, center_y_m, half_size_m)` 回傳以車為中心、邊長 `2×half_size_m`、對齊 resolution 的 `Grid`，記憶格為 100、其餘 0。`DepthMemoryNode` 每 `publish_period_s` 用 map←base_link 的 TF 取車的位置發布一次（latched）。
- `half_size_m` 由 `mapping.launch.py` 從局部 costmap 的 `width`、`height` 算：`max(width, height)/2 + 1.5 m`。多出的 1.5 m 是保險：StaticLayer 的更新範圍（bounds）用它自己地圖的 map 座標，局部 costmap 是 odom 座標，兩者差一個 map→odom（第五趟總位移 0.69 m）；格網比視窗大，視窗內的格才一定在更新範圍內被重畫。
- 層的順序：`depth_memory_layer` 放在局部 `plugins` 的**第一個**，並設 `use_maximum: True`（後面的雷射層、深度層、膨脹層疊上去，不被覆寫）。只在實車的暫存參數檔加（模擬沒有這個 topic，StaticLayer 會一直等地圖），做法同 D39 的 `depth_inflation_layer`。
- 移除 D42 的 odom 座標第二份記憶與 `/team/depth_memory_odom`；局部 costmap `depth_layer` 不再列 `depth_memory` 來源。**全域 costmap 不變**（map 座標、ObstacleLayer 讀 `/team/depth_memory`）。D43 的清除只剩 map 一份記憶（仍預設關）。

## 驗證（離線）

- bag 重放（第五趟 `mapping_real_20261219_100402`，64 則快照）。基準是「近 3 s 的雷射」（短時間內雷射自洽），不用整趟累積的雷射：

  | | 標記格（末／中位） | 近 3 s 雷射支持（中位） | 殘影（中位／最大） |
  | --- | --- | --- | --- |
  | A 累積（D42 之前） | 3100／1770 | 55% | 23%／37% |
  | B 固定 odom（D42） | 961／612 | 50% | 31%／51% |
  | C 取代（本決策） | 1144／677 | 76% | 0%／0%（依定義） |

  殘影欄 C 的 0% 是定義的結果，**不是成效證據**；成效看雷射支持欄（A 55%、B 50%、C 76%）。**B（D42）沒有比 A 好**：D42 當初 92% 對 87% 是用整趟累積雷射量的，被 odom 漂移糊開而高估。
- Nav2 整合測試（真的 `depth_memory_node` ＋ 真的 `nav2_costmap_2d`，rolling window、odom 座標；記憶 36 格後停止餵深度，map→odom 依序改成 4 組不同值再回原點，每組等 5 s 讀 `/local_costmap/costmap`；殘影＝lethal 格離期望格 > 0.10 m）：

  | map→odom | 新（StaticLayer） lethal／殘影／漏標 | 舊（ObstacleLayer 讀 map 點雲，對照） lethal／殘影 |
  | --- | --- | --- |
  | (0, 0, 0°) | 36／0／0 | 36／0 |
  | (0.4, −0.3, 5°) | 36／0／0 | 72／36 |
  | (−0.3, 0.2, −4°) | 36／0／0 | 108／70 |
  | (0.5, 0.1, 7°) | 35／0／0 | 140／97 |
  | 回 (0, 0, 0°) | 36／0／0 | 140／104（74%） |

  舊做法每次 map→odom 改變就多留一批，新做法的 lethal 格永遠等於記憶格。腳本與輸出在 `docs/data/2026-12-20_N01_D44取代式深度記憶層/`。這個測試的記憶不含「修正前後各看到同一物體」的兩批（見上）。

## 限制與風險

- **沒有實車驗證**。重放只有第五趟一趟。
- 近 3 s 雷射只掃 0.29 m 高的平面，低矮障礙與被擋住的格三種語意都算沒支持，所以 C 也只有 76%。
- 代價：深度障礙隨 SLAM 修正對齊 map，雷射障礙固定在 odom，SLAM 修正的當下兩者會短暫相差一個修正量；沒量對 collision ahead 的影響。
- 記憶以第一次確認時的 map→odom 記在 map 座標；SLAM 地圖整體變形（迴圈閉合）後，舊的記憶格仍會偏離新的 map，這個沒處理（全域 costmap 同樣）。
- 整合測試的車固定在 odom 原點；車離原點遠、map→odom 有旋轉時，StaticLayer 更新範圍（用地圖的 map 座標）是否仍涵蓋視窗，只靠 1.5 m 餘裕保證，沒測。
- 每次更新逐格 TF 轉換：局部視窗 60×60 格、5 Hz；格網 (3+3)/0.05＝120×120 格每秒發一次。未量實車 CPU。
- TF 查不到時不發布（沿用上一份），不會清空。
