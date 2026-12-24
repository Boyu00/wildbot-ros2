# D42　局部 costmap 的深度記憶改用 odom 座標（實車）

- 狀態：已被 D44 取代（2026-12-20：D42 的設計驗證用整趟累積雷射、高估效果；改成取代式的層）。原狀態：提議（組員 B 要求「local costmap 要隨 SLAM 校正、不要有平移旋轉偏差」，2026-12-19；只在 bag 重放與合成測試驗證，尚未實車驗證）
- 受影響路徑：ros2/wildbot_team_ros/wildbot_team_ros/depth_memory_node.py、ros2/wildbot_team_ros/config/nav2_params.yaml、ros2/wildbot_team_ros/launch/mapping.launch.py、diagrams/component_*.puml、tests/test_depth_memory_topics.py

## 決定

- `DepthMemoryNode` 另外維護一份 odom 座標的記憶（同樣的 `min_hits`、間隔、距離與高度門檻），發布 `/team/depth_memory_odom`（frame `odom`）；每格只在第一次確認時用當時的 TF 轉到 odom，之後固定，重送也標在同一格。
- **局部** costmap 的 `depth_memory` 來源改讀 `/team/depth_memory_odom`；**全域** costmap 仍讀 map 座標的 `/team/depth_memory`；`/team/nav_map` 與存檔的 `_nav` 不變。bag 多錄 `/team/depth_memory_odom`。

## 理由（第五趟 bag `mapping_real_20261219_100402`，`docs/data/2026-12-19_N01_第五趟膨脹帶讀錯topic/`）

- 局部 costmap 在 odom 座標（`global_frame: odom`），laser 的標記在 odom 座標自洽，不受 SLAM 修正影響。但深度記憶是 map 座標、每秒重發，而且深度層 `clearing: False`：每次 SLAM 修正（map→odom 改變）後，同一批記憶用新的 map→odom 轉到不同的 odom 位置再標一次，舊的那批清不掉。
- 量到的殘影（`analysis/ghost.py`、`analysis/results/ghost.txt`，46 張局部 costmap）：lethal(100) 格裡沒有任何現在的雷射點或深度記憶點（0.12 m 內）支持的，中位 21%、最大 47%；這些殘影有 65–99% 吻合「較早時刻的 map→odom」轉出來的深度記憶（差 0.2–0.5 m、最多約 9°）。圖 `analysis/ghost_fig.png`（t=57、61、98、136 s）：紅色殘影是真實障礙（東牆、左側障礙、北側障礙）平移 0.15–0.5 m 的複製品，北側障礙的殘影擋在往北的通道上，車頭貼著，RPP 一直判 collision ahead。
- collision ahead 70 次、9 串；其中 30 次發生在 SLAM 跳動後 8 s 內（`analysis/results/fail_dir.txt`）。
- 設計驗證（`analysis/odom_memory_eval.py`，`analysis/results/odom_memory_eval.txt`）：把每則 map 座標記憶用當時的 map→odom 累積（現狀）t=160 s 有 3094 格，實際記憶快照只有 1112 格（2.8 倍）；每格第一次確認時固定在 odom（本決策）946 格；離累積雷射點 0.15 m 以外的格：現狀 425、本決策 72。
- 節點整合驗證（`analysis/depth_memory_odom_e2e.py`，真節點＋合成點雲，map→odom 中途跳 0.5 m／5°）：跳動後 `/team/depth_memory_odom` 15 格、和跳動前完全相同；`/team/depth_memory`（map 座標）30 格（跳動前一批＋跳動後一批）。

## 限制與風險

- **更正（見 D43）**：odom 座標記憶沒有 SLAM 修正造成的複製，但 odom 本身漂移（第五趟 map→odom 總位移 0.69 m），固定在 odom 的記憶仍會留下平移約 0.2 m 的舊複製；本決策只是少了約 2.8 倍的重複標記，不是零殘影。清除舊的見 D43（預設關）。

- **沒有在實車驗證**；殘影是否真的消失、往北的目標是否不再失敗，要上車看局部 costmap 的 lethal 格有支持的比例。
- 全域 costmap 的 map 座標記憶仍會在 SLAM 修正後留下重複的一批（第五趟快照 1112 格對 946 格，約多 17%）；沒處理。
- odom 座標會慢慢漂移，記憶固定在 odom 的位置會跟著 odom 漂移，不會被 SLAM 校正；但局部 costmap 本來就在 odom 座標，雷射標記同樣如此。
- 全域規劃路徑在 map 座標，SLAM 跳動後到下一次重規劃之間，路徑相對局部 costmap 會平移（跳動量）；這個沒處理。
- 兩份記憶使用兩次 TF 查詢，查不到任一個就丟掉整個影格。
