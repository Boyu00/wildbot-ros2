# D41　深度飛點濾除（實車；SelfFilterNode）

- 狀態：提議（組員 B 要求修幻影障礙，2026-12-19；只在離線重放與合成點雲驗證，尚未實車驗證）
- 受影響路徑：common/obstacles.py（`FlyingPixelFilter`、`DepthMemory`）、ros2/wildbot_team_ros/wildbot_team_ros/self_filter_node.py、ros2/wildbot_team_ros/wildbot_team_ros/depth_memory_node.py、ros2/wildbot_team_ros/config/self_filter.yaml、diagrams/class_*.puml、tests/test_obstacles.py、tests/test_depth_memory.py

## 決定

- `SelfFilterNode` 讀 `/team/depth_cloud_raw` 時，在還保有影像結構（height > 1）時先用 `FlyingPixelFilter` 濾掉飛點：每個有效像素看 `flying_window`×`flying_window` 鄰域內有效像素的深度極差，超過 max(`flying_abs_m`, `flying_rel`×深度) 就不要；再每 `stride` 個像素取一個點，最後才丟 NaN 與爪子。預設 5×5、0.10 m、0.05、stride 2（`config/self_filter.yaml`）；`flying_window: 0` 停用。
- `DepthMemory.add` 可帶相機位姿，並用 `min_move_m`／`min_turn_rad` 要求兩次計數之間位姿有變動；**預設關閉**（`depth_memory_node` 的參數預設 0）。

## 理由

- 第四趟實車建圖（`docs/data/2026-12-19_N01_第四趟膨脹帶失效與深度幻影/`）：金字塔旁遠處暗色背景的邊緣，靜止的車間歇看到 9–49 個飛點像素（深度極差中位 0.4–0.9 m），3 次就被 `DepthMemory` 確認成 (1.95,0.63) 的障礙，而且記憶不移除，讓兩個障礙之間的縫從 0.86 m 變成 0.60 m。
- 重放（`analysis/phantom_replay.py`，0–60 s、590 影格、依 DepthMemoryNode 的流程重跑；`analysis/results/phantom_replay.txt`）：

| 設定 | 幻影被確認 | 真障礙群（基準的連通塊 ≥ 4 格，5 群、288 格）保留 | 幻影 0.10 m 內的像素（點／影格數） |
| --- | --- | --- | --- |
| 基準 | 有 | 100% | 32／9 |
| 飛點濾除 3×3 | 無 | 100% | 16／5 |
| **飛點濾除 5×5（採用）** | 無 | 100% | 7／2 |
| 只有位姿限制 0.08 m／0.15 rad | 無 | **72%** | 32／9 |
| 5×5＋位姿限制 | 無 | 71% | 7／2 |

- 3×3 只濾掉一半的幻影像素，沒被確認是因為剩下的次數剛好湊不滿 3 次，餘裕小；5×5 剩 7 點、2 個影格。
- 位姿限制單獨就能擋掉幻影，但會讓真障礙群的確認率掉到 72%（車被困在口袋裡時看不到足夠不同的位置），安全上不能預設開，所以保留成選項、預設關。
  - 第八趟全 bag 重放（2026-12-21，含轉動閘門）再確認：位姿限制 0.02–0.08 m 讓有雷射依據的格子只剩 50%，並去掉橋的階梯底部（雷射掃描面以下的真障礙）；維持預設關（`docs/data/2026-12-21_N01_第八趟D47上車/analysis/backup_phantom/README.md`）。
- 基準重放和 bag 實際發布的 `/team/depth_memory`（t=60 s）重疊 235／236 格（Jaccard 0.80，重放確認的格較多，因為處理了每個影格）。
- 整合驗證（`analysis/self_filter_e2e.py`，真節點＋合成有影像結構的點雲）：預設時飛點 0 個、真障礙 48 點；停用時飛點 1 個、真障礙 320 點。
- 接線驗證（`docs/data/2026-12-19_N01_第五趟膨脹帶讀錯topic/analysis/wiring_check.py`，真 `depth_image_proc`＋真 `self_filter_node`＋真 `self_filter.yaml`，第四趟 bag t=5.0 s 的深度圖）：原始點雲有影像結構（height 800）、無警告；投影到幻影位置的像素 stride 2 取到 12 個，停用時全保留、預設只保留 6 個（t=7.1 s 的影格 2→0）；近處地面保留 99.8%。一半被濾掉，不是全部。
- 耗時：5×5 在 1280×800 每張約 21 ms（3×3 約 14 ms）。

## 限制與風險

- 比 5×5 窗還小的物體會整個被濾掉（1280×800、焦距約 953 px 時，2 m 處 5 像素約 1 cm，實際影響很小）；真障礙的邊緣會被削掉約 2 個像素。
- 只在一趟 bag 的前 60 s 重放驗證；幻影成因（深度不連續的飛點）從單一影格群反投影推論，沒有換視角驗證，也沒有查是否有外參或俯仰誤差加重。
- `DepthMemory` 仍然只增不減：任何已被確認的假障礙還是移除不掉（自由空間清除沒有做）。
- `stride` 2 讓點雲密度降為四分之一，局部 costmap 的即時深度層也受影響；沒有量過對其他場景的影響。
- 實車沒驗證。
