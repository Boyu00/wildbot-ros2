# D27　深度點雲濾掉自己的爪子

- 狀態：提議
- 受影響路徑：launch/mapping.launch.py、launch/navigation.launch.py、config/self_filter.yaml、self_filter_node.py、common/obstacles.py

## 決定

- `depth_image_proc` 改發布 `/team/depth_cloud_raw`；`SelfFilterNode` 去掉車體座標框內的爪子點後發布 `/team/depth_cloud`，costmap 與 `depth_memory_node` 照舊讀它（補充 D17）。
- 只濾障礙點雲。抓取目標定位讀原始深度圖，不受影響。
- 框的數值只寫在 `config/self_filter.yaml`。

## 理由

- 伸出的爪子離相機超過 0.3 m，D17 的最近距離濾不掉。手動示範的 492 個深度影格中，車頭前 0.34–0.38 m、左右 ±0.08 m、高 0.08–0.12 m 固定有點；停住或慢行時被記成永久障礙。
- 框取小：重播同一份資料，只濾爪子與濾整個車身前緣，記住的格子相同。
- **實車量測（2026-12-21，N01 第八趟 bag 307 張深度）**：夾爪在高度帶內的點 x 0.257–0.36 m（中位 0.273、72% 在 0.30 以內）、y −0.08～+0.03 m、z ≤ 0.102 m。原框 min_x 0.30 濾不到 x≈0.27 那條，倒退時 STVL 在車前 0.42–0.63 m 留下 190 格沒有雷射依據的障礙（69% 落在夾爪尖的軌跡 4 cm 內；左右平移 ±0.20 m 的對照 0%）。`min_x_m` 改成 0.20；框只多了車身內部，深度記憶重放（相機最近距離 0.3 m，本來就看不到夾爪）確認的格子不變（`docs/data/2026-12-21_N01_第八趟D47上車/analysis/backup_phantom/`）。

## 代價與待確認

- 框內的真障礙不會進 costmap 與深度記憶。
- 框只對伸出的 HOME 姿勢有效；手臂在其他姿勢時建圖或導航要重量。
- min_x 已依實車改；max_x、half_width、max_z 仍是模擬值，目前實車夾爪點都在框內（y、z 有餘量）。改框後 STVL 倒退假障礙是否消失，要下一趟實車確認。
