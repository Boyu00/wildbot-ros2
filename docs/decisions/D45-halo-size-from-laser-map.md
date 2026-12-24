# D45　膨脹帶的「小障礙」改看雷射地圖判斷大小

- 狀態：提議（組員 B 要求「膨脹帶改用雷射地圖判斷大小」，2026-12-20）；**離線重放與單元測試通過，尚未實車驗證**
- 受影響路徑：common/obstacles.py（`ObstaclePadder.halo` 的 `size_ref`）、ros2/wildbot_team_ros/wildbot_team_ros/obstacle_padding_node.py（`halo_size_from_map`）、diagrams/class_*.puml、tests/test_obstacles.py

## 問題

D39 的膨脹帶只加在「全域 costmap lethal 連通塊外框兩邊 ≤ `max_size_m`（0.8 m，見 `config/obstacle_padding.yaml`）」的小障礙上。第六趟（`docs/data/2026-12-20_N01_第六趟D44上車與回起點失敗/`）東北角錐：18 s 時連通塊 0.60×0.50 m、有帶；40 s 起深度記憶把角錐底座補進來，連通塊長到 0.85–0.90 m，被判成牆，膨脹帶 0%，直到結束。同一時間東南角錐停在 0.75×0.75 m，一直有帶。0.8 m 原本是照雷射切面大小定的，卻拿去比「雷射＋深度」的大小。

## 決定

`obstacle_padding_node`（`halo_source: costmap`、`halo_size_from_map: true` 預設）把最近一次 `/map` 的占據格（≥ 50）當 `size_ref` 傳給 `ObstaclePadder.halo`。全域 costmap 的每個 lethal 連通塊（≥ `halo_min_cells` 格）：

1. 塊裡有雷射格，而其中任一格屬於雷射地圖的大結構（邊長 > `max_size_m` 或貼格網邊緣，即牆）：**不加**。
2. 塊裡有雷射格、全部屬於雷射的小障礙：**加**，不管深度把塊加大到多大；帶套在整塊上（含深度看到的底座）。
3. 塊裡沒有雷射格（只有深度看得到的低矮障礙）：照舊看塊本身的大小。

`halo_size_from_map: false` 回到 D39 原本的判定。

## 驗證

- 單元測試（`tests/test_obstacles.py` 的 `HaloLaserSizeTest`）：0.90×0.60 m 的塊、雷射只有 0.50×0.35 m → 有帶；負對照：不給 `size_ref` 同一塊沒有帶；角錐在 costmap 與牆連成一塊 → 沒有帶；純牆 → 沒有帶；沒有雷射格的塊照舊看自己大小；幾何不同就拒絕。
- 第六趟 bag 離線重放（`docs/data/2026-12-20_N01_第六趟D44上車與回起點失敗/analysis/halo_laser_size_replay.py`，結果 `results/halo_laser_size_replay.txt`），照節點流程（`/map` 給幾何與 `size_ref`）：東北角錐從 40 s 起舊版 0%、新版 100%；東南角錐、中間兩根橫桿與其他塊新舊相同；膨脹帶格數 40 s 後舊 1546–1582、新 2546–2732。牆那一大塊的環上新版有帶的比例較高（例 114 s 舊 12%、新 25%），來自東北角錐的帶延伸到牆邊，牆本身沒有加帶。

## 限制與風險

- 尚未實車驗證。
- 帶套在深度加大後的整塊上：深度記憶有殘影或假訊號（D41、D43）時，帶跟著變大。
- 角錐在雷射地圖上若與牆連在一起（貼牆），仍判成牆、沒有帶（與 D39 相同）。
- 東北角錐與東牆之間的縫加了帶之後更貴，規劃器會更傾向繞北；窄縫本身由 D46 擋。
