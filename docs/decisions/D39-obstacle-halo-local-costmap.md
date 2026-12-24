# D39　全域 costmap 在孤立小障礙外加高成本膨脹帶（實車、不含牆）

- 狀態：提議（組員 B 要求，2026-12-18；2026-12-19 實跑發現膨脹帶沒進全域 costmap，已修正並離線驗證，修正版尚未實車驗證）
- 受影響路徑：common/obstacles.py（`ObstaclePadder.halo`、`ObstaclePadder.regrid`）、ros2/wildbot_team_ros/wildbot_team_ros/obstacle_padding_node.py、ros2/wildbot_team_ros/launch/mapping.launch.py、diagrams/class_*.puml、diagrams/component_*.puml、tests/test_obstacles.py

## 決定

- `obstacle_padding_node` 另發布 `/team/obstacle_halo`（map 座標、latched）：來源預設是全域 costmap 的 lethal 格（`halo_source: costmap`，含深度看到的障礙；`map` 則用 `/map` 占據格），對其中孤立的小障礙，且至少 `halo_min_cells` 6 格（濾掉雷射雜點）（與 D19 同一判定：邊長 ≤ `max_size_m` 0.8、不貼格網邊緣，**牆壁與大結構不算**），離障礙 `halo_core_m` 0.35 m 內值＝`halo_peak` 90，往外依 90×exp(−8×(距離−0.35)) 衰減，到 `halo_radius_m` 0.60 m 為 0。值 ≤ 98，**不是 lethal、也不到 inscribed（99）**，只讓規劃器把路線推離角錐，不會觸發 RPP 的 collision ahead。
- **幾何與重發（2026-12-19 修正）**：膨脹帶用 `/team/padded_map` 的幾何（`ObstaclePadder.regrid` 把全域 costmap 的 lethal 對到 `/map` 的原點與大小）發布，**每次都發、不去重**，`/map` 更新時在 padded_map 之後立刻補發一次。原因：全域 costmap 的 StaticLayer 收到原點或大小和主 costmap 不同的地圖，會把整張 costmap 調整大小並清空各靜態層；SLAM 的 `/map` 原點會小幅位移（實跑 0.005–0.007 m、大小不變），每次位移後膨脹帶那一層被清空，而舊版「內容沒變就不重發」不會補送，膨脹帶就不存在了。
- 實車（`robot:=real` 且 `obstacle_padding:=true`）的 `mapping.launch.py` 寫暫存 nav2 參數檔，在 **全域** costmap 的 `inflation_layer` 前加 `depth_inflation_layer`（StaticLayer、讀 `/team/obstacle_halo`、取最大值）；`nav2_params.yaml` 與模擬不動，全域 costmap 也加同一層：橋超過 0.8 m 不算小障礙所以沒有帶；牆同理。

## 理由

- 第三趟（`docs/data/2026-12-18_N01_第三趟撞障礙/`）：角錐底座比雷射切面每邊多 0.13 m，深度在近距離（約 0.4 m 內）看不到；local costmap 靠雷射切面，車體框貼近時 cost 偏低。要的是「lethal 外多一層高成本膨脹、非 inscribed」。
- 先前版本（以深度記憶為來源、核心 0.30／半徑 0.55）在 t=36、41 s 重放幾乎看不出變化，因為深度標記貼在牆腳、角錐只有一側有，且 Nav2 自己的膨脹已蓋掉大部分；改以 `/map` 孤立小障礙為來源，角錐四周都有，牆壁沒有。該版本已移除。

- **local costmap 不加**（2026-12-19 組員決定退回原本）。

## 驗證（合成地圖＋真 Nav2 planner_server，`replay_d39/halo_traversal_test.py`）

- 3×3 m、中間一道牆只留 0.8 m 的縫，縫段填 halo 值，起終點只能穿縫：halo 0／90／70 的 SmacLattice 與 NavFn 都規劃成功（路徑 2.00 m，穿縫處 costmap 88／69）；halo 100 兩個規劃器都 error 208、路徑 0 點（負對照）。膨脹帶可以走、只是成本高。
- **抓到的錯**：StaticLayer 的 `use_maximum`、`trinary_costmap` 是整張 costmap 的參數，寫在層底下會被忽略；預設 trinary 會把 < 100 的值全變 0（halo 50／90／99 的 costmap 都是 0，只有 100 有作用），本決策原先的 launch 寫法等於沒作用。已改成寫在 local costmap 層級（`use_maximum: True`、`trinary_costmap: False`，local 只有這一個靜態層）。

- 開闊場地一顆 0.3 m 角錐、起終點隔著它（同一支測試的階段 2，真 planner_server）：沒有帶、帶 core 0.25／radius 0.45 的路徑都是繞北、長 2.43 m、離角錐邊 0.34 m（GridBased），**規劃路線沒變**，因為 Nav2 本來的膨脹（0.42 m）在 0.3 m 外比帶還高；帶 core 0.40／radius 0.60 才有變：GridBased 2.65 m、離角錐 0.41 m，NavFn 2.71 m、0.58 m。所以 0.25／0.45 這組只會讓縫變貴，不會把路線推遠；要推遠得加大 core／radius，代價是繞遠與縫更窄。

## 根因更正（2026-12-19 第五趟，`docs/data/2026-12-19_N01_第五趟膨脹帶讀錯topic/`）

- **膨脹帶在實車上從來沒進過全域 costmap：`depth_inflation_layer` 訂閱的是 `/team/padded_map`，不是 `/team/obstacle_halo`。** `mapping.launch.py` 的 `rewrites` 含 `"map_topic": "/team/padded_map"`，`RewrittenYaml` 把任何層級名叫 `map_topic` 的鍵都改掉，連膨脹帶那一層一起。兩趟實跑 log 都是兩個 StaticLayer 訂 padded_map；第五趟 70 則全域 costmap，膨脹帶生效比例每一則 0%（幾何一致、每 1–2 s 重發）。
- 下一節「實跑發現與修正驗證」的機制（原點位移使主 costmap 調整大小、清空膨脹帶層）離線可重現，幾何對齊與每次重發也是對的，但**不是實跑時沒有膨脹帶的原因**；該節的端到端測試在改寫之後才設膨脹帶那一層的 `map_topic`，所以沒抓到。
- 已修（未上車）：`rewrites` 不再用 `map_topic` 末端鍵名，改用完整路徑 `global_costmap.global_costmap.ros__parameters.static_layer.map_topic`（`_nav2_setup.static_map_topic_rewrite`）；`tests/test_mapping_map_topic.py` 走真的 `_with_depth_inflation` 與 `RewrittenYaml`，含舊寫法會改掉膨脹帶層的負對照。

## 實跑發現與修正驗證（2026-12-19，`docs/data/2026-12-19_N01_第四趟膨脹帶失效與深度幻影/`）

- 第四趟實車建圖：離障礙 0.25–0.35 m 的膨脹帶格（值 90）共 214 格，全域 costmap 沒有任何一格 ≥85、中位數 38；`/map` 原點在 8、38、48 s 各位移 0.0069／0.0047／0.0068 m，log 有 4 次 `StaticLayer: Resizing costmap`。
- 離線重現（`replay_d39/halo_regrid_e2e.py`，真節點＋真 planner_server，地圖取自 12-18 bag t=60 s、`pad_m` 0）：舊版（`13c2ab3`）在原點位移後膨脹帶 0／402 格 ≥85（中位 38），地圖長大後 402／402；新版（本修正）起始、三次原點位移、地圖長大共 5 步都是 402／402（中位 88）。結果見 `replay_d39/halo_regrid_e2e_result.txt`。
- 之前的驗證（上一節）地圖從不調整大小，所以沒抓到這個問題。

## 限制與風險

- GridBased 在角落（入口→綠星）有帶時規劃失敗：根因是 Nav2 `NodeLattice::isNodeValid` 把節點有效性快取成「第一個到達它的運動基元」的結果，展開順序一變（成本改變就會變）就可能讓目標附近的節點被判無效；關掉快取（診斷補丁）後成功。細節與補丁見 `docs/data/2026-12-18_N01_第三趟撞障礙/replay_d39/smac_debug/`。未修，備援靠 NavFn（D40）。

- （已作廢，local 不加）舊版重放，疊在 bag 內的 local costmap 上：t=31.1／36／41／54 s 角錐四周多一圈較深的粉紅帶，牆壁與原圖相同；實車與 Nav2 實際規劃行為未驗證。
- 帶內值 90 會讓規劃器在角錐與牆間窄縫（約 0.75 m）更傾向不走或繞遠；窄縫兩側的帶會重疊。
- 角錐若與牆相連，會被判成牆，沒有膨脹帶。
- `/map` 來源有 SLAM 漂移與連通塊比實物大（0.45 vs 0.34 m）的誤差。
