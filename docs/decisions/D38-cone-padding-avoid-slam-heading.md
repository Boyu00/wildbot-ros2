# D38　巡邏避開放棄處、SLAM 轉向更勤更新（角錐加寬改走 D39）

- 狀態：提議（組員 B 要求，2026-12-18；尚未實車驗證）
- 受影響路徑：common/coverage.py（`CoveragePlanner.avoid`）、ros2/wildbot_team_ros/wildbot_team_ros/coverage_patrol_node.py、config/coverage.yaml、config/slam_toolbox.yaml、diagrams/class_*.puml、tests/test_coverage.py

## 決定

1. **`pad_m` 維持 0.09 m（不改）**：原先提議改 0.13，但組員說明要的是「膨脹」不是 lethal，且全域雷射加寬可能影響橋，已撤回；實量角錐（底 0.60、29 cm 切面 0.34 m，每邊差 0.13 m）的餘裕改由 D39 的局部高成本膨脹帶處理。
2. **巡邏選目標避開放棄處**：`CoveragePlanner.avoid(x, y)`，`avoid_radius_m`（巡邏 0.5 m；預設 0＝不影響其他使用者，如任務一的 `CoverageSearch`）內不選候選。呼叫時機：(a) 探索結束進入巡邏時車停的位置；(b) 目標放棄時（`fail` 放棄、路徑到不了、倒退後 `unreachable`）。「車自己卡住、保留重試」不 avoid。成功到達的目標不 avoid（原有 `visited_weight` 照舊）。
3. **`slam_toolbox.minimum_travel_heading` 0.2 → 0.1 rad**（約 11.5° → 5.7°）。
4. **`slam_toolbox.check_min_dist_and_heading_precisely` false → true**：`false` 時 slam_toolbox 的第一道關卡（`shouldProcessScan`）只檢查距離 ≥ √0.8 × `minimum_travel_distance` ≈ 0.179 m、完全不看轉角，所以第 3 點單獨改 `minimum_travel_heading` 在只轉不走時不會讓 SLAM 更常比對；直走時第一道放行（0.179 m）而第二道 karto `HasMovedEnough` 拒收（要 0.2 m），比對間隔變成 0.35–0.40 m。`true` 後第一道改成「距離 < 0.2 m 且轉角 < 門檻才擋」，與第二道一致。

## 理由

- 實車第三趟（`docs/data/2026-12-18_N01_第三趟撞障礙/`）：車最近的雷射點離車框 0.117 m，接近角錐底座比切面多出的 0.13 m；雷射在 29 cm 高只看到切面，爪子與底盤在更低處。巡邏第一個目標 (2.80, 3.29) 離探索結束時車停的位置只有 0.35 m，離最後一個探索目標 0.23 m，兩者都沒走到（車最近 0.175、0.231 m）。
- SLAM 的 map→odom yaw 從 +2.4°（20 s）累積到 +7.2°（41 s 起沒再更新），雷射牆在 map 座標的傾角 31 s −1.0°→54 s +3.4°；角落小幅轉動時 `minimum_travel_heading` 0.2 rad 不會觸發更新。
- 第 4 點的依據：第二、三趟實車 bag 的離線分析（PR #66 留言，A）：以兩道關卡規則模擬，第二趟 32 個實際關鍵幀對上 31 個、第三趟 17 個對上 16 個；只轉不走的例子：第二趟 10.06→18.03 s 轉 174°、移動 0.19 m，8 秒沒有任何比對。slam_toolbox jazzy 2.8.0、2.8.3 沒有 `check_min_dist_and_heading_precisely`（2025-11-22 回補，2.8.5 才有）；專案映像是 2.8.5，已確認該參數字串在 `libtoolbox_common.so`。

## 限制與風險（實測前都未驗證）

- `avoid` 是整趟永久的；巡邏可能因此留下角錐群背面沒看過。
- `minimum_travel_heading` 更小會讓關鍵幀更多，記憶體與迴環檢查負擔增加；實車未量。
- 第 4 點只讓比對在該做時做，不會讓每次比對更準；第五趟 SLAM 跳很大的原因仍未查（`bag_report` 的跳動量法已改成車實際位移，舊的 map→odom 平移量會把遠離起點的小轉角誤判成大跳動，第四、五趟要用新量法重算）。
- 關鍵幀會變多（轉彎時特別明顯）；開了之後要看一次 `_sysmon.log` 的 SLAM CPU。
- 車上版本若低於 2.8.5，這行會被忽略、行為不變：先 `ros2 param get /slam_toolbox check_min_dist_and_heading_precisely`（要取得 `True`）。
