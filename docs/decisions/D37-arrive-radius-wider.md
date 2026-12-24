# D37　探索與巡邏的到達半徑放寬

- 狀態：提議（組員 B 要求，2026-12-18；尚未實車驗證）
- 受影響路徑：ros2/wildbot_team_ros/config/coverage.yaml（`arrive_radius_m`）、config/nav2_params.yaml（`explore_goal_checker.xy_goal_tolerance`）

## 決定

- 巡邏 `arrive_radius_m`：0.2 → **0.30** m。
- 探索 `explore_goal_checker.xy_goal_tolerance`：0.15 → **0.20** m。
- 回起點的 `home_arrive_radius_m`（0.175）與一般導航的 `general_goal_checker`（0.15，S03 驗收用）不變。

## 理由

實車第三趟（bag `mapping_real_20261218_102349`，`docs/data/2026-12-18_N01_第三趟撞障礙/`）：探索目標 (2.85, 3.07) 車最近 0.175 m（差 2.5 cm 到 0.15）；巡邏目標 (2.80, 3.29) 車最近 0.231 m（差 3 cm 到 0.2）。兩個都在角錐群與北牆、東牆之間的角落，之後車繞 4.5 m 去角錐群西側並推動角錐。巡邏用 1.0 m 的視野（`view_radius_m`）決定「看過」，少走 0.1 m 對覆蓋沒有影響。

## 限制與風險（實測前未驗證）

- 巡邏到達後會原地 `Spin` 轉向看（`_look`）；放寬後車會在離目標 0.3 m 處轉，離障礙更近時有擦到的風險。這次沒有改 `_look`。
- `arrive_radius_m` 也用在「規劃路徑終點離目標多遠算到不了」與「連續幾條 /plan 到不了就放棄」，放寬後兩者也跟著放寬。
