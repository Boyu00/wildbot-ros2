# D20　建圖導航：到達只看位置，規劃失敗改用 NavFn

- 狀態：提議
- 受影響路徑：ros2/wildbot_team_ros/config/nav2_params.yaml、config/navigate_with_planner_fallback.xml、config/coverage.yaml、wildbot_team_ros/coverage_patrol_node.py

## 決定

- `coverage_patrol_node` 的目標：車進到 `arrive_radius_m`（回起點用 `home_arrive_radius_m`）內就算到達並取消導航，導航不要求朝向。巡邏目標到達後另外轉向（[D23](D23-patrol-camera-view.md)）。
- 行為樹：Smac Lattice 排不出路時，改用 NavFn（`use_final_approach_orientation`）。

## 理由

- 組員 B：起點不用對齊朝向，進到區塊即可。紀錄中回起點段進入 0.25 m 後又花 7–17 s 轉向。
- explore_lite 的目標朝向固定為 0°；離線重跑顯示同一目標在 0° 排不出路、其他朝向可以（`docs/test_log.md`，2026-12-10）。

## 限制

- NavFn 把車當一個點，窄處靠控制器的碰撞檢查。實車的旋轉中心未量（E01）；若不在車體中心，NavFn 的路徑不可靠，上實車前要重新評估。
- explore_lite 自己的目標仍要求朝向（只有規劃備援，沒有半徑到達）。
- 門、橋等需要朝向的任務行為不受影響：到達規則只在 `coverage_patrol_node`。
