# D23　建圖巡邏的「看過」以相機視角判斷

- 狀態：提議
- 受影響路徑：common/coverage.py、ros2/wildbot_team_ros/wildbot_team_ros/coverage_patrol_node.py、config/coverage.yaml

## 決定

- 一格「看過」：相機朝向它（水平視角內，由深度 `camera_info` 算）、距離在 `view_min_m`～`view_radius_m`、沒被擋住；車壓過的地面也算。相機位姿用 TF。
- 候選目標帶朝向：收穫最多的方向。到點後用 Nav2 `Spin` 轉過去，停 `dwell_s`。
- 走過位置附近的候選分數打折，沒去過的地方優先。
- 數值在 `config/coverage.yaml`。

## 理由

舊版用 360° 距離判斷看過，深度相機實際沒看到的地方也算數：2026-12-11 有一趟的 `_nav` 地圖只畫到半座橋（`docs/test_log.md`）。

## 待確認

- 相機俯仰造成的近處死角是否就是 `view_min_m`，實車相機要重量（E01）。
- 巡邏時間與 `_nav` 完整度要實跑比較。
