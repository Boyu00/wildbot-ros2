# D19　孤立小障礙在全域 costmap 另外加寬

- 狀態：提議
- 受影響路徑：common/obstacles.py、ros2/wildbot_team_ros/wildbot_team_ros/obstacle_padding_node.py、config/obstacle_padding.yaml、config/nav2_params.yaml、launch/mapping.launch.py

## 決定

建圖時 `ObstaclePaddingNode` 把 `/map` 上外框兩邊都不超過 0.8 m、沒碰到地圖邊界的占據連通塊向外加 9 cm，發布 `/team/padded_map`；全域 costmap 的靜態層改讀它。牆不加寬，膨脹代價衰減調快（`cost_scaling_factor` 8）。`/map` 與存下的地圖不變。

## 理由

雷射高度切到角錐只有 0.43 m，底面 0.60 m；牆是垂直的。Nav2 的膨脹層對所有障礙用同一個半徑，所以用地圖形狀區分。

## 限制

- 假設「小而孤立的物體底部比較寬」，實體場地不一定成立，用前要重新確認（`obstacle_padding:=false` 可關）。
- 超過 0.8 m 的物體（橋）不加寬；橋兩端的坡道仍靠深度層（D17）。
- 任務時（`navigation.launch.py`）預設也啟動，輸入改接 `/team/nav_map`（`obstacle_padding:=false` 可關）。
- local costmap 沒有加寬。
