# D24　模擬任務導航：NavFn 規劃位置，到點原地轉向

- 狀態：提議（組員 B 要求不要為了對朝向繞路）
- 受影響路徑：ros2/wildbot_team_ros/launch/navigation.launch.py、config/nav2_params.yaml

## 決定

- `robot:=sim` 的任務導航全域規劃用 NavFn，控制器（RPP）到達位置後原地轉到目標朝向。`robot:=real` 原本用 Smac Lattice，2026-12-20 起預設也改 NavFn（N02 實車：Lattice 在橋入口繞路再原地轉）；`planner:=navfn|lattice` 可切換。建圖（`mapping.launch.py`）不變。
- 到達容許與原地轉向速度只在任務導航覆寫，數值在 `navigation.launch.py`。
- 進展檢查改用 `PoseProgressChecker`（轉動也算進展）。

## 理由

- Smac Lattice 要路徑本身以目標朝向抵達（轉彎半徑 0.5 m），在終點附近兜圈，組員 B 觀察到繞出去與倒退。
- 模擬車繞車體中心旋轉，原地轉掃過的範圍是固定的圓（外接半徑 0.253 m），適合「到點再轉」。

## 限制

NavFn 把車當一個點，只保證路徑離障礙大於內切半徑（0.163 m），不保證整個車體與朝向都放得下；膨脹層只讓路徑傾向遠離。航點離障礙 ≥ 0.30 m（`tests/test_waypoints.py`），途中靠控制器的碰撞檢查。窄處（橋、門）未驗證。

實車旋轉中心暫時假設在四輪中心（`config/robot_geometry.yaml`，未量測），所以實車先不改；E01 量到後由 N02 決定。
