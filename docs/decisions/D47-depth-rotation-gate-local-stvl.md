# D47　深度轉動閘門＋實車局部即時深度層改用 STVL 衰減

- 狀態：提議（組員 A 要求，2026-12-21：「沒辦法用延遲時間校正就啟動速度閘門」「可以裝 STVL」）；**bag 分析與單元測試通過，尚未實車驗證**
- 取代：D17 中「局部 costmap 的 depth_layer 用 ObstacleLayer、`clearing: False`」這一項**僅限實車建圖的局部 costmap**；全域與模擬仍照 D17
- 受影響路徑：common/obstacles.py（`RotationGate`）、ros2/wildbot_team_ros/wildbot_team_ros/self_filter_node.py、config/self_filter.yaml、launch/mapping.launch.py（`_REAL_ROTATION_GATE`、`_with_local_stvl`）、ros2/docker/Dockerfile、diagrams/class_*.puml、tests/test_obstacles.py、tests/test_mapping_local_stvl.py

## 問題

第七趟實車建圖（`docs/data/2026-12-21_N01_第七趟run7卡住與假障礙/`）車在 (3.07, 3.12) 卡 130 s：217 張局部 costmap 全部在目前朝向外框邊線就壓到 lethal（Nav2 jazzy RPP 與 DriveOnHeading 只看外框邊線、≥ 254 才判撞）；外框轉一圈碰到的 lethal 10–12 格，**雷射 0、即時深度層 6、深度記憶 5–9**。組員 A 現場確認原地轉 360° 有空間。

- 原始深度對雷射（`analysis/depth_vs_scan_yaw.py`，317 張）：靜止時最佳旋轉中位 +0.5°（外參沒問題）；轉動時反向偏，−0.6 rad/s 偏 +2.5～+4.5°，左轉中位 −3.5°、最大 −10°：深度時間戳比實際拍攝晚。
- 延遲校正（`analysis/depth_latency.py`）：合計最佳 τ = 130 ms，但每張最佳 τ 四分位 −8～+257 ms；套用後轉動影格誤差 > 5 cm 只從 13 張降到 12 張，**單一延遲校正不了**。
- 局部即時深度層是 ObstacleLayer、`clearing: False`，轉動時畫歪的格永遠不消失（車靜止時標記格仍 1098 → 1123）。

## 決定

1. **轉動閘門**（實車建圖）：`SelfFilterNode` 讀 `/odometry/filtered` 角速度，深度點雲時間戳往前 `rotation_settle_s`（0.5 s）內只要有 |wz| ≥ `rotation_max_radps`（0.1 rad/s；原 0.05，teleop 建圖時直線行駛 EKF |wz| 90 百分位 0.048、擋掉約 41%，組員 A 決定放寬）就整張不發布。`/team/depth_cloud` 是即時深度層與深度記憶共同的來源，兩者一起受益。`self_filter.yaml` 預設 0＝停用（模擬）；實車值在 `mapping.launch.py` 的 `_REAL_ROTATION_GATE`。最近 1 s 沒有角速度資料時放行並警告。
2. **局部即時深度層改 STVL**（實車建圖）：`_with_local_stvl` 把局部 `depth_layer` 換成 `spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer`，線性衰減 `_REAL_LOCAL_DEPTH_DECAY_S` = 5 s、只標記不清除，高度與距離門檻沿用 nav2_params.yaml 原本 `depth_layer.depth` 的值。
3. **深度記憶不衰減**：`depth_memory_layer` 是 3 次命中確認、跟著 SLAM 對齊的位置（D44），保留；它在第七趟的錯誤格來自轉動時收進的歪資料，由閘門處理。
4. Dockerfile 加 `ros-jazzy-spatio-temporal-voxel-layer`（車上 `wt-run` 已於 2026-12-21 先用 apt 裝 2.5.5）。

## 理由與代價

- 閘門在第七趟資料上：|wz| < 0.05 保留 256／317 張，其中最佳角 ≥ 3° 剩 11 張；擋掉 61 張中 31 張 ≥ 3°。|wz| < 0.1（採用）保留 265 張、≥ 3° 16 張；擋掉 52 張中 26 張（`analysis/results/depth_vs_scan_yaw.txt`）。剩下的 11 張多在 spin 剛停（46–48 s）時，原因未查明。
- 代價：原地轉時看不到新的低矮障礙；轉之前已確認的在深度記憶裡。STVL 的格 5 s 後消失，相機看不到的低矮障礙只剩深度記憶。
- `navigation.launch.py`（任務導航）未改，仍是 D17 的 ObstacleLayer。

## 驗證

- 2026-12-21 容器 wildbot_team:latest：`python3 -m unittest discover -s tests` Ran 963，errors=5（main 既有 `test_arm_skills_regrip`）；`RotationGateTest`、`LocalStvlTest` 通過（含負對照）。
- 待：實車建圖確認 STVL 載入、閘門 log「車在轉，略過深度點雲」、卡住情形不再發生。
