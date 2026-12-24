# D18　模擬建圖與任務的里程航向用 Unity IMU 轉角，不經 EKF

- 狀態：採用（C 於 PR #17 同意，2026-12-11）
- 受影響路徑：ros2/wildbot_team_ros/wildbot_team_ros/unity_bridge_node.py、unity_codec.py、launch/mapping.launch.py、bringup.launch.py

## 決定

`sim_odom:=imu_heading`（`mapping.launch.py` 與 `bringup.launch.py` 模擬時的預設，任務與錄影也用它）：`UnityBridgeNode` 發布 `odom→base_link`，位置沿用 Unity 物理里程（根物件到 `base_link` 的偏移改用新航向旋轉，數值在 `unity_bridge_sim.yaml`），航向改為累加每次掃描的「IMU 角速度 × Unity 時間窗」（不加雜訊與零偏），不啟動 EKF。`physics`、`commanded` 與實車的做法不變（D03）。

## 理由

- Unity 里程的航向是指令轉角累加，轉身碰到障礙物被推開時看不到。
- `commanded`＋EKF 在容器時鐘慢約 3.6% 且會前跳的筆電上，原地轉一圈誤差 9–26°（`docs/test_log.md` 2026-12-10）；轉角直接相加不經時鐘。

任務導航用 `physics` 試跑時，車轉身被擋住後航向偏掉，AMCL 跟著跑掉、之後規劃全部失敗；換 `imu_heading` 後同一套目標恢復正常（`docs/test_log.md` 2026-12-11）。

## 代價

模擬建圖與任務不再和實車走同一套 EKF，里程比實車準：這是 [D10](D10-shared-ros2-stack.md)、[D12](D12-ground-truth-only-for-eval.md) 的模擬例外（見 [D21](D21-sim-odometry-ground-truth.md)），模擬報告（S11）要寫明。EKF 的模擬演練（S15）仍用 `commanded`。

## 與 D03 的關係

D03 寫模擬由 LiDAR 訊息的 odom 欄位發布里程；本條改建圖與任務時的航向來源。

## 位置里程

Unity 端的里程位置改為累加車子實際移動量（`StandaloneCarKeyboardControl.cs`）。原本是速度積分加上轉向瞬移位移，車卡住時下轉向指令會虛增 0.10–0.15 m／3 s（`docs/test_log.md` 2026-12-10）。D03 寫的「累加物理引擎的實際速度」以此為準；這比速度積分更接近模擬器真值，與 D12 的關係見 [D21](D21-sim-odometry-ground-truth.md)。
