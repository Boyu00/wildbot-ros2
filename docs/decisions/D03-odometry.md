# D03　里程計：實車以 IMU 融合，模擬由橋接節點提供

- 狀態：採用
- 受影響路徑：ros2/wildbot_team_ros/config/ekf.yaml、unity_bridge_node.py、ros2/docker/

## 決定

- 實車：上游 `/base_controller/odom` 是開迴路推算（沒有編碼器回授，`enable_odom_tf: false`）。接上 CMP10A IMU（`wit_ros2_imu`，`/imu/data` 約 10 Hz，`publish_tf` 關閉），由 robot_localization EKF 融合 IMU 角速度與 odom 線速度，發布 `odom→base_link`。
- 模擬：`UnityBridgeNode` 由 LiDAR 訊息裡的 odom 欄位發布 `/base_controller/odom` 與 `odom→base_link`。Unity 的 odom 是累加物理引擎的實際速度，車被擋住就不再增加，比實車準。
- 模擬演練（S15）：Unity 任務場景原本沒有 IMU，自行加上並經 9092 送出；`UnityBridgeNode` 加雜訊後發布 `/imu/data`。`sim_odom:=commanded` 時改由輪速指令開迴路推算 odom，用和實車相同的 `ekf.yaml` 融合，讓 EKF 在上車前先除錯。錄影的正式試跑用 `sim_odom:=physics`。
- 退路：E07 量到融合後原地轉 360° 誤差仍 > 10° 時，加入雷射里程計（rf2o，需自行從原始碼建置）。

## 理由

開迴路 odom 在打滑、被門擋住時仍會增加；IMU 陀螺儀能直接量到轉動。上游 README 說 `odom→base_link` 應由定位堆疊提供。

## 待確認

無。IMU 外參在 `config/imu.yaml`；E07 實測 10 Hz 融合後原地轉一圈誤差在 10° 內（`docs/platform_notes.md`「里程融合」），不加雷射里程計。

## 來源

[wildbot-ncku/wildbot_workspace](https://github.com/wildbot-ncku/wildbot_workspace)（commit b13c4b9） 的 README_kros_car.md；[yahaoom_CMP10A_IMU](https://github.com/alianlbj23/yahaoom_CMP10A_IMU)；[robot_localization](https://index.ros.org/p/robot_localization/)（2026-12-08 查閱）
