# D35　EKF 融合 IMU 的 roll、pitch，z 用 odom 鎖在 0

- 狀態：提議（組員 B 要求，2026-12-18；只做過 bag replay，**沒有上實車**）
- 受影響路徑：ros2/wildbot_team_ros/config/ekf.yaml

## 決定

延伸 D03：EKF 除了 IMU 的 yaw 角速度與 odom 的 vx、vy，再融合 IMU 的 roll、pitch（`imu0_config`），`two_d_mode: false`，並讓 `odom0_config` 的 z 為 true（輪式 odom 的 z 恆為 0）。`odom→base_link` 因此帶 roll、pitch，z 維持 0。yaw 仍只用角速度（CMP10A 沒有磁力計，絕對 yaw 會漂）。`imu0_relative` 維持 false（見限制）。

## 理由

- 之前 `two_d_mode: true` 讓 TF 永遠水平；過橋坡道或車輪墊高時，深度與雷射投影的高度、位置都會因傾斜而錯。IMU 本來就量得到。
- 只開 roll、pitch 不鎖 z 會漂：車前進時 pitch 不為 0 就有垂直速度，z 會累積。replay 同一份 run2 bag（`mapping_real_20261217_095515`，`/imu/data`、`/base_controller/odom`）：只開 roll、pitch，140 s 後 z = 0.099 m；加上 odom z 後 z = 0.000。
- 不退步：同一份 bag 的終點 x、y、yaw 與舊設定相比差 x −0.001 m、y +0.001 m、yaw +0.03°（舊 x 2.951、y 2.696、yaw −134.7°）。
- 模擬的 IMU 不提供姿態（`orientation_covariance[0] = -1`，REP 145），用合成資料測試：roll、pitch 維持 0、z = 0、yaw 照角速度積分、EKF 沒有警告。

## 限制

- IMU 水平校正：run2 靜止在平地時，IMU 讀 roll −0.6°、pitch +0.9°（含安裝偏差），目前直接進 TF，1 m 處約 1.6 cm 高度誤差。`imu0_relative: true` 會以第一筆讀值當水平，replay 結果終點 pitch +2.0°，比絕對值更差，所以不用。要消除偏差需在確定水平的地面量 `base_link→imu_link` 的 roll、pitch（E07 待確認項）。
- 這次 run2 的 IMU roll、pitch 全程只在 ±2° 內（`docs/data/2026-12-18_N01_E14至E16與深度偏差調查/`），所以對那趟的深度偏差沒有影響；過橋坡道才有明顯值，沒量過。
- 只 replay 過 bag、沒有上車；TF 現在帶 roll、pitch，下游（costmap 的高度篩選、相機與雷射投影、AMCL）的行為沒有實車確認。
- 若 odom 的 z 共變異數是 0，EKF 會非常信任 z = 0（這是想要的行為）；沒有檢查實車 `/base_controller/odom` 的 pose covariance。
