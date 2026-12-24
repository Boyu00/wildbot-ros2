# D05　速度仲裁：行為只在 Nav2 閒置時送速度

- 狀態：採用
- 受影響路徑：ros2/wildbot_team_ros/ros_io.py、mission_node.py

## 決定

- Nav2 的速度經 `collision_monitor` 送出；本組行為（對位、過橋、推門）的速度經 `SafetyGate` 由 `RosIO` 直接送到 `/base_controller/cmd_vel`，只在 Nav2 沒有進行中的目標時送。
- S03 在模擬用 `ros2 topic info -v` 與 rosbag 確認 Nav2 閒置時不再發布速度；若仍會發布，改用 twist_mux。

## 理由

推門必須接觸門板，`collision_monitor` 會擋下，所以行為不能走 Nav2 的安全層。
