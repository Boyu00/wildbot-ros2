# D13　紀錄與監看：rosbag2＋Foxglove

- 狀態：採用
- 受影響路徑：launch 檔

## 決定

- 模擬與實車每次測試都錄 rosbag2（`/scan`、偵測結果、狀態、`cmd_vel`、`/joint_states`），失敗時用 Foxglove 回放分析。不另寫紀錄器。

## 理由

現成工具。

## 來源

[ROS 2 Jazzy：Recording and playing back data](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data.html)（2026-12-08 查閱）
