# D16　部署：ros2/ 底下一個 ament_python 套件

- 狀態：採用
- 受影響路徑：ros2/、README.md

## 決定

- `ros2/wildbot_team_ros/`（`package.xml`、`setup.py`、節點、`launch/`、`config/`、`maps/`）。實車把整個 repo clone 到 `~/wildbot_workspace/workspaces/src/wildbot_team`；上游把 `workspaces/src` 掛載到容器的 `/workspaces/src`。
- `ros2/docker/Dockerfile`：上游 Dockerfile 再加 nav2-bringup、slam-toolbox、explore_lite、robot-localization、vision-msgs、ultralytics、wit_ros2_imu，並設 `PYTHONPATH=/workspaces/src/wildbot_team`。筆電模擬用同一個 Dockerfile。

## 理由

這是上游 README 指定的自訂套件做法；`common/` 不必複製。

## 待確認

無。explore_lite 沒有 Jazzy 的 apt 套件，由 Dockerfile 從原始碼建置（E03）。

## 來源

[wildbot-ncku/wildbot_workspace](https://github.com/wildbot-ncku/wildbot_workspace)（commit b13c4b9）、[ROS 2 Jazzy：建立 Python 套件](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Creating-Your-First-ROS2-Package.html)（2026-12-08 查閱）
