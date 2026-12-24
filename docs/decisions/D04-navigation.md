# D04　導航：Nav2＋Regulated Pure Pursuit＋collision_monitor

- 狀態：採用
- 受影響路徑：ros2/wildbot_team_ros/config/nav2_params.yaml、nav2_navigator.py

## 決定

- 不自寫 A* 與路徑跟隨。控制器用 Regulated Pure Pursuit，`collision_monitor` 放在最後一層。
- 所有 Nav2 節點設 `enable_stamped_cmd_vel: true`，最後輸出到 `/base_controller/cmd_vel`（TwistStamped）。
- 任務端用 `nav2_simple_commander` 包成 `Nav2Navigator`。

## 理由

WildBot 底盤收 TwistStamped，Jazzy 的 Nav2 預設 Twist；不設定車子不會動。

## 來源

[Nav2 改用 TwistStamped 公告](https://discourse.openrobotics.org/t/notice-nav2-migrated-to-twiststamped-to-replace-twist-for-cmd-vel-topics/40944)、[Regulated Pure Pursuit（Jazzy）](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/)、[Collision Monitor](https://docs.nav2.org/tutorials/docs/using_collision_monitor.html)、[Simple Commander API](https://docs.nav2.org/commander_api/index.html)（2026-12-08 查閱）
