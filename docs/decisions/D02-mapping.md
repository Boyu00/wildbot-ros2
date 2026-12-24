# D02　建圖：賽前自動探索建圖，比賽時在已存地圖上定位

- 狀態：採用（「模擬每個場景各建一次」已被 [D22](D22-sim-mapping-single-scene.md) 取代）
- 受影響路徑：ros2/wildbot_team_ros/launch/mapping.launch.py、bringup.launch.py、config/slam_toolbox.yaml、maps/

## 決定

- `mapping.launch.py`：slam_toolbox（線上非同步）＋Nav2＋explore_lite 自主探索，不需遙控；存 map（pgm、yaml）與 posegraph。模擬每個場景各建一次，實車在 12/15 場地開放後建一次。
- `bringup.launch.py`：map_server＋AMCL 在已存地圖上定位。costmap 仍即時更新障礙物。

## 理由

助教確認可以在比賽前自動建圖。對手車會移動，比賽中邊跑邊建圖容易把它寫進地圖；在已存地圖上用 AMCL 是 Nav2 的標準流程。explore_lite 有 Jazzy 搭配 slam_toolbox 與 Nav2 的教學。

## 待確認

探索在狹窄場地可能卡住或漏掉角落：S02 在模擬記錄覆蓋情況，必要時加幾個手動指定的探索目標點。

## 來源

[m-explore-ros2](https://github.com/robo-friends/m-explore-ros2)、[slam_toolbox](https://index.ros.org/p/slam_toolbox/)、[Nav2 AMCL（Jazzy）](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/others/configuring_amcl/)（2026-12-08 查閱）
