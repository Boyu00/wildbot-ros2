# 設計決策

> 每條決策一個檔案；這張表是索引。文中提到的 `docs/data/`、`docs/test_log.md`、`docs/ai/`、`docs/plan/`、`AGENTS.md`、PR 編號與 commit 雜湊都指未公開的開發 repo，這裡沒有附；重點結果整理在 [實測結果與經驗](../實測結果與經驗.md)。

**怎麼讀**

- 「採用」是定案。「提議」是寫好並已用在程式裡、但沒有完成驗收的做法，參考時要自己再驗證。
- 每條寫目前的決定、理由與待確認事項。

| 編號 | 決策 | 狀態 | 受影響路徑 |
| --- | --- | --- | --- |
| [D01](D01-scope.md) | 範圍：模擬三個任務與實體競賽 | 採用 | tasks.csv、configs/、ros2/wildbot_team_ros/ |
| [D02](D02-mapping.md) | 建圖：賽前自動探索建圖，比賽時在已存地圖上定位 | 採用（部分被 D22 取代） | ros2/wildbot_team_ros/launch/mapping.launch.py、bringup.launch.py、config/slam_toolbox.yaml、maps/ |
| [D03](D03-odometry.md) | 里程計：實車以 IMU 融合，模擬由橋接節點提供 | 採用 | ros2/wildbot_team_ros/config/ekf.yaml、unity_bridge_node.py、ros2/docker/ |
| [D04](D04-navigation.md) | 導航：Nav2＋Regulated Pure Pursuit＋collision_monitor | 採用 | ros2/wildbot_team_ros/config/nav2_params.yaml、nav2_navigator.py |
| [D05](D05-velocity-arbitration.md) | 速度仲裁：行為只在 Nav2 閒置時送速度 | 採用 | ros2/wildbot_team_ros/ros_io.py、mission_node.py |
| [D06](D06-detection-models.md) | 偵測模型：course_best.pt 用於模擬，鋁罐自己訓練 | 採用（模擬門把部分被 D28 取代） | weights/README.md、ros2/wildbot_team_ros/detector_node.py、common/detection.py |
| [D07](D07-target-localization.md) | 偵測與目標定位分成兩個節點 | 採用 | ros2/wildbot_team_ros/detector_node.py、target_localizer_node.py、common/geometry.py |
| [D08](D08-target-memory.md) | 目標記憶放在 MissionNode；目標以專用 costmap 層避讓 | 已被 D50 取代 | common/world.py、ros2/wildbot_team_ros/mission_node.py、config/nav2_params.yaml |
| [D09](D09-pure-python-core.md) | common/ 是純 Python，不依賴 ROS | 採用 | common/ |
| [D10](D10-shared-ros2-stack.md) | 模擬與實車跑同一套 ROS 2 堆疊 | 採用 | ros2/wildbot_team_ros/、configs/、launch 參數 robot、mission_profile |
| [D11](D11-amcl-reset-after-bridge.md) | 過橋後在橋出口重設 AMCL | 採用 | common/behaviors/bridge.py、mission_node.py |
| [D12](D12-ground-truth-only-for-eval.md) | Unity 真值只做驗收 | 採用（里程部分見 D21） | ros2/wildbot_team_ros/unity_bridge_node.py、tools/ |
| [D13](D13-logging.md) | 紀錄與監看：rosbag2＋Foxglove | 採用 | launch 檔 |
| [D14](D14-basic-safety.md) | 基本安全 | 採用（數值部分被 D25 取代） | common/safety.py、configs/ |
| [D15](D15-estop.md) | 急停與 SAFETY_STOP | 採用 | common/mission/states.py、mission_node.py |
| [D16](D16-deployment.md) | 部署：ros2/ 底下一個 ament_python 套件 | 採用 | ros2/、README.md |
| [D17](D17-low-obstacles-depth.md) | 低矮障礙：深度點雲進 costmap 專用障礙層 | 採用 | ros2/wildbot_team_ros/config/nav2_params.yaml、launch/mapping.launch.py、bringup.launch.py、ros2/docker/ |
| [D18](D18-sim-mapping-imu-heading.md) | 模擬建圖與任務的里程航向用 Unity IMU 轉角，不經 EKF | 採用 | unity_bridge_node.py、unity_codec.py、launch/mapping.launch.py、bringup.launch.py |
| [D19](D19-small-obstacle-padding.md) | 孤立小障礙在全域 costmap 另外加寬 | 提議 | common/obstacles.py、obstacle_padding_node.py、nav2_params.yaml、launch/mapping.launch.py |
| [D20](D20-position-only-arrival.md) | 建圖導航：到達只看位置，規劃失敗改用 NavFn | 提議 | ros2/wildbot_team_ros/config/、coverage_patrol_node.py |
| [D21](D21-sim-odometry-ground-truth.md) | 模擬里程使用 Unity 真值，列為 D12 的例外 | 採用 | unity_bridge_node.py、unity_codec.py、unity_patch/ |
| [D22](D22-sim-mapping-single-scene.md) | 模擬只建一次圖，三項任務共用 | 採用 | maps/、tools/save_map.sh、bringup.launch.py、tasks.csv |
| [D23](D23-patrol-camera-view.md) | 建圖巡邏的「看過」以相機視角判斷 | 提議 | common/coverage.py、coverage_patrol_node.py、config/coverage.yaml |
| [D24](D24-task-navigation-planner.md) | 模擬任務導航：NavFn 規劃位置，到點原地轉向 | 提議 | launch/navigation.launch.py、config/nav2_params.yaml |
| [D25](D25-safety-values-single-source.md) | 速度上限與手臂夾限只寫在 configs/safety.yaml | 採用 | configs/safety.yaml、common/safety.py、unity_bridge_node.py、mission_node.py、arm_skills.py |
| [D26](D26-auto-landmarks.md) | 地標自動標定：建圖存影格、離線辨識 | 提議 | common/landmarks.py、keyframe_recorder_node.py、tools/find_landmarks.py |
| [D27](D27-depth-self-filter.md) | 深度點雲濾掉自己的爪子 | 提議 | launch/mapping.launch.py、navigation.launch.py、config/self_filter.yaml、self_filter_node.py |
| [D28](D28-sim-door-color-detection.md) | 模擬門把改用顏色偵測（實車仍用 YOLO red_bar） | 採用 | common/detection.py、detector_node.py、config/detector_sim.yaml、config/mission.yaml |
| [D29](D29-real-recovery-no-clear-no-spin.md) | 實車建圖：恢復行為不清 costmap、不用 Spin，local 也讀深度記憶 | 提議 | launch/mapping.launch.py、config/nav2_params.yaml、config/navigate_real_recovery.xml |
| [D30](D30-real-global-depth-memory-only.md) | 實車全域 costmap 的深度只用記憶 | 提議 | launch/mapping.launch.py、config/nav2_params.yaml |
| [D31](D31-depth-default-on.md) | 深度感知預設開啟（建圖與任務） | 採用 | launch/mapping.launch.py、launch/bringup.launch.py、_nav2_setup.py、tests/test_nav2_setup.py |
| [D32](D32-explore-goal-hysteresis.md) | 探索目標遲滯：進行中的目標沒結束就不換 | 提議 | explore_goal_proxy_node.py、tools/explore_goal_proxy_check.py |
| [D33](D33-explore-goal-precheck.md) | 探索目標送出前預檢可達，並記住失敗的目標 | 提議 | explore_goal_proxy_node.py、tools/explore_goal_proxy_check.py、diagrams/component_*.puml |
| [D34](D34-explore-position-arrival-trail-retreat.md) | 探索目標只看位置到達；失敗後轉不開就脫困（先轉再直走），走不出去才用等待與直線倒退 | 提議 | explore_goal_proxy_node.py、_sense.py、navigate_real_explore.xml、nav2_params.yaml、mapping.launch.py、common/escape.py、diagrams/class_*.puml、diagrams/component_*.puml |
| [D35](D35-ekf-roll-pitch.md) | EKF 融合 IMU 的 roll、pitch，z 用 odom 鎖在 0 | 提議 | ros2/wildbot_team_ros/config/ekf.yaml |
| [D36](D36-patrol-goals-like-explore.md) | 巡邏目標比照探索目標處理（經代理、朝向朝向目標、位置到達、失敗後倒退；不記失敗目標） | 提議 | explore_goal_proxy_node.py、coverage_patrol_node.py、mapping.launch.py、tools/explore_goal_proxy_check.py、diagrams/component_*.puml |
| [D37](D37-arrive-radius-wider.md) | 探索與巡邏的到達半徑放寬（探索 0.15→0.20 m、巡邏 0.2→0.30 m） | 提議 | config/coverage.yaml、config/nav2_params.yaml |
| [D38](D38-cone-padding-avoid-slam-heading.md) | 巡邏選目標避開放棄處與探索結束位置、SLAM minimum_travel_heading 0.1（原 pad_m 0.13 已撤回） | 提議 | common/coverage.py、coverage_patrol_node.py、coverage.yaml、slam_toolbox.yaml |
| [D39](D39-obstacle-halo-local-costmap.md) | 實車全域 costmap 在孤立小障礙（不含牆）外加高成本膨脹帶（非 inscribed；用 padded_map 的幾何、每次重發） | 提議 | common/obstacles.py、obstacle_padding_node.py、mapping.launch.py |
| [D40](D40-navfn-grid-planner.md) | 實車備援規劃器 NavFn 換成格網最低成本版（wildbot_navfn_grid） | 提議 | ros2/wildbot_navfn_grid、mapping.launch.py、nav2_params.yaml |
| [D41](D41-depth-flying-pixel-filter.md) | 深度飛點濾除（SelfFilterNode，5×5；DepthMemory 位姿限制預設關） | 提議 | common/obstacles.py、self_filter_node.py、depth_memory_node.py、self_filter.yaml |
| [D42](D42-local-depth-memory-odom-frame.md) | 局部 costmap 的深度記憶改用 odom 座標（/team/depth_memory_odom），全域仍用 map 座標 | 已被 D44 取代 | depth_memory_node.py、nav2_params.yaml、mapping.launch.py、component_*.puml |
| [D43](D43-depth-memory-clearing.md) | 深度記憶的清除（視線連續看穿才移除）；預設關 | 提議 | common/obstacles.py、depth_memory_node.py、mapping.launch.py（depth_clear） |
| [D44](D44-local-depth-memory-replace-layer.md) | 局部 costmap 的深度記憶改成取代式的 StaticLayer（/team/depth_memory_grid，map 座標，隨 SLAM 修正對齊）；取代 D42 | 提議 | common/obstacles.py、depth_memory_node.py、nav2_params.yaml、mapping.launch.py、class_*.puml、component_*.puml |
| [D45](D45-halo-size-from-laser-map.md) | 膨脹帶的小障礙改看雷射地圖判斷大小（深度加大的角錐仍有帶） | 提議 | common/obstacles.py、obstacle_padding_node.py、class_*.puml |
| [D47](D47-depth-rotation-gate-local-stvl.md) | 深度轉動閘門（\|wz\| ≥ 0.1 rad/s 或停 0.5 s 內不收）＋實車局部即時深度層改 STVL 衰減 5 s；深度記憶不衰減 | 提議 | common/obstacles.py、self_filter_node.py、self_filter.yaml、mapping.launch.py、ros2/docker/Dockerfile、class_*.puml |
| [D48](D48-nav-map-isolated-cell-filter.md) | 建圖存出的 _nav 去掉孤立的單格深度障礙（原圖存 _nav_raw） | 提議 | tools/save_map.sh、tools/filter_isolated_obstacles.py、maps/ |
| [D49](D49-onnx-on-car.md) | 實車偵測在車上電腦用 ONNX（onnxruntime）推論 | 提議 | common/detection.py、weights/README.md、車上 Docker 映像 |
| [D50](D50-known-targets-avoided-by-depth-layer.md) | 目標記憶放在 MissionNode；已知目標不另設 costmap 層，由深度層避讓（取代 D08） | 採用 | common/world.py、common/mission/runner.py、ros2/wildbot_team_ros/mission_node.py、config/nav2_params.yaml、component_*.puml |

D46（窄縫預檢）沒有採用，編號保留不用。
