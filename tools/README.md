# tools：工具索引

說明裡的 S13、M02 這類編號是我們的工作編號（S 模擬、N 導航、V 視覺、M 實車任務、E 環境）。用法寫在各檔開頭（`--help` 或檔頭註解）。說明取自各檔第一行，新增工具時在這裡加一列。

## 圖的檢查

不需 ROS。

| 工具 | 做什麼 |
| --- | --- |
| [check_diagrams.py](check_diagrams.py) | P02：檢查圖與程式是否一致。只用 Python 標準函式庫 |

## 建圖：操作與分析

| 工具 | 做什麼 |
| --- | --- |
| [save_map.sh](save_map.sh) | S02／N01／N03：mapping.launch.py 探索完後，存 map（pgm、yaml）與 slam_toolbox posegraph（決策 D02） |
| [teleop_keyboard.py](teleop_keyboard.py) | 備援建圖用鍵盤遙控：自動建圖（mapping.launch.py）失敗時，人開車讓 slam_toolbox 建圖 |
| [scan_match_pose.py](scan_match_pose.py) | 開場前核對起點：收一幀 /scan，對地圖暴力比對，印出車在 map 的位姿，並和航點檔的 home 比較 |
| [filter_isolated_obstacles.py](filter_isolated_obstacles.py) | N01：建圖最後存出的規劃用地圖（&lt;名稱&gt;_nav）去掉孤立的深度障礙 |
| [find_landmarks.py](find_landmarks.py) | S19：建圖後自動標出起始區、橋兩端、門前點，輸出與人工航點檔同格式的 yaml（決策 D26） |
| [check_landmarks.py](check_landmarks.py) | S19 驗收：自動產生的航點對照 Unity 場景座標（configs/landmarks_gold_sim.yaml） |
| [bag_report.py](bag_report.py) | 一趟建圖 bag → 可討論的報告（N01；只讀 bag，不連 ROS 圖，車不會動） |
| [bag_analysis.py](bag_analysis.py) | bag_report.py 用的純數值分析函式（N01；不依賴 ROS，單元測試見 tests/test_bag_analysis.py） |
| [escape_bag_check.py](escape_bag_check.py) | 用錄製的建圖 bag 檢查脫困邏輯（N01；需要 ROS 2，在容器內跑） |
| [explore_goal_proxy_check.py](explore_goal_proxy_check.py) | 探索目標代理的行為檢查（需要 ROS 2；在容器內跑：python3 tools/explore_goal_proxy_check.py，exit 0 才算通過） |

## 實車：操作、量測與驗收

會動車或手臂的工具，執行時人要在旁邊。

| 工具 | 做什麼 |
| --- | --- |
| [m02_grasp_only.py](m02_grasp_only.py) | M02 實車抓罐（不開 Nav2、不開 AMCL）：偵測 → 定位 → TargetApproach 對位前進 → 夾取 → 確認 → CARRY |
| [m02_move_hold.sh](m02_move_hold.sh) | M02（2026-12-17）實車手臂「到不了就停在當前位置」流程，組員 A／組員 B 的做法 |
| [real_arm_teach.py](real_arm_teach.py) | 實車手臂教點工具（M01）：量 configs/arm_poses_real.yaml 的姿態與夾爪角度 |
| [m01_arm_mapping_fit.py](m01_arm_mapping_fit.py) | M01：由「實車角度 ↔ Unity 偏移」的對照點，算 configs/arm_sim_mapping.yaml 的 real_zero_deg 與 sign |
| [m01_gripper_margin.py](m01_gripper_margin.py) | M01：由空夾與夾罐的夾爪角度，算 configs/arm_poses_real.yaml 的 gripper_empty_margin_deg |
| [e01_battery_log.sh](e01_battery_log.sh) | E01：量實車電池續航（充飽到低電自動關機的開機時間） |
| [e04_stop_check.py](e04_stop_check.py) | E04 驗收輔助：量「觸發停車」到「送出零速」與「車真的停下」的時間 |
| [e07_spin_check.py](e07_spin_check.py) | E07：實車原地轉一圈，比較 EKF、純 odom 與雷射比對的實際角度 |
| [slip_spin_check.py](slip_spin_check.py) | 原地轉打滑實驗（A 探索實驗）：角速度一檔一檔加上去，看實際轉速何時跟不上指令 |
| [measure_gap.py](measure_gap.py) | S22：量實車（或模擬）的落差：陀螺零偏、原地轉死區、直行比例、指令延遲、里程一致性 |
| [measure_rates.py](measure_rates.py) | 量各 topic 的頻率與延遲（不發任何指令，車不會動） |
| [imu_filter_check.py](imu_filter_check.py) | 餵已知零偏的合成 IMU 資料給 /imu/data_raw → /imu/data 的校正節點，量輸出還剩多少零偏（S22 項目 5） |
| [v05_bench_detector.py](v05_bench_detector.py) | V05：量車上 DetectorNode 的 FPS、延遲與 CPU（在 wildbot-team 容器裡跑，節點要先啟動） |
| [v05_depth_measure.py](v05_depth_measure.py) | V05 深度定位量測：收集 /team/detections_3d 一段時間，算中位數與誤差。只訂閱，不發布 |
| [brick_step_check.py](brick_step_check.py) | 磚塊（約 1.7 cm 高）能不能從深度圖和地板分出來：只訂閱深度圖，不發布、不動車 |

## 模擬：操作、量測與驗收

| 工具 | 做什麼 |
| --- | --- |
| [sim_env.sh](sim_env.sh) | E05／E06：用官方 ros:jazzy 容器跑課程 sensor_test，讓 Windows 上的 Unity 連得到 |
| [sim_arm_teach.py](sim_arm_teach.py) | 模擬手臂教點工具（S06）：經 unity_bridge_node 移動 Unity 手臂，量 configs/arm_poses_sim.yaml 的姿態 |
| [sim_disturb.py](sim_disturb.py) | S20：過橋在擾動下的批次模擬，不需要 ROS 或 Unity |
| [unity_disturb_proxy.py](unity_disturb_proxy.py) | S21：Unity 與 UnityBridgeNode 之間的擾動代理，讓 S02、S03、S04 的正式堆疊在延遲、打滑、雜訊下跑 |
| [s03_nav_check.py](s03_nav_check.py) | S03 驗收：用已存地圖的 AMCL＋Nav2 依序開到航點檔的點（見 acceptance_goals），量到達誤差與閒置時的速度訊息 |
| [s03_truth_tap.py](s03_truth_tap.py) | S03 驗收用的真值側錄（決策 D12：只給驗收腳本，不進控制迴路） |
| [s12_localize_check.py](s12_localize_check.py) | S12 驗收：TargetLocalizerNode 的目標位置對 Unity 真值，10 個車位、0.3–1.5 m、誤差 ≤ 0.05 m |
| [s13_grasp_calib.py](s13_grasp_calib.py) | S13 夾取校正：在 Unity 量 approach_params_sim 的 blind_forward_m 與 arm_poses_sim.yaml 的 gripper_empty_margin_deg |
| [s13_trial_check.py](s13_trial_check.py) | S13 驗收：MissionNode 以 mission_profile:=sim_task1 自主完成任務一，一次成功的連續試跑（驗收 2026-12-17 由 5 次 ≥ 4 次改成一次，PR #63） |
| [s15_heading_check.py](s15_heading_check.py) | S15 驗收輔助：比較開迴路 odom（融合前）與 EKF（融合後）的航向誤差 |
| [s16_depth_check.py](s16_depth_check.py) | S16 驗收：比對 Unity 真值深度與 UnityBridgeNode 發布的對齊深度，並量測頻率 |
| [s18_bridge_check.py](s18_bridge_check.py) | S18：在 Unity 實測 UnityBridgeNode 是否照實車行為（只用於模擬） |
| [s18_scan_noise.py](s18_scan_noise.py) | S18：從 rosbag 量 /scan 的距離雜訊，對照模擬的 scan_range_noise_std_m |
| [s18_snapshot_detect.py](s18_snapshot_detect.py) | S18：Unity 熊貓與門把各拍 10 張，確認 course_best.pt 仍偵測得到 |

## 鋁罐資料集與訓練（vision/）

| 工具 | 做什麼 |
| --- | --- |
| [vision/extract_frames.py](vision/extract_frames.py) | V01：手機影片 → 抽幀，存到 datasets/coke_can/images/&lt;場次&gt;/ |
| [vision/capture_frames.py](vision/capture_frames.py) | V05：車上相機 → 存圖，給車上相機的測試集與場地干擾物用（D06：測試集用車上相機另外拍） |
| [vision/prelabel.py](vision/prelabel.py) | V02：用開放詞彙模型預標 coke_can，輸出 YOLO 格式到 datasets/coke_can/labels/&lt;場次&gt;/ |
| [vision/make_split.py](vision/make_split.py) | V03 前置：依場次切 train／val／test，產生 Ultralytics 的 data.yaml |
| [vision/dataset_utils.py](vision/dataset_utils.py) | 鋁罐資料集（V01–V03）共用的純 Python 工具：不需要 cv2 或 ultralytics，可單元測試 |
| [vision/train_can.py](vision/train_can.py) | V03：從預訓練權重微調 coke_can，完成後把 best.pt 複製到 weights/ 並印出 SHA-256（填 weights/README.md） |
| [vision/eval_can.py](vision/eval_can.py) | V03／V05：在測試集上評估鋁罐模型 |
