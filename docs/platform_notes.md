# 平台注意事項

各平台實測得到、寫程式或跑測試前要知道的事。只寫目前狀態。

## Windows 桌機上的 WSL2（Ubuntu-24.04＋ROS 2 Jazzy）

- **DDS**：`networkingMode=mirrored` 下 Fast DDS 找不到其他節點，要設 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`（套件 `ros-jazzy-rmw-cyclonedds-cpp`）。
- **時鐘會間歇性變慢**：WSL 的 monotonic 時鐘有時比 Windows 慢 5–11%，系統時間再由 WSL 的時間同步每約 35 s 往前跳 2.9–3.6 s 補回；有時又完全正常（比值 1.0000、無跳躍）。和 Unity／節點負載無關（全部停止時也會發生），切換 `hyperv_clocksource_tsc_page`、更新 WSL 到 3.0.5 都沒改善。
  - 影響：ROS 時間戳跳躍，看起來像 /scan、odom、相機同時停 ~3 s；AMCL、slam_toolbox、TF 可能報 time jump 或外插錯誤。
  - 量時間有關的參數（輪速標定等）時，要同時對照 Windows 時鐘（`powershell.exe` 取 `[Diagnostics.Stopwatch]`）。
  - 導航長跑前先對照 Windows 時鐘量 90 s，確認沒有變慢再跑。
  - Docker Desktop（WSL2 後端）的容器同樣會發生：B 的筆電（Docker Desktop 28.3.2）也量到每 5 s 慢約 8%、每 30–35 s 往前跳 1.4–2.0 s。
  - 參考：[Ubuntu on WSL 時間同步說明](https://documentation.ubuntu.com/wsl/stable/explanation/time-sync/)、[WSL2 clock drift 案例](https://deephaven.io/core/docs/reference/community-questions/wsl2-clock-drift/)。
- **Docker**：桌機沒有 Docker Desktop；WSL Ubuntu-24.04 依 [Docker 官方 apt 安裝](https://docs.docker.com/engine/install/ubuntu/) 裝 Docker Engine（`/etc/wsl.conf` 已有 `systemd=true`）。在 WSL 裡建置與執行本組映像（`ros2/docker/Dockerfile` 檔頭有指令），掛載用 `/mnt/d/...` 路徑。映像沒有預設 `RMW_IMPLEMENTATION`，執行時要自己設。
- **ros2 CLI**：`ros2 param get` 等指令不加 `--no-daemon` 可能卡住。
- **節點重啟**：舊的 `unity_bridge_node` 行程沒完全結束前，新節點綁 9090–9093 會失敗（`OSError 98 address already in use`），要等舊行程結束再啟動。

## Unity 模擬（2023.1.22f1）

- **手臂偏移是絕對角度**：`/student/arm/control` 的 axis1、axis2、gripper 是目標角，重複送不累加；每次都要三個值一起送，送 0 會把手臂拉到全 0。Task1_Panda 按 Play 時的匯入姿勢約 [31.25, 150.0, 50.1]°。
- **手臂夾限 ±150°**：`StudentArmBridge.cs` 把 axis1、axis2、gripper 夾在 ±150°；匯入姿勢的 axis2 ≈ 150° 已在上限，只能往小的方向動（夾爪那節往上翻）。
- **夾爪沒有關節極限**：gripper 越大越開，約 0° 指尖相碰，再小會交叉穿過；要靠 ArmLimits 的夾爪下限擋住（換算表見 `configs/arm_sim_mapping.yaml`）。
- **門把是物理多點鎖**（`Task2_3_BridgeDoor`，`Racing2026/CompetitionVenue/doooor_c`）：沒有開門腳本，門板與把手轉軸都是無限位、無彈簧的 Revolute；轉動把手會帶動上下門閂桿（下門閂桿 10 kg）。手臂 `forceLimit` 5 N·m，壓橫桿中段壓不動，要壓球端（往下壓是開門方向），壓住再前推門才開。手臂支架太靠近時會先頂到球。
- **Unity 手臂觀察時間 5 s**，期間收到的指令會被丟掉（決策 D10）。
- **專案設定**：Built-in 渲染管線、Gamma 色彩空間；Windows 的圖形 API 只有 Vulkan（不是 D3D11）。`AsyncGPUReadback` 可用。
- **對齊深度（S16）**：`RGBDcamera` 底下的 `depth_camera` 由 `StudentCameraBridge` 接管，與彩色同位置、同視角（垂直 45.5°，640×400）、近 0.1 m、遠 20 m。Transparent 材質不會出現在深度裡。夾爪本體離相機約 0.12 m、手臂約 0.10 m，深度依 0.15 m 下限回傳 0。
- **影像時間戳是橋接節點收到的時間**，不是拍攝時間；彩色與深度同一個時間戳。中間有 1–3 幀的 GPU 讀回與編碼延遲，車在動時用 TF 查相機位置會有「延遲 × 車速」的誤差。
- **模擬深度雜訊每個像素獨立**：框內取中位數幾乎會把它平均掉，所以模擬的定位誤差會比實車小（實車的深度雜訊在空間上相關，邊緣有空洞）。E01、V05 實測後再校正。
- **colcon 要加 `--symlink-install`**：否則 `unity_bridge_node` 會去 install 目錄找 `configs/arm_sim_mapping.yaml` 而找不到。
- **原地轉會偏移**：車不是繞四輪中心轉，原地轉一圈車身位置會偏 0.3–0.5 m；Task1_Panda 在兩個 pyramid 之間（最近障礙物約 0.78 m）轉 360° 不會撞到。
- **IMU（S15）**：`StudentLidarBridge.cs` 的 S15 版隨 9092 送 IMU 欄位；沒套時 `/imu/data` 不發布。

## 實車（WildBot）

### 手臂伸出姿勢（建圖與使用相機、深度時的基本姿勢）

建圖、用深度相機時手臂都維持這個姿勢，不收合（組員 B，2026-12-13）。實車 Nav2 的車體外框依此姿勢（`config/robot_geometry.yaml` 的 `real`）。

2026-12-13 實測。`arm_1` 149.3°、`arm_2` 81.8°、夾爪 211.4°（夾爪前端水平，尖端與根部離地都是 12 cm，尺量）；角度指令一律用**弧度**，三軸一起送（在上游容器內）：

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [arm_1_joint, arm_2_joint, gripper_joint], points: [{positions: [2.605, 1.428, 3.690], time_from_start: {sec: 3}}]}}"
```

- 這行指令**不經 `ArmLimits`**，只能原樣使用；程式裡要經 `ArmLimits` 夾限。
- 夾爪目標用實際停住的 211.4°；目標給 210° 時舵機停在 211.4° 持續出力，溫度升到 58 °C，改成 211.4° 後降到 52 °C。
- **不要從任意姿勢直接送這行**。已走過的路徑：起始姿勢 (56°, 57°) 只轉 `arm_1` 90°→120°→150°，再把 `arm_2` 加到 82°。其他姿勢先分段移回已知路徑，有人在旁看著。
- 此姿勢下的相機：夾爪只佔畫面下方，前方看得清楚。深度擬合地板（`arm_2` 58° 時量，相機固定不受手臂影響）：**俯角 25.3°、滾轉 -0.2°、鏡頭高 25.0 cm**（模擬是 16°、29.3 cm）。
- `arm_1` 撐著會發熱（本次讀到最高 54 °C），長時間停留前要先量能撐多久（待確認）。
- 車頭（含夾爪）在車中心前方約 35 cm：Nav2 外框已依此設定（`robot_geometry.yaml`），深度點雲由 `self_filter_node` 濾掉夾爪，過橋改用 `BRIDGE` 姿勢抬高手臂。
- 收合姿勢（例如 (60°, 15°)）會讓相機幾乎全被擋住。

### 電腦與軟體

- ASUS `ELM_PN54`，AMD Ryzen AI 7 350（16 執行緒），約 30 GB RAM；Ubuntu 24.04.4，核心 7.0.0-31。
- 啟動：`./launch_shell.sh`（保持開著）→ `./scripts/00_start_all.sh`。
- `ROS_DOMAIN_ID=0`（`docker/compose/.env`）。本組要用的值待確認（改它是改上游設定）。
- 電池續航：未量（場地旁有電源，隨時可充電）。

### 人工急停 `/team/estop`（D15）

- 急停要**連送**，看到任務狀態變成 `ESTOP`（INIT、LOCALIZE 時是 `DONE`）再停手，不用 `--once`：剛啟動的
  `ros2 topic pub` 只要看到任何一個訂閱者（例如 rosbag）就送出，`mission_node` 還沒配對完成時那一則會遺失
  （2026-12-18 實車 `--once` 第一次沒效）。

  ```bash
  ros2 topic pub -r 10 /team/estop std_msgs/msg/Bool "{data: true}"       # 一直送到 Ctrl+C
  ros2 topic echo --once /team/mission_state                               # 另一個終端機確認
  ros2 topic pub -r 10 -t 10 /team/estop std_msgs/msg/Bool "{data: false}" # 解除（ESTOP → RECOVERY）
  ```

- `mission_node` 收到值改變時會記 `收到 /team/estop True／False`；log 沒有這行就是沒收到（DDS），有這行卻沒進
  `ESTOP` 才是任務節點的問題。
- 送的那個容器要和 `mission_node` 在同一個 `ROS_DOMAIN_ID`、同一個 docker 網路。`ros2 topic info -v /team/estop`
  的訂閱者要有 `mission_node`。
- 實車量測用 `python3 tools/e04_stop_check.py estop`：先確認看得到 `mission_node` 的訂閱才觸發，觸發後連送。
- 急停不通時能可靠停車的是 Ctrl+C（2026-12-18 實車 0.79 s 停住）與關電源。

### Topic 與頻率

| Topic | Hz | 備註 |
| --- | --- | --- |
| `/scan` | 10.0 | frame `lidar`，0–360° 每 0.8°，0.05–20 m |
| `/camera/color/image_raw/compressed`、`/out/compressed` | 30.1 | 後者由上游 compress 容器發布 |
| `/camera/color/camera_info` | 約 30 | 1280×720，`camera_color_optical_frame` |
| `/camera/depth/camera_info` | 約 10 | 1280×800，`camera_depth_optical_frame`（launch 設 30 fps） |
| `/base_controller/odom`、`/joint_states` | 15.0 | |
| `/arm_joint_temperatures` | 8.0 | 順序 `arm_1`、`arm_2`、夾爪（°C） |
| `/imu/data` | 10.0 | 要另外啟動驅動，見下 |

- 速度指令：`/base_controller/cmd_vel`（`TwistStamped`，訂閱端 BEST_EFFORT），`cmd_vel_timeout` 0.5 s；`angular.z` 為正＝左轉。
- **彩色內參全是 0**（`k[8]=1` 除外），原因待確認。深度內參 fx=fy=953.52、cx=644.37、cy=393.15。
- **沒有對齊彩色的深度**：相機由 `docker-compose_camera_gemini.yml` 啟動 `gemini_ew.launch.py`，`depth_registration=false`、`align_mode=HW`、`color_info_url=''` 是 launch 預設值。目前由 `TargetLocalizerNode` 用軟體對齊；開啟 `depth_registration` 是否可行待確認。
- 相機型號回報 `SV1301S_U3`，韌體 RD3013。

### TF

- `base_link` 下有輪子、手臂、`lidar`（x=0、z=0.18）、`laser`（x=0.165、z=0.18）。`/scan` 用 `lidar`。
- 上游沒有 `base_link→camera_link` 與 `odom→base_link`（`enable_odom_tf: false`）；本組的 `bringup.launch.py robot:=real` 分別由 `camera_tf.yaml` 的靜態 TF 與 EKF 補上。
- URDF 的前後左右看起來和行駛方向差 180°（控制器左輪 `wheel_1` 在 URDF 位於右側），待確認。
- `/tf` 三個發布者的 durability 不一致（`base_controller` 是 TRANSIENT_LOCAL）。錄 bag 要指定 `/tf` 用 volatile，否則收不到關節 TF：`ros2 bag record --qos-profile-overrides-path <yaml>`，內容 `/tf: {reliability: reliable, durability: volatile, history: keep_last, depth: 100}`。

### 尺寸（尺量，基準為四輪中心）

| 項目 | 值 |
| --- | --- |
| 車體長×寬 | 40.5×34.5 cm；左右輪中心距 27.5 cm（控制器 `wheel_separation` 0.274） |
| 手臂伸出姿勢的總長 | 57–57.5 cm（爪尖約在中心前方 37 cm） |
| 雷射掃描平面 | 離地約 30 cm，前方 3.5 cm（TF 寫的不同） |
| 相機模組 | 離地 24.5–25 cm，前方 10.25 cm，模組置中、鏡頭偏左 1.5–2.5 cm |
| IMU 安裝位置 | 前方 12.75 cm，右 0.5 cm，離地約 16 cm，X 軸朝前 |
| 可樂罐高 | 11.5 cm（雷射掃不到） |

### 行駛（塑膠地板）

- **原地轉**：0.5 rad/s 轉得動，有輪胎拖地聲。odom 轉到約 360° 停：
  - 逆時針：實際比 odom 多 3–7%（目測 2 次；IMU 積分 375.6° 對 odom 363.9°）。
  - 順時針：實際比 odom 少約 5%（目測 1 次，約 350° 對 368.6°）。
  - 四輪中心偏移（由左前角位移換算）：逆時針約 4 cm、順時針約 12 cm，各 1 次。
- **最小原地轉速**：指令 0.05 rad/s 就能轉；轉速比例中位 1.04（逆時針、0.05–1.0 rad/s）。
- **直行** 0.2 m/s、3 s：速度比例前進 0.98／1.00、後退 1.02／0.99；偏航 ≤ 0.002 rad/s。
- **指令到 IMU 有反應**：中位 0.31 s（含 IMU 10 Hz 取樣）。
- `tools/measure_gap.py` 的雷射前移寫死 0.084 m（實量 0.035）；它的離線 `odom` 子指令在實車 bag 配不到資料（推測要求 scan 與 odom 時間戳相同，待確認）。

### IMU（CMP10A）

- CP2102，裝置名 `/dev/imu`（組員 B 命名），9600 baud，10 Hz。
- 上游容器沒有掛序列埠；本次用同一映像另開容器（`--device /dev/imu`、同一 docker 網路）跑 `wit_ros2_imu`（`publish_tf:=false`，未校正）。
- **不要用磁力計**：9 軸時原地轉一圈，`orientation` 的 yaw 嚴重失真、停車後還在漂。模組已用 `imu_calibrate` 由 9 軸切為 **6 軸**並存入模組（2026-12-13）。6 軸轉一圈實測：角速度積分 373.3°、姿態角 yaw 377.1°（odom 363.9°），停車後 14 s 內 yaw 不變。6 軸 yaw 由陀螺累加、長時間會漂（量值待確認），EKF 融合角速度。切換後官方建議重做加速度計校正、Z 軸歸零（未做）。
- 6 軸靜置：`/imu/data` 10.03 Hz，加速度 9.827±0.014 m/s²。
- 靜置 60 s 陀螺讀值全為 0（推測模組內部歸零，待確認），加速度 9.828±0.008 m/s²。

### 實車建圖啟動（N01）

本組映像容器（`--network compose_my_bridge_network`、`--device /dev/imu`、掛 `/workspaces`）內，先 `colcon build --symlink-install --packages-select wildbot_navfn_grid wildbot_team_ros`，source `/ext` 與 `install`，`PYTHONPATH` 加 repo 根目錄，再分兩個終端機：

```bash
ros2 launch wildbot_team_ros bringup.launch.py robot:=real nav2:=false mission:=false record:=false   # mission 預設 true，會讓車動
ros2 launch wildbot_team_ros mapping.launch.py robot:=real
tools/save_map.sh <名稱>     # 探索與巡邏完、mapping 還在跑時；連 _nav 一起存
```

- MS200 每圈點數不固定（444–453），`slam_toolbox` 只收和第一筆點數相同的掃描。`mapping.launch.py` 的 `scan_resample_node` 把 `/scan` 補成固定 450 點的 `/team/scan` 給 `slam_toolbox`；AMCL、costmap 仍讀 `/scan`。
- **建圖前重啟 bringup**：map 框就是 SLAM 啟動當下的 odom，EKF 不重啟，位置與航向會沿用前幾次（2026-12-15 run 3 地圖整體轉了 −30.6°，車一開始在 map 的 (1.85, 2.18)）。車放到起點後，先停掉 bringup 再啟動，地圖才會和房間對齊。
- 實車探索目標先經 `explore_goal_proxy_node`（只在 `robot:=real explore:=true` 啟動）：explore_lite 的目標是邊界未知格的平均位置，常落在未知或障礙旁，代理把它挪到全域 costmap 的可停靠格（離不可通行格 0.15 m），並依序處理「取消全部＋回起點」。行為檢查：`python3 tools/explore_goal_proxy_check.py`（容器內，`ROS_DOMAIN_ID` 要用一個沒人用的值）。
- 場地角落最窄約 0.55 m（組員量測），車寬 0.346 m 仍可進入，但要到較寬處才能轉向；全域外框不加寬（加寬 ≥ 0.117 m 才擋得掉 run 2 的 0.58 m 縫，同時也會擋掉這個角落）。
- 巡邏與深度障礙預設開啟，要用到相機 TF（`bringup.launch.py` 已發布）；只要雷射地圖時加 `patrol:=false depth_obstacles:=false`，存圖加 `--no-nav`。
- 自動建圖卡住時的備援：`ros2 launch wildbot_team_ros teleop_mapping.launch.py`，另開終端機跑 `python3 tools/teleop_keyboard.py`。
- 只看啟動、不讓車自己探索：mapping 加 `explore:=false`。
- 雷射高 30 cm，看不到矮物（手臂爪尖離地約 12 cm，也在掃描面下）；矮物靠前方的深度相機，側後方看不到。
- `/scan` 的 x 軸就是行進方向（E01 直走錄包逐張比對：前進 +0.71 m、odom 0.79；後退 −0.82 m、odom 0.81）。

### 建圖資料鏈的頻率與延遲（車靜止，60 s；`python3 tools/measure_rates.py`）

延遲＝收到時間 − `header.stamp`，不含驅動蓋 stamp 之前的感測與序列傳輸。

| 方向 | topic | Hz | 延遲 中位／95%／最大 ms | 頻率由誰決定 |
| --- | --- | --- | --- | --- |
| 輸入 | `/scan` | 10.05 | 98.8／101.4／102.1 | 雷射轉速；延遲約一圈時間（推測 stamp 是一圈開始） |
| 輸入 | `/imu/data` | 10.03 | 0.6／0.9／1.3 | CMP10A 模組設定 |
| 輸入 | `/base_controller/odom` | 15.00 | 0.5／0.7／1.3 | 上游 `controllers.yaml` 15 |
| 中間 | `/team/scan` | 10.05 | 99.4／102.1／102.5 | 跟 `/scan`；節點處理中位 0.6、最大 1.3 ms |
| 輸出 | `/odometry/filtered`、TF `odom→base_link` | 20.01 | 9.5／27.5／34.2 | `ekf.yaml` 設 30，實得 20 |
| 輸出 | `/map` | 0.50 | 155／196／668 | `map_update_interval` 2 s |
| 輸出 | `/team/padded_map` | 0.51 | 158／200／799 | 跟 `/map`；節點處理中位 3.2、最大 131 ms |

- EKF 只有 20 Hz：推測是沒有新量測的週期不發布（IMU 10＋odom 15 Hz），未驗證。
- 指令到 IMU 有反應的延遲中位 0.31 s（E01），不在上表。

### 里程融合（E07；`config/ekf.yaml`、`config/imu.yaml`）

- 啟動：`bringup.launch.py robot:=real` 帶起 EKF、`wit_ros2_imu`、`base_link→imu_link` 靜態 TF；驅動已在別的容器跑時加 `imu_driver:=false`。容器要有 `--device /dev/imu`。只驗里程時加 `nav2:=false mission:=false`（`mission` 預設 true，會讓車動）。
- `/dev/imu` 由 `/etc/udev/rules.d/imu.rules` 依 CP2102 序號 `0001` 建立，不綁 USB 埠（拔插換埠未實測；另一顆同序號的 CP2102 也會吃到這條規則）。
- 原地轉一圈（0.5 rad/s，EKF 累積 360° 停；`tools/e07_spin_check.py --spin`，實際角度由前後雷射掃描比對）：

| 方向 | 純 odom（誤差） | EKF（誤差） | 雷射比對實際 | 掃描位移 |
| --- | --- | --- | --- | --- |
| 逆時針 | 352.4°（−12.7°） | 367.5°（+2.3°） | 365.2° | 0.028 m |
| 順時針 | −378.2°（多轉 6.2°） | −370.9°（少 1.1°） | −372.0° | 0.189 m |

- 各一次，塑膠地板。EKF 在 [D03](decisions/D03-odometry.md) 的 10° 內，不加雷射里程計。
- 沒有 `base_link→imu_link` 時 EKF 收不到 IMU，yaw 固定 0（重播實測）。
- 實車 `/base_controller/odom` 的 pose、twist covariance 全為 0。

### 手臂與 USB 的狀況

- **手臂停住後，指令要等於回讀，否則舵機持續出力發熱**（1 格＝0.24°）。`arm_1` 指令 148.6°、停在 149.3°（差 3 格）時 53 °C；把指令改成回讀角度後差 0、手臂沒有下沉，60 s 降到 40 °C，之後讀到 36 °C。原本為何停不到指令位置未查（未量電流）。

- 關節角指令單位是弧度。實車可用範圍：`arm_1` 30–210°、`arm_2` 0–240°、夾爪 168°（合）–240°（開）；不要低於 168°。到位值常差約 1°。
- 夾爪目標和停住的位置有差時舵機會持續發熱；外殼摸起來不燙，但讀值是真的（把目標改成回讀後 1 分鐘 64 → 43 °C）。
- **夾爪過熱保護**：讀值 ≥ 70 °C 時 `kros_car` 強制張開並擋住夾合（stall），降到 65 °C 才解除。以 168° 夾著罐子（停在 173°）約 45 s 就觸發；張到底（約 237.8°）也會停在 70 °C 不降，此時軟體指令都被擋，只能斷電。所以夾著罐子要「輕夾」（目標接近實際停住的角度），全開不要張到底（數值待重量）。
- 夾爪：送 168° 空夾停約 170°、夾直立罐停約 173°（數值與門檻在 `configs/arm_poses_real.yaml`）。手臂伸出姿勢（147.6°/82.3°）下夾爪高度剛好夾直立罐，夾爪左右開合。
- 手臂送出目標後約 2 s 才開始動（車上同時跑 Nav2 與相機時量到）。新節點等 `/joint_states` 第一筆可能超過 1 s。
- 手臂收合時深度影像幾乎全無效（量到 0.4% 像素）。
- **車上 USB hub 多次斷線重連**。容器啟動後手臂序列埠若重新列舉，`kros_car` 會失聯：溫度變 `NaN`、該 topic 暴衝到約 25 kHz、吃滿一顆 CPU。`docker restart compose-kros_car-1` 或重跑 `00_start_all.sh` 恢復。手推車或手臂執行中都可能發生，移車要抬起來。
