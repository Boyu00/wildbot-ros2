# WildBot：ROS 2 自主抓取、過橋與開門

「實體人工智慧」課程期末專案。一台輪型機器人（WildBot，2 軸手臂加夾爪、2D 光達、深度相機）要自主完成三項任務：抓目標送回起點、過橋、壓門把開門。Unity 模擬與實車跑**同一套 ROS 2 Jazzy 程式**，只換 launch 參數。

這個 repo 是整理過的公開版，給之後修課或做類似題目的人參考。內容停在 2026-12-23，**不是即裝即用的套件**：地圖、航點、手臂角度都是我們的場地和那台車量出來的，換環境要重新量。

## 成果

| 任務 | 模擬 | 實車 |
| --- | --- | --- |
| 一：抓目標送回 | 抓熊貓完成 | 抓鋁罐：最好一趟送回 4 罐，**沒有達到自訂驗收**（5 次成功 4 次） |
| 二：過橋 | 完成；沒做滿 5 次正式試跑 | 有參數與程式，沒有驗收紀錄 |
| 三：開門 | 5/5 | 從門前開始 5/5；從起點走完整段 1 次成功 |
| 賽前自動建圖 | 完成 | 還會卡在窄處，備援是鍵盤開車建圖 |

做法、數字和失敗原因見 **[實測結果與經驗](docs/實測結果與經驗.md)**，建議先讀這份。

## 架構

![元件圖](diagrams/component_architecture.png)

- `common/` 是純 Python：狀態機、下一步規則、抓取／過橋／開門行為。不 import ROS，可以直接跑單元測試。
- `ros2/wildbot_team_ros/` 把 `common/` 接上 ROS 2。模擬時由 `UnityBridgeNode` 扮演機器人，發布與實車同名的 topic。
- 建圖、定位、導航用現成套件（slam_toolbox、explore_lite、AMCL、Nav2），只寫設定和必要的補丁。

流程說明見 [系統運作流程](docs/01_系統運作流程.md)，所有圖見 [圖總覽](diagrams/README.md)。

## 想做什麼，看哪裡

| 想做的事 | 從這裡開始 |
| --- | --- |
| 任務流程、狀態機 | [`common/mission/`](common/mission/)、[狀態機圖](diagrams/state_mission_fsm.png) |
| 視覺對位與夾取 | [`target_approach.py`](common/behaviors/target_approach.py)、[`arm_skills.py`](ros2/wildbot_team_ros/wildbot_team_ros/arm_skills.py)、[時序圖](diagrams/sequence_target_grasp.png) |
| 過橋 | [`bridge.py`](common/behaviors/bridge.py)、[時序圖](diagrams/sequence_bridge.png) |
| 開門 | [`door.py`](common/behaviors/door.py)、[時序圖](diagrams/sequence_door.png) |
| 偵測與 3D 定位 | [`detector_node.py`](ros2/wildbot_team_ros/wildbot_team_ros/detector_node.py)、[`target_localizer_node.py`](ros2/wildbot_team_ros/wildbot_team_ros/target_localizer_node.py) |
| 訓練自己的偵測模型 | [`tools/vision/`](tools/vision/)、[權重說明](weights/README.md) |
| 自動建圖與脫困 | [`mapping.launch.py`](ros2/wildbot_team_ros/launch/mapping.launch.py)、[`explore_goal_proxy_node.py`](ros2/wildbot_team_ros/wildbot_team_ros/explore_goal_proxy_node.py) |
| 光達看不到的矮障礙 | [`obstacles.py`](common/obstacles.py)、[D17](docs/decisions/D17-low-obstacles-depth.md) |
| Nav2 設定 | [`nav2_params.yaml`](ros2/wildbot_team_ros/config/nav2_params.yaml)、[`navigation.launch.py`](ros2/wildbot_team_ros/launch/navigation.launch.py) |
| Windows 上 Unity 一按 Play 就卡住 | [`unity_patch/`](unity_patch/README.md) |
| 實車的尺寸、topic、IMU、手臂限制 | [平台注意事項](docs/platform_notes.md) |
| 為什麼這樣設計 | [設計決策](docs/decisions/README.md) |
| 量測與驗收工具 | [工具索引](tools/README.md) |

## 沒有附的東西

| 項目 | 怎麼取得 |
| --- | --- |
| Unity 專案 | [課程 repo](https://github.com/LEO5166888/PhysicalAI_final_project)（需 Git LFS、Unity 2023.1.22f1） |
| 實車驅動 | [wildbot-ncku/wildbot_workspace](https://github.com/wildbot-ncku/wildbot_workspace) |
| `course_best.pt`（熊貓、門把） | 課程提供，請向課程助教索取 |
| `coke_can.pt`（鋁罐） | 沒有公開；用 `tools/vision/` 自己拍照訓練，流程見 [實測結果與經驗](docs/實測結果與經驗.md#鋁罐偵測) |
| rosbag、原始實驗資料 | 沒有公開 |

程式註解和決策裡的 `docs/data/`、`docs/test_log.md`、`docs/ai/`、`tasks.csv`、`AGENTS.md`、PR 編號、commit 雜湊，指的是未公開的開發 repo。S13、M02 這類是工作編號（S 模擬、N 導航、V 視覺、M 實車任務、E 環境）。

## 跑模擬

需要 Windows（Unity）加 Docker 或 WSL2（ROS 2 Jazzy）。

1. 下載課程 Unity 專案，執行 `git lfs pull`。
2. 把這個 repo clone 到 Unity 專案的 `wildbot_workspace/` 裡，**資料夾名稱要是 `wildbot_team`**，腳本與指令都用這個名稱：

   ```bash
   git clone <這個 repo 的網址> wildbot_team
   ```

3. 照 [`unity_patch/README.md`](unity_patch/README.md) 套用 Unity 腳本。模擬的深度影像與 IMU 也靠它。
4. 建立映像並啟動容器（在 repo 根目錄，Git Bash）：

   ```bash
   docker build -t wildbot_team -f ros2/docker/Dockerfile ros2
   MSYS_NO_PATHCONV=1 docker run -it --rm --name wildbot-team -p 127.0.0.1:9090-9093:9090-9093 \
     -v "$(pwd -W):/workspaces/src/wildbot_team" wildbot_team
   ```

5. 容器內建置：

   ```bash
   cd /workspaces && colcon build --symlink-install --packages-select wildbot_navfn_grid wildbot_team_ros
   source install/setup.bash
   export WILDBOT_WEIGHTS_DIR=/workspaces/src/wildbot_team/weights   # 任務一、三要用
   ```

6. 在 Unity 開場景、按 Play，再啟動任務。任務二不需要權重，建議先跑它：

   ```bash
   ros2 launch wildbot_team_ros bringup.launch.py robot:=sim mission_profile:=sim_task2
   ```

| 任務 | Unity 場景 | 參數 |
| --- | --- | --- |
| 一 | `Task1_Panda` | `mission_profile:=sim_task1 perception:=true`，需要 `course_best.pt` |
| 二 | `Task2_3_BridgeDoor` | `mission_profile:=sim_task2` |
| 三 | `Task2_3_BridgeDoor` | `mission_profile:=sim_task3 perception:=true`。門把用顏色偵測，但偵測節點啟動時仍會載入 `course_best.pt`，所以也需要它 |

重新建圖：`ros2 launch wildbot_team_ros mapping.launch.py robot:=sim`，還在跑時用 `tools/save_map.sh <名稱>` 存圖。

## 跑實車

**車和手臂會動，旁邊一定要有人能立刻按 Ctrl+C 或關電源。** 新程式第一次上車先降速。

1. 先讀 [平台注意事項](docs/platform_notes.md)，啟動上游驅動。
2. 在車上把這個 repo clone 到 `~/wildbot_workspace/workspaces/src/wildbot_team`，權重放進 `weights/`。
3. 在 repo 根目錄建映像，另開容器加入上游的 docker 網路，在容器內建置：

   ```bash
   docker build -t wildbot_team -f ros2/docker/Dockerfile ros2
   docker run -it --rm --name wildbot-team --network compose_my_bridge_network --device /dev/imu \
     -v ~/wildbot_workspace/workspaces:/workspaces wildbot_team
   # 容器內
   cd /workspaces && colcon build --symlink-install --packages-select wildbot_navfn_grid wildbot_team_ros
   source install/setup.bash
   cd src/wildbot_team
   export WILDBOT_WEIGHTS_DIR=$PWD/weights
   ```

4. **重新量你自己的場地和車**：地圖（`mapping.launch.py` 或備援 `teleop_mapping.launch.py`）、航點（`configs/waypoints_field.yaml`）、手臂角度（`tools/real_arm_teach.py` → `configs/arm_poses_real.yaml`）。
5. 啟動，地圖與航點要成對：

   ```bash
   ros2 launch wildbot_team_ros bringup.launch.py robot:=real nav2:=true perception:=true \
     mission_profile:=field_task1 map:=<地圖 yaml 的絕對路徑> waypoints:=configs/waypoints_field.yaml
   ```

## 測試

```bash
export PYTHONUTF8=1                      # Windows Git Bash 需要
python -m unittest discover -s tests     # 缺 cv2、ROS 等套件的測試會報錯，完整結果要在容器內跑
python tools/check_diagrams.py           # 圖與程式是否一致
```

2026-12-24 在容器內跑 `tests/`：1112 個全部通過。

需要 ROS 的測試在 `ros2/wildbot_team_ros/test/`，要先建置兩個套件，再一次跑一個檔案（`pytest <檔案>`）。其中 6 個測試沒有跟著程式更新，目前會失敗：`test_detector_node.py` 3 個、`test_self_filter_node.py` 2 個、`test_mapping_patrol_params.py` 1 個。

## 修課的人請注意

題目、場地與車每年可能不同。可以參考想法和踩過的坑，直接交這份程式前請先確認課程對引用與抄襲的規定，並註明來源。

## 來源與授權

本組自己寫的程式與文件採用 [MIT 授權](LICENSE)：可以使用、修改和散布，但要保留授權聲明。

`ros2/wildbot_navfn_grid/`、`ros2/patches/` 和 `unity_patch/` 裡修改自課程的腳本不在此限，仍依各自的原授權，見 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
