# Unity 腳本修正與加裝

本資料夾包含：Windows 上 Play 卡住的修正（S01）、轉向改繞四輪中心（S02）、模擬 IMU（S15）、模擬對齊深度相機（S16）。全部一起套用，見「套用方式」。

## Windows 上 Play 模式卡住（S01）

### 症狀

在 Windows 上按 Play 後，車子用鍵盤、Python 都控制不了，Unity 時常「沒有回應」。
Console 一直出現 `WebSocket.connect ... 目標電腦拒絕連線`。

### 原因

課程的四個連線腳本（輪子、相機、LiDAR、手臂）在沒有 Python 程式連線時，
會在 `Update()`（Unity 主執行緒）裡每 3 秒重試一次 `WebSocket.Connect()`。
Windows 上連到沒人在聽的 localhost 埠，要約 **2 秒**才回報失敗（macOS 是立即失敗），
四個腳本輪流重試，主執行緒幾乎一直在等，畫面和物理都停住。

### 修正

新增 `BackgroundSocketConnect.cs`，讓重試連線改在背景執行緒進行；四個腳本改用它。
連上之後的行為（訂閱、收發訊息）與原本相同。紅色的「拒絕連線」訊息仍會出現，屬正常，只是不再卡住 Unity。

## 模擬對齊深度相機（S16）

`StudentCameraBridge.cs` 在每次影像請求時，同時拍彩色與深度，經 9091 放在同一則訊息送出：

- 深度相機用場景裡 `RGBDcamera` 底下現成的 `depth_camera` 子物件；腳本在 Play 時把它的位置、角度歸零（與彩色相機同位置），視角、近遠裁切面、解析度（640×400；相機位置、45.5° 垂直視角、雷射位置由 `StudentCameraBridge.cs`、`StudentLidarBridge.cs` 在 Play 時設成實車量測值）跟彩色相機一樣，所以深度與彩色逐像素對齊。不用改場景檔。
- 深度用專案附的 `Hidden/UberReplacement` shader 模式 5（沿光軸的距離 z，公尺），背景清成黑色，沒打到東西＝0。Transparent 材質的物件不會出現在深度裡。
- 彩色與深度都用 `AsyncGPUReadback` 讀回，JPEG 與 16-bit PNG（mm）在背景執行緒編碼，主執行緒不等 GPU。
- 新增欄位：`depthFormat`（`png16`）、`depthWidth`、`depthHeight`、`depthData`（base64）。雜訊與有效範圍由 `UnityBridgeNode` 加（`config/unity_bridge_sim.yaml`）。
- Inspector 的 `sendDepth` 取消勾選可以關掉深度。

`Validation/StudentDepthProbe.cs` 是 S16 驗收工具（Unity 真值，只寫到 Console，不送到 ROS；決策 D12）：
自動掛在有 `StudentCameraBridge` 的場景上，每 10 s 在 Console 印 `S16_FPS`；Play 中按 F9 印 10 個像素的真值深度 `S16_PROBE`，
存成文字檔後用 `python3 tools/s16_depth_check.py --probe-log <檔案>` 比對。驗收完可以刪掉這個檔案。

`Validation/StudentTargetProbe.cs` 是 S12 驗收工具（同樣只做驗收，D12）：自動掛在同一個物件上；Play 中按 F10，把每隻熊貓（`Panda_LocalTest*`）所有 Renderer 外框的中心，以 RGBDcamera 光學座標（x 右、y 下、z 前，公尺）附加到 Unity 專案的 `Logs/s12_truth.txt`，用 `python3 tools/s12_localize_check.py` 比對 TargetLocalizerNode 的輸出。驗收完可以刪掉這個檔案。

## 套用方式

1. 關掉 Unity（或至少停止 Play）。
2. 把本資料夾的 `Assets/` 整個複製到 Unity 專案根目錄，覆蓋同名檔案：

   | 檔案 | 動作 |
   | --- | --- |
   | `Assets/Scripts/ConnectROS/BackgroundSocketConnect.cs` | 新增 |
   | `Assets/Scripts/ConnectROS/StudentWheelRosbridge.cs` | 覆蓋 |
   | `Assets/Scripts/camera/StudentCameraBridge.cs` | 覆蓋 |
   | `Assets/Scripts/Sensor/StudentLidarBridge.cs` | 覆蓋 |
   | `Assets/Scripts/Robot Control/StudentArmBridge.cs` | 覆蓋 |
   | `Assets/Scripts/Robot Control/StandaloneCarKeyboardControl.cs` | 覆蓋 |
   | `Assets/Scripts/Validation/StudentDepthProbe.cs` | 新增（S16 驗收用） |
   | `Assets/Scripts/Validation/StudentTargetProbe.cs` | 新增（S12 驗收用） |

3. 開啟 Unity，等重新編譯完成，Console 沒有 `error CS` 即可。

PowerShell（在 Unity 專案根目錄執行）：

```powershell
Copy-Item -Recurse -Force wildbot_workspace\wildbot_team\unity_patch\Assets\* Assets\
```

建議覆蓋前先備份原檔。修正已在 Windows 11 + Unity 2023.1.22f1 的 `Task1_Panda` 場景驗證：
Unity 持續有回應，相機、LiDAR、Python 控車、手臂皆正常。

## 補充：轉向改繞四輪中心（S02）

`Assets/Scripts/Robot Control/StandaloneCarKeyboardControl.cs`（覆蓋）：ROS 轉向與鍵盤轉向都繞四個輪子網格邊界框中心，不再繞根物件原點（偏約 0.35 m）；倒車時不再把轉向反號；odom 位置累加車子實際移動量（卡住時轉向不會虛增；2026-12-10 改）。Console 會印出 `WildBot: wheel center ...`，距離應約 0.35 m。只測過往左原地轉 20°。

## S15：模擬 IMU（`StudentLidarBridge.cs`）

任務場景原本沒有 IMU（Unity 附的 `IMUSimulator.cs`、`IMU.cs` 走 rosbridge，且沒有掛在任務場景）。
S15 不改場景檔，直接在 `StudentLidarBridge.cs` 裡量測：

- 每個 `FixedUpdate` 由雷射座的位置與姿態變化算出角速度與加速度（比力＝加速度 − `Physics.gravity`，靜止時朝上 +9.81），
  轉到車體座標（Awake 時以雷射座的水平前方、世界朝上為準）。
- 兩次掃描之間的平均值隨 9092 的 `/student/lidar/scan` 一起送出：`imuAvailable`、`imuGyroX/Y/Z`（rad/s）、
  `imuAccelX/Y/Z`（m/s²）、`imuWindowSeconds`（Unity 物理時間）。座標是 Unity 車體軸（x 右、y 上、z 前），
  `UnityBridgeNode` 換成 ROS 慣例、加雜訊與零偏後發布 `/imu/data`。
- 沒套這版時節點照常運作，只是不發布 `/imu/data`（log 會警告一次）。
