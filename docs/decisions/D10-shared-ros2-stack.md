# D10　模擬與實車跑同一套 ROS 2 堆疊

- 狀態：採用
- 受影響路徑：ros2/wildbot_team_ros/、configs/、launch 參數 robot、mission_profile

## 決定

- 模擬也跑 ROS 2 Jazzy（筆電的 WSL2 或 Docker，用同一個映像）。`UnityBridgeNode` 當 Unity 9090–9093 的 WebSocket 伺服器，對外提供和實車同名的 topic 與 action。
- 上層節點（MissionNode、DetectorNode、TargetLocalizerNode、Nav2、AMCL、slam_toolbox）模擬與實車完全相同，只換 launch 參數：`robot:=sim|real`、`mission_profile:=sim_task1|sim_task2|sim_task3|field_task1|field_task2|field_task3`（一次跑一個任務，見 D01）。
- **模擬盡量朝實車靠攏**。Unity 專案可以修改或附加（課程說明「使用提供的 Unity 環境」指的是利用它，組員確認可改），改動放 `unity_patch/`，執行時產生的物件用腳本加，不直接改場景檔：
  - 深度相機與對齊深度（S16），目標定位只用 depth 模式；
  - IMU 與開迴路 odom，演練 EKF（S15）；
  - 對手車與鋁罐，演練 `field_task1`（S17）；
  - 底盤 0.5 s 逾時停車、速度上限、LiDAR 角度範圍與雜訊、影像格式（S18）。
- 只有模擬：`UnityBridgeNode`。只有實車：夾爪過熱保護、真實光線與實拍影像（不模擬）。

## 理由

實車只有一台，是排程瓶頸。任務流程、Nav2 參數、自動建圖都能先在模擬除錯，上車只剩實車特有的問題。也不必維護模擬與實車兩套入口程式。

## 待確認

WSL2 與 Windows 上 Unity 的連線（E05、E06）；Unity LiDAR 掃描頻率是否夠 AMCL 與 slam_toolbox 使用（S01 要求 ≥ 5 Hz）。

Unity 手臂一次只處理一個指令：`StudentArmBridge.cs` 收到 `/student/arm/control` 後觀察 5 秒（`Mathf.Max(5f, observationSeconds)`）才回傳結果，**這 5 秒內收到的新指令會被直接丟掉，不會回報**。`UnityBridgeNode` 包手臂 action 時，要等收到 `/student/arm/control_result` 才送下一個；若 5 秒太慢，改 Unity 端的觀察時間（要同步更新 `unity_patch/`）。
