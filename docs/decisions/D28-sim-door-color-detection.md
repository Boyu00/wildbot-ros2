# D28　模擬門把改用顏色偵測

- 狀態：採用（組員 C，2026-12-15）
- 受影響路徑：common/detection.py、ros2/wildbot_team_ros/wildbot_team_ros/detector_node.py、ros2/wildbot_team_ros/config/detector_sim.yaml、ros2/wildbot_team_ros/config/mission.yaml
- 取代：[D06](D06-detection-models.md) 中「模擬門把用 `course_best.pt`、認不到再補訓」這一部分；D06 其他內容不變。

## 決定

- 模擬的 DetectorNode `door` 模式用 `ColorDetector`（`door_detector: color`）：HSV 門檻＋ROI 找金色門把，類別仍輸出 `red_bar`，距離仍由 TargetLocalizerNode 用深度算。門檻寫在 `config/detector_sim.yaml`。
- 實車的門把不變：`course_best.pt` 的 `red_bar`（`door_detector` 預設 `yolo`）。
- 熊貓（`targets` 模式）不變，仍用 `course_best.pt`。

## 理由

- `course_best.pt` 認不到模擬的金色門把：最高信心 0.006（`docs/test_log.md` 2026-12-11、S18）。
- 補訓要 A 收資料與 GPU 時間；模擬門把只有一個、顏色固定，用相機影像的顏色門檻就能穩定找到，仍是真的感知（不是 Unity 真值，符合 D12）。
- S09 驗收：MissionNode `sim_task3` 自主開門 5/5（`docs/test_log.md` 2026-12-15）。

## 限制

- 門檻與 ROI 是對 640×480 的模擬影像調的；影像大小不同時 ColorDetector 直接報錯。
- 框是整塊金色（橫桿＋球＋斜桿），手臂放下後也會框進金色夾爪；DoorOpening 的 `aim_x`、`press_distance_m` 是配這個框量的。

## 來源

[OpenCV inRange](https://docs.opencv.org/4.x/da/d97/tutorial_threshold_inRange.html)、[connectedComponentsWithStats](https://docs.opencv.org/4.x/d3/dc0/group__imgproc__shape.html)（2026-12-15 查閱）
