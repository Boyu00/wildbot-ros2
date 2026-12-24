# D26　地標自動標定：建圖時存影格，建完圖後離線辨識

- 狀態：提議
- 受影響路徑：common/landmarks.py、configs/landmarks.yaml、ros2/wildbot_team_ros/wildbot_team_ros/keyframe_recorder_node.py、launch/mapping.launch.py、tools/find_landmarks.py、tools/check_landmarks.py

## 決定

- 建圖時由 `keyframe_recorder_node` 存影格與起始位姿；建完圖後 `tools/find_landmarks.py` 產生與現有航點檔同格式的 yaml。任務端程式不變。
- 起始區＝建圖啟動時的位姿。橋＝`_nav` 與雷射地圖的差異（低矮區塊）加兩側護欄線。門＝影格裡的門把以深度換算到 map，再沿牆面法向退開。
- 認不到或不唯一就明確失敗，改由人填寫。
- 數值在 `configs/landmarks.yaml`。

## 理由

可以用存下的資料重複測試，不必每次重新建圖；辨識失敗不影響三項任務。

## 待確認

- 巡邏影格是否拍得到門把；顏色規則能否分出模擬門把（S19）。
- 實體橋與門的外形（12/15，N03）。
