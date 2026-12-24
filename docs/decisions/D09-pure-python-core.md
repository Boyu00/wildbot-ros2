# D09　common/ 是純 Python，不依賴 ROS

- 狀態：採用
- 受影響路徑：common/

## 決定

- 行為、狀態機、下一步規則、目標記憶、安全、幾何都放在 `common/`，只依賴標準函式庫、numpy、PyYAML；`ultralytics` 只在 `common/detection.py`。
- 容器的 `PYTHONPATH` 含 repo 根目錄，ROS 2 節點才能 `import common`。

## 理由

邏輯錯誤可以不開 Unity 或實車，用單元測試在幾秒內抓到；P02 能直接比對類別圖與程式。單元測試不取代 Unity 與實車的整合測試，感測器、物理接觸與參數仍要實測。
