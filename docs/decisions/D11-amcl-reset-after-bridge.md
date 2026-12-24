# D11　過橋後在橋出口重設 AMCL

- 狀態：採用
- 受影響路徑：common/behaviors/bridge.py、mission_node.py

## 決定

- 越過橋出口後 `set_initial_pose(橋出口)`，再回 `LOCALIZE`。過橋中的航向先用 AMCL 位姿；S04、N04 若觀察到跳動造成偏航，再改用 IMU 航向。

## 理由

上下坡時 2D 雷射會掃到地面或坡道，AMCL 可能跳動；橋出口位置已知，重設比等它收斂可靠。
