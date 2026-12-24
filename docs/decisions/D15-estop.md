# D15　急停與 SAFETY_STOP

- 狀態：採用
- 受影響路徑：common/mission/states.py、mission_node.py

## 決定

- `SAFETY_STOP` 只由人工急停 topic `/team/estop` 觸發；`SafetyGate` 的速度夾限與（開啟時的）前方停車只把速度歸零，不觸發狀態機事件。

## 理由

避免每次對位都進 `ESTOP`。
