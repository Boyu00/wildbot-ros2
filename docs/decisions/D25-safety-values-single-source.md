# D25　速度上限與手臂夾限只寫在 configs/safety.yaml

- 狀態：採用（組員 C，2026-12-11）
- 受影響路徑：configs/safety.yaml、common/safety.py、ros2/wildbot_team_ros/wildbot_team_ros/unity_bridge_node.py、mission_node.py、arm_skills.py

## 決定

- 取代 [D14](D14-basic-safety.md) 中寫出的數值：控制器速度上限與手臂夾限只寫在 [`configs/safety.yaml`](../../configs/safety.yaml)，D14 與其他文件改成連結這份檔。
- 讀這份檔的程式：`UnityBridgeNode`（S18，模擬底盤的速度夾限）、`MissionNode` 建立 `SafetyGate` 與 `ArmLimits`（M05）。
- 讀不到或缺鍵時不送速度或手臂指令，不在程式裡另寫預設值。
- D14 其餘部分（有人在旁、結束送零速、手臂經 `ArmLimits`、新程式先低速試）不變。

## 理由

同一數值寫在多處容易改了一處漏了另一處（AGENTS.md 第 5 節）；S18 驗收要求速度上限讀單一來源設定檔。

## 待確認

- 數值來源是上游 `controllers.yaml`（D14，2026-12-08 查閱）；E01 借到車後對照實車確認。
