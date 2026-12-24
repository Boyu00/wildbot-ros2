# D14　基本安全

- 狀態：採用（數值部分已被 D25 取代）
- 受影響路徑：common/safety.py、configs/

## 決定

- 速度不超過控制器上限（數值見 [`configs/safety.yaml`](../../configs/safety.yaml)，[D25](D25-safety-values-single-source.md)）；實際速度依實測調整，新程式第一次上車先低速試。
- `SafetyGate`：速度夾限＋人工急停；前方停車距離 `stop_distance_m` 預設關閉（None），需要時再開；`contact_mode` 時略過。Nav2 導航時的避障交給 `collision_monitor`。
- 手臂夾限：`arm_1_joint`、`arm_2_joint`、`gripper_joint` 各有上下限（數值見 `configs/safety.yaml`），三軸一起送。
- 程式結束（Ctrl+C 或例外）時送零速；實車移動時要有人在旁。

## 理由

只做基本安全，不預設保守限制，避免綁手綁腳。

## 來源

助教簡報「Wildbot 操作手冊」手臂參數頁；上游 `controllers.yaml`（2026-12-08 查閱）
