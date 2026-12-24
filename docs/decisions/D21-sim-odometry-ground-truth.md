# D21　模擬里程使用 Unity 真值，列為 D12 的例外

- 狀態：採用（C 於 PR #17 同意，2026-12-11）
- 受影響路徑：ros2/wildbot_team_ros/wildbot_team_ros/unity_bridge_node.py、unity_codec.py、unity_patch/

## 決定

- 模擬的里程（`sim_odom:=physics` 與 `imu_heading`）位置由 Unity 累加車子的實際移動量，`imu_heading` 的航向用沒有雜訊的模擬角速度，實質上等於真值。接受這一點，作為 [D10](D10-shared-ros2-stack.md)、[D12](D12-ground-truth-only-for-eval.md) 只限模擬里程的例外（模擬里程比實車準）。
- 其他真值（`scanner*` 等物件與目標的位置）仍不得進控制迴路。

## 理由

組員 B：模擬可以用真值；實車的里程效果只需要知道，不由模擬代表。D03 原本就接受模擬里程累加 Unity 物理速度。

## 待確認

- 模擬報告（S11）要寫明里程等同真值。
- 里程加雜訊的建圖實驗做過一次（`docs/test_log.md` 2026-12-11）；雜訊是假設值，實車的里程誤差要在 N01、N03 量。
- 模擬的回起點誤差、牆面品質不能當成實車里程的證據；實車在 N01、N03 另外驗證。
