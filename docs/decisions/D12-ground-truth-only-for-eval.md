# D12　Unity 真值只做驗收

- 狀態：採用（里程部分見 [D21](D21-sim-odometry-ground-truth.md)）
- 受影響路徑：ros2/wildbot_team_ros/unity_bridge_node.py、tools/

## 決定

- Unity 的 `scanner*` 欄位只能出現在驗收與評估腳本，`UnityBridgeNode` 不得發布真值給控制迴路（P02 可用 grep 做負對照）。

## 理由

否則模擬的成功無法移植到實車。
