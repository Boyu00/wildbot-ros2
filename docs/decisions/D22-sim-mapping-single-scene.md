# D22　模擬只建一次圖，三項任務共用

- 狀態：採用（組員 B，2026-12-11）
- 受影響路徑：ros2/wildbot_team_ros/maps/、tools/save_map.sh、launch/bringup.launch.py、docs/plan/tasks.csv

## 決定

- 取代 [D02](D02-mapping.md) 的「模擬每個場景各建一次」：模擬只在 `Task2_3_BridgeDoor` 建一次，`Task1_Panda` 不另建。
- 模擬三項任務都用 `maps/task2_3_bridge_door`（定位）與 `maps/task2_3_bridge_door_nav`（規劃，[D17](D17-low-obstacles-depth.md)）。
- D02 其餘部分不變。

## 理由

組員 B：`Task1_Panda` 去掉熊貓就是 `Task2_3_BridgeDoor` 的場景，而建圖時場上不會有熊貓或鋁罐。

## 待確認

兩個場景的靜態物件是否完全一致，只有組員的說法，沒有做過比對；任務一定位若對不上，再為 `Task1_Panda` 另建。
