# D29　實車建圖：恢復行為不清 costmap、不用 Spin，local 也讀深度記憶

- 狀態：提議
- 受影響路徑：launch/mapping.launch.py、config/nav2_params.yaml、config/navigate_real_recovery.xml

## 決定

只限 `mapping.launch.py robot:=real`（模擬與任務不變）：
- 行為樹換成 `navigate_real_recovery.xml`：重規劃與 Lattice→NavFn 備援照 D20，恢復行為只剩 Wait 與 BackUp，不清 costmap、不用 Spin。
- local costmap 的深度層也讀 `/team/depth_memory`（`observation_sources: depth depth_memory`），延續 D30。
- Spin 行為的 `max_rotational_vel` 降到 0.5 rad/s（巡邏到點轉向仍會用 Spin）。

## 理由

實車建圖 2026-12-15 run 5（bag `mapping_real_20261215_095249`，撞到橋底）：
- 目標在橋端附近，控制器因 costmap 標了橋而連續 `collision ahead`，`Controller patience exceeded` 4 次。
- 每次失敗行為樹先清空 local（一次連全域）costmap；橋底那幾個記憶點在 local 的值從 100 掉到 40，約 3 s 後 local 才恢復標記、全域約 5 s 後。
- 接著 `Spin`（1.57 rad，1.0 rad/s）。橋離 base_link 0.35 m，小於旋轉外接半徑 0.41 m，原地轉時左前角掃進橋，車位置與航向不再改變，輪子繼續推約 10 s。
- `collision_monitor` 只讀雷射（30 cm），看不到橋底。

## 限制

- 少了 Spin，原地卡住時沒有轉動脫困；探索把失敗目標列黑名單後換下一個。
- 「障礙離車身中心 0.45 m 內才跳過 Spin」需要新的 BT 條件節點（C++），沒有做。
- Spin 自己的碰撞預測為什麼沒擋住（+40 s 橋已在 local costmap，值 99–100）沒查出原因。
- BackUp 看不到車後（相機只朝前），後方低處障礙仍看不到。
- 尚未實車驗證；驗收：同樣條件再跑一次，橋端附近不再撞到、探索走完並回起點。
