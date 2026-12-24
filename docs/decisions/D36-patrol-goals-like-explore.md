# D36　巡邏目標比照探索目標處理

- 狀態：提議（組員 B 要求，2026-12-18；尚未實車驗證，實測前不得當成已驗證）
- 受影響路徑：ros2/wildbot_team_ros/wildbot_team_ros/explore_goal_proxy_node.py、coverage_patrol_node.py、launch/mapping.launch.py、tools/explore_goal_proxy_check.py、diagrams/component_*.puml

## 決定

實車建圖（`robot:=real` 且 `explore:=true`，代理節點有啟動）時，`coverage_patrol_node` 的導航目標改送 `patrol_navigate_to_pose`（`ExploreGoalProxyNode` 的第二個 action 伺服器），與探索目標用同一套處理（D32–D34）：

- 挪到可停靠格（GoalSnapper）、送出前向規劃器預檢（GridBased → NavFn）。
- 朝向改成「從車目前位置朝向目標」，用 `navigate_real_explore.xml`（沒有恢復行為、`explore_goal_checker` 只看位置）。巡邏節點自己的 `goal.yaw`（到點後轉向看的方向）不變，仍由它自己用 Spin 轉。
- 失敗（error_code ≠ 0）後先脫困（TurnEscape，D34），不需要或走不出去才等待加直線倒退。
- 回起點的目標（離起點 0.3 m 內）照舊：不動朝向、用預設行為樹。

與探索請求只差一點：**巡邏請求不記失敗目標、也不被失敗記憶拒絕**。巡邏節點在車沒動就失敗時會清 costmap 後重試同一目標（最多 `max_stuck_retries` 次），失敗記憶會讓重試一開始就被拒絕。

巡邏節點新參數 `goal_action`（預設 `navigate_to_pose`，模擬與沒有代理時不變）；經代理時不啟用自己的 `escape_enabled`（倒退已由代理做，兩邊都做會倒兩次）。`mapping.launch.py` 在實車且 `explore:=true` 時傳 `patrol_navigate_to_pose`。

## 理由

- 實車建圖 2026-12-17 run2 的 E15：巡邏目標 (3.17, 2.52)、朝向 180°／−135°，與南北向走廊垂直，Lattice 規劃器為了讓終點朝向對上而掉頭繞路。D34 只處理 explore_lite 的目標，巡邏目標沒涵蓋。
- 到點轉向看之前，用局部 costmap 查車框掃過的範圍：這一側轉不過去就繞另一側，兩側都不行就不轉。
- 經代理時，「車卡住」只看有沒有移動，不看經過時間（失敗要等代理恢復完才回報）。
- 巡邏目標一樣會落在窄處、夾住車，失敗後仍走舊行為樹的「等 5 s、倒退 0.3 m」。

## 限制與風險（實測前都未驗證）

- 巡邏到達判定仍由巡邏節點做（進到 `arrive_radius_m` 0.2 m 就取消導航）；代理端若在目標送出 0.5 s（`cancel_grace_s`）內收到取消，會當成給前一個目標的而忽略，Nav2 目標照跑到成功。
- 巡邏選目標用 NavFn 問長度，導航實際用 GridBased；預檢只擋「兩個都到不了」，Lattice 繞遠路的情形仍擋不到，只靠朝向改成朝向目標減少。
- 失敗後的恢復沿用 D34 的限制（TrailRetreat 沒實車驗證、只有一次備案）。
