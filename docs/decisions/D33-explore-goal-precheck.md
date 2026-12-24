# D33　探索目標送出前預檢可達，並記住失敗的目標

- 狀態：提議（組員 B 要求，2026-12-18；尚未實車驗證）
- 受影響路徑：ros2/wildbot_team_ros/wildbot_team_ros/explore_goal_proxy_node.py、tools/explore_goal_proxy_check.py、diagrams/component_*.puml

## 決定

- `ExploreGoalProxyNode` 要把新目標送給 Nav2 之前（沒有沿用進行中的目標時），先向 `planner_server` 的 `compute_path_to_pose` 要一條路徑：先 `GridBased`、再 `NavFn`，順序與 `navigate_real_recovery.xml` 的備援相同。
  - 兩個都回「目標本身到不了」（`GOAL_OUTSIDE_MAP` 204、`GOAL_OCCUPIED` 206、`TIMEOUT` 207、`NO_VALID_PATH` 208）：不送 Nav2，這個探索請求以該 error_code（非 0）結束，explore_lite 把它列入黑名單並選下一個。
  - 規劃器沒回應、逾時、不接受，或回與目標無關的錯誤（起點被佔 205、TF 202、規劃器名稱 201 等）：不擋，照常送出。預檢只拿來省時間，不能因為規劃器自己的狀況拉黑目標。
  - 預檢參數：`precheck_enabled`（預設 true）、`precheck_planners`、`precheck_timeout_s`（7 s，略大於 `max_planning_time` 5 s）。
- 失敗記憶：Nav2 以非 0 的 error_code 讓進行中的目標失敗時，proxy 記下建立它的探索請求的原始位置與 error_code。之後 explore_lite 送出 `failed_radius_m`（0.25 m，與它黑名單的 5 格容許範圍相同）內的目標，立刻以同一個 error_code 結束，不送 Nav2。
- 不改 explore_lite 與它的 patch。

## 理由

- 實測失敗的目標很貴：第二趟 bag 69.8 s 之後的目標，從開始到 `Goal failed` 約 34–35 s（行為樹恢復「等 5 s／倒退 0.3 m」輪流、重試 6 次），兩次都是。預檢把「規劃不出路」的目標變成約 5 s（規劃上限）加 explore_lite 一個 2 s 週期。
- 預檢用 Nav2 自己的規劃器與全域 costmap（含深度記憶、膨脹、車體外框），判斷與車實際走不走得通一致；explore_lite 只看 `/team/padded_map` 上的 4 連通空地格，沒有可達性檢查（D32 的調查）。
- 失敗記憶補 D32 的缺口：沿用期間舊目標 A 失敗，結果只回給最新的請求，explore_lite 只會把最新請求的位置列黑名單，A 沒被拉黑，下一輪可能再選到 A，再耗約 35 s。

## 限制

- 預檢通過不代表控制器走得通：規劃器容許誤差 0.5 m 且允許規劃進未知區，`collision ahead`、`Controller patience exceeded` 仍會發生，要靠行為樹的恢復。
- 失敗記憶永不清除（與 explore_lite 的黑名單一樣）；暫時性失敗（例如被擋住一次）也會永久拉黑該處的目標。
- 回起點的請求也會預檢；回起點不可達時不會送出，原本會由 Nav2 重試約 35 s 才失敗。
- 預檢一次最多阻塞 proxy 約 12 s（兩個規劃器各 `precheck_timeout_s` 的上限）；期間更新的請求會排隊，之後只處理最新的。
- 實車未驗證：不可達目標的預檢比例、對探索時間的影響、是否把暫時走不通的目標永久拉黑。
