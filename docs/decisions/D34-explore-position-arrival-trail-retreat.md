# D34　探索目標只看位置到達；失敗後轉不開就脫困（先轉再直走），走不出去才用等待與直線倒退

- 狀態：提議（組員 B 要求，2026-12-18；尚未實車驗證，實測前不得當成已驗證）
- 受影響路徑：ros2/wildbot_team_ros/wildbot_team_ros/explore_goal_proxy_node.py、_sense.py、config/navigate_real_explore.xml、config/navigate_real_recovery.xml、config/navigate_with_planner_fallback.xml、config/nav2_params.yaml（`explore_goal_checker`）、launch/mapping.launch.py、common/escape.py、tools/explore_goal_proxy_check.py、diagrams/class_*.puml、diagrams/component_*.puml

## 決定

1. **只看位置到達**：explore_lite 的目標朝向是寫死的 yaw 0°（`orientation.w = 1`），與車能不能轉、邊界在哪都無關；`general_goal_checker` 的 yaw 容差 0.26 rad 會讓車到了位置後還要原地轉向 +x（外接半徑 0.41 m，窄處有風險；D20 也發現 lattice 對航向 0° 有時規劃不出路）。
   - `nav2_params.yaml` 新增 `explore_goal_checker`（xy 0.15 m，yaw 容差 3.15 rad ＝ 任何角度都算到）。
   - 探索目標改用 `navigate_real_explore.xml`：重規劃與 Lattice→NavFn 備援不變，`FollowPath` 指定 `explore_goal_checker`，**沒有恢復行為**，規劃或控制一失敗就結束。
   - **有兩個 goal checker 之後，其他行為樹的 `FollowPath` 也必須指定**（2026-12-20 補）：`navigate_real_recovery.xml`、`navigate_with_planner_fallback.xml` 指定 `general_goal_checker`。沒指定時 controller_server 拒絕（`goal_checker name ''` does not exist），第六趟實車回起點因此失敗（`docs/data/2026-12-20_N01_第六趟D44上車與回起點失敗/`）。測試 `tests/test_bt_goal_checker.py`。
   - `ExploreGoalProxyNode` 把目標朝向改成「從車目前位置朝向目標」（讓規劃器拿到可行的朝向）。**回起點的目標**（離第一次看到的車位置 `home_radius_m` 0.3 m 內）不動朝向、也用預設行為樹（保留舊的恢復重試）。
2. **失敗後的恢復改由代理節點執行**（行為樹的「等 5 s、倒退 0.30 m，輪流，重試 6 次」對探索目標拿掉）：
   - 目標失敗（error_code ≠ 0）而車轉不開時用 `TurnEscape`：障礙＝雷射點＋局部 costmap 致命格（超過 `COSTMAP_MAX_AGE_S` 沒更新就不用；雷射看不到矮障礙）。一段一段「先原地轉、再直走（前進或後退）」，車框全程檢查；先找最短能到轉得開處的一段，沒有就沿開進來的里程軌跡走回最多的一段，最多 6 段。0.10 m/s、0.5 rad/s，直接送 `/base_controller/cmd_vel`。
   - 車本來就轉得開、找不到出路、或雷射／costmap／TF 連續 1 s 不能用（含看不清車尾）才用備案：等 `fallback_wait_s`（5 s），再用 Nav2 `backup` 倒退 `fallback_backup_m`（0.30 m、0.15 m/s），一次。
   - 回起點的目標也會脫困，但不做備案（它的行為樹已經試過等待與倒退）。
   - 恢復做完才把失敗回給 explore_lite（拉黑名單）；恢復期間不送新目標。
   - `/team/estop`：取消進行中的 Nav2 目標（巡邏節點也取消 Spin）、送零速，解除前收到的目標先等著。Ctrl+C／SIGTERM 時取消目標、送零速，之後不再送任何速度。
3. 系統負載旁路記錄：`mapping.launch.py record:=true` 時另起一個程序，每 0.2 s 記 `/proc/pressure`（cpu、io、memory）與磁碟累計，每 1 s 記 `top`（前 22 行），寫在 `bags/<bag 名稱>_sysmon.log`。目的是對照 0.1–0.3 s 的全系統停頓。
4. 報告 `tools/bag_report.py` 把碰撞防護事件分成「誤判（`polygon_name` 是 `invalid source`）」與「真的有障礙（多邊形名稱）」，只有後者算嚴重。

## 理由

- 第二趟 bag：失敗的目標約 34–35 s 才結束，困在口袋 (2.8, 3.1) 時 BackUp 失敗 5 次、成功 4 次；直線倒退不管車是怎麼進來的。只看雷射、要「左右都有東西」才倒的舊判斷，在這趟 21 次失敗中只有 1 次會動（另外多半是深度看到的矮障礙，或只有一側有東西）；只會直線後退也不夠，最後卡死處後方只有 12 cm。
- 探索目標的朝向沒有任何用途（雷射 360°），強制轉向只增加窄處的風險與耗時。

## 限制與風險（實測前都未驗證）

- `TurnEscape` 只用第二趟 bag 與假底盤驗證過（`tools/escape_bag_check.py`），**實車沒跑過**。
- 連續看不清車尾時不脫困：第二趟 64.5–86.4 s 有 22 秒是這樣，其中兩次失敗只能走備案。
- 探索目標失敗只剩一次備案，不再有 6 次重試；原本靠重試才通過的暫時性失敗會直接被拉黑（D33 的失敗記憶也不會清除）。
- `explore_goal_checker` 的 yaw 容差 3.15 與 RPP 的到點轉向互動只依 Nav2 原始碼推論，需實車確認不會在到點時多轉。
- 「第一次看到的車位置＝起點」的假設：代理節點在建圖開始時啟動、車還沒動。
- 倒退時直接送 `/base_controller/cmd_vel`（不經 collision_monitor），要靠 `TurnEscape` 自己的車框檢查。
- **車尾看不清的判斷**（`_sense.rear_blind`，`coverage_patrol_node` 共用；2026-12-21 補）：車尾 ±35° 內有 NaN 或 ≤ range_min 的射線，或射線數不夠，就不倒（`+inf`＝沒打到，算看得到）。例外：**前後兩條都有效的單條 NaN 不算**。MS200 會隨機掉單點：第七、八趟與兩個 teleop bag 的車尾 NaN 連續長度全是 1，嚴格判斷時 53–71% 的 scan 看不清，第八趟四次沿軌跡倒退全部因此改用備案。放寬後同四個 bag 看不清的比例 7.5%、2.8%、0%、36.7%，剩下的都有 ≤ range_min 的射線（teleop 那趟多半是人站在車尾附近）；第八趟四次失敗當下的 scan 都變成看得清。代價：單條射線寬 0.8°，1 m 處約 1.4 cm，比這更細的東西剛好落在掉點的那條上會漏看（`tests/test_sense_rear.py`）。
