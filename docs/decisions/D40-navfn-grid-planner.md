# D40　實車備援規劃器 NavFn 換成格網最低成本版

- 狀態：提議（組員 B 要求，2026-12-19；只在離線重放驗證，未上實車）
- 受影響路徑：ros2/wildbot_navfn_grid/、ros2/wildbot_team_ros/launch/mapping.launch.py（`grid_navfn`）、ros2/wildbot_team_ros/package.xml、diagrams/class_*.puml、diagrams/component_*.puml、tests/test_navfn_grid_package.py

## 決定

- 新套件 `wildbot_navfn_grid`（C++、ament_cmake），外掛 `wildbot_navfn_grid::GridNavfnPlanner`（`nav2_core::GlobalPlanner`）。程式改自 `nav2_navfn_planner` 1.3.14（Apache-2.0／BSD-3-Clause，保留原授權），只改兩處（`src/navfn.cpp`）：
  1. 成本場：原本是「進入格的成本、4 鄰格平面波二次近似」；改成精確的 8 方向 Dijkstra，邊成本＝步長×兩格成本平均（NavFn 成本＝50＋0.8×原始成本，inscribed 以上不可通行，同原版）。
  2. 路徑抽取：原本是成本場上的雙線性梯度下降；改成離散精確回溯，每步取使「鄰格成本場值＋邊成本」最小的鄰格。
- `mapping.launch.py` 實車（`robot:=real`）預設把 `planner_server` 的 `NavFn.plugin` 換成它（`grid_navfn:=true`，寫 `false` 用原版）。planner id 仍是 `NavFn`，D20 的 Lattice→NavFn 備援行為樹不用改。模擬不動。
- 使用前要先建置：`colcon build --base-paths src --packages-select wildbot_navfn_grid wildbot_team_ros --symlink-install`。

## 理由

- 實車第三趟角落（D39）：全域膨脹帶下 GridBased 規劃失敗（原因未查出）、備援 NavFn 的路徑比格網最低成本貴約 15% 並斜切向角錐（離角錐 0.22 m）。只改路徑抽取（離散最陡下降）沒有改善，要改成本場才行。

## 驗證（離線，v3 bag；`docs/data/2026-12-18_N01_第三趟撞障礙/replay_d39/`）

- 角落（t=37.7 s，入口→綠星，真 planner_server）：模型成本 5889→5077（最低成本約 5109）、離角錐 0.22→0.33 m。
- 整張圖（t=60 s，`navfn_grid_eval.py`，七組起終點，膨脹帶 0.40／0.60）：沿路徑線積分成本合計 45711→44589（−2.5%）；四組 −4.3…−7.1%，三組 +0.4…+1.6%（較差）。七組都規劃成功。

## 限制與風險

- 8 方向格網路徑有稜角（轉折 45°、90°），沒有平滑；RPP 追蹤的行為未驗。
- 只在 v3 地圖兩個時間點驗過；成本模型是我依 `navfn.cpp` 的轉換自己寫的，不是 Nav2 回報的值。
- 新增 C++ 套件：車上容器要重建，PNG 圖要重產（類別圖、元件圖）。
- 成本場傳播由 Dijkstra 取代，執行時間沒量；地圖 3×3 m 時 0.2 s 內完成。
