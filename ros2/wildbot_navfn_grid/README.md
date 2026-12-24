# wildbot_navfn_grid

`nav2_navfn_planner` 1.3.14 的修改版（決策 D40）：成本場改成精確 8 方向 Dijkstra、路徑離散回溯。
外掛類別 `wildbot_navfn_grid::GridNavfnPlanner`；差異見 `src/navfn.cpp` 的註解與 `docs/decisions/D40-navfn-grid-planner.md`。
授權沿用原套件（Apache-2.0／BSD-3-Clause，檔頭保留）。

建置（容器內）：

```bash
cd /workspaces && colcon build --symlink-install --packages-select wildbot_navfn_grid
```

`mapping.launch.py` 在實車預設使用它（`grid_navfn:=true`），所以要先建置；要用原版 NavFn 時加 `grid_navfn:=false`。
