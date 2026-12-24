# 第三方來源與授權

下列內容不適用本 repo 根目錄的 [MIT 授權](LICENSE)，依各自的原授權。

| 位置 | 來源 | 授權 |
| --- | --- | --- |
| `unity_patch/Assets/` 中覆蓋課程同名檔的腳本 | 修改自 [LEO5166888/PhysicalAI_final_project](https://github.com/LEO5166888/PhysicalAI_final_project) | 該 repo 根目錄的 MIT 授權，原文見 [`unity_patch/LICENSE.upstream`](unity_patch/LICENSE.upstream) |
| `ros2/wildbot_navfn_grid/` | 修改自 [Nav2](https://github.com/ros-navigation/navigation2) 的 `nav2_navfn_planner` 1.3.14 | Apache-2.0 與 BSD-3-Clause，檔頭保留 |
| `ros2/patches/slam_toolbox-map-edge.patch` | [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox)（上游 PR #911） | LGPL-2.1 |
| `ros2/patches/m-explore-centroid.patch` | [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2)（上游 issue #57） | 依上游 repo 的授權檔 |

`ros2/docker/Dockerfile` 會下載但這裡沒有附的套件各依自己的授權，要留意：

- [Ultralytics](https://github.com/ultralytics/ultralytics) 是 AGPL-3.0，偵測節點與訓練腳本使用它。
- [yahaoom_CMP10A_IMU](https://github.com/alianlbj23/yahaoom_CMP10A_IMU) 與 [wildbot_workspace](https://github.com/wildbot-ncku/wildbot_workspace) 在 2026-12-24 查閱時沒有標示授權。
