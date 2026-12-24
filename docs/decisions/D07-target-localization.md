# D07　偵測與目標定位分成兩個節點

- 狀態：採用
- 受影響路徑：ros2/wildbot_team_ros/detector_node.py、target_localizer_node.py、common/geometry.py

## 決定

- `DetectorNode` 訂閱壓縮彩色影像，輸出 `/team/detections`（Detection2DArray）；`/team/detector_mode`（`targets`／`door`）切換權重，一次只跑一個模型。
- `TargetLocalizerNode` 算出目標位置，輸出 `/team/target_points`（map）與 `/team/detections_3d`（base_link）。模擬與實車都用 `depth` 模式：框內對齊深度的中位數 → 相機內參反投影 → 相機 TF。模擬的深度由 S16 在 Unity 加上，S12 先在模擬做好，V05 上實車只量相機外參。
- 備援：S16 做不出可用的深度時，才在模擬改用已知高度平面投影（先改類別圖再實作）。實車上游沒有對齊深度時，用 depth_image_proc 自行對齊（E01 確認）。
- 相機外參：上游沒有 `base_link→相機` 的 TF，V05 量測後用 static_transform_publisher 發布。

## 理由

偵測可以搬到有 GPU 的筆電（V05 依 FPS 決定），深度影像很大，留在車上處理。

## 待確認

無。E01 確認上游沒有對齊彩色的深度，由 `TargetLocalizerNode` 用軟體對齊（`target_localizer_field.yaml`）；相機外參在 `camera_tf.yaml`。
