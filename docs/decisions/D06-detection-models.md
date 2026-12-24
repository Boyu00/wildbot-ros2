# D06　偵測模型：course_best.pt 用於模擬，鋁罐自己訓練

- 狀態：採用（模擬門把部分已被 [D28](D28-sim-door-color-detection.md) 取代）
- 受影響路徑：weights/README.md、ros2/wildbot_team_ros/detector_node.py、common/detection.py

## 決定

- 模擬：先用助教的 `course_best.pt`（類別 `black_bear`、`purple_panda_figure`、`red_bar`、`robot`）。課程提供的資源直接用，不先做驗證；S09、S13 整合測試時熊貓或門把常認不到，才做 `02_工作拆分與要徑.md` 第 8 節的選做驗證與補訓。
- 實車：`coke_can` 從預訓練權重微調。先用 YOLOE 或 YOLO-World 預標，再人工修正；測試集用另一個場次拍攝。實體門把用 `course_best.pt` 的 `red_bar`：組員確認 `red_bar` 就是實際場地的門把（2026-12-09）；直接用；M04 試跑時常認不到才做選做的實體門把驗證與補訓。
- 權重不進 git，記錄在 `weights/README.md`（來源、類別、SHA-256）。

## 理由

`course_best.pt` 是課程端提供的資源，預設可用；先驗證再用會占掉 A 的人力與場地時段（原本的門把驗證在人力要徑上）。整合測試本身就會暴露辨識問題，到時再補做。

## 待確認

無。類別順序已由 V04 確認，見 `weights/README.md`。

## 來源

[Ultralytics 訓練](https://docs.ultralytics.com/modes/train/)、[YOLOE](https://docs.ultralytics.com/models/yoloe/)、[YOLO-World](https://docs.ultralytics.com/models/yolo-world/)（2026-12-08 查閱）
