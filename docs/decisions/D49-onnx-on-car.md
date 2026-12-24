# D49　實車偵測在車上電腦用 ONNX（onnxruntime）推論

- 狀態：提議（組員 A，2026-12-13）
- 受影響路徑：common/detection.py、weights/README.md、車上的 Docker 映像（E03）

## 決定

- 實車的偵測節點跑在車上的電腦（ASUS PN54，AMD Ryzen AI 7 350），只用 CPU。
- 權重檔是 `.onnx` 時，`YoloDetector` 改用 onnxruntime 推論；`.pt` 照舊用 ultralytics（模擬與筆電不變）。罐子用 `coke_can.onnx`、門把用 `course_best.onnx`，都由 Ultralytics `export(format="onnx", imgsz=(480, 640))` 匯出。推論時影像等比例縮放、補邊放進 480×640，任何解析度都能用，不需要與相機同比例。車上彩色影像實測 1280×720、rgb8（2026-12-13 讀 `/camera/color/image_raw`，與 camera_info 一致）；驅動設定若之後改了解析度，程式不用改。16:9 會上下補邊，手機拍的走廊測試集也是 16:9，召回率就是用同樣的補邊量的。
- 擴充 [D09](D09-pure-python-core.md) 的例外：`common/detection.py` 除了 ultralytics，也可以延遲 import onnxruntime 與 cv2；其他 `common/` 模組不變。
- 車上的 Docker 映像只需要多裝 onnxruntime，不裝 PyTorch 與 ultralytics。

## 理由

- 車上 `wildbot` 容器只有 OpenCV 4.6 與 numpy，沒有 PyTorch、ultralytics、onnxruntime（2026-12-13 在車上查）；改用 `.pt` 要在映像加 1 GB 以上的套件。onnxruntime 約 15 MB。
- 車上 CPU 實測（獨立 venv，不在容器內）：`coke_can` 480×640 約 86 FPS、限 4 執行緒約 89 FPS，遠高於 V05 的 5 FPS。
- 兩條路徑輸出一致：走廊測試集召回率都是 0.936（132/141）；`course_best` 在 83 張 Unity 畫面上的框全部對得上。

## 待確認

- 目前車上跑 `.pt`（`detector_field.yaml`，罐子 `imgsz` 960）；`.onnx` 是 480×640 匯出，要換用必須先以 960 重新匯出並重比對，否則 `YoloDetector` 會報錯。
- C 同意在映像加 onnxruntime（E03），以及容器內 numpy 1.26 與 onnxruntime 的版本搭配。
- 是否改匯出 384×640（剛好裝下 16:9，少算補邊）：要重新比對與 `.pt` 的輸出一致後再換；目前 480×640 已約 86 FPS，不急。
- V05：在車上跑完整的 DetectorNode（含影像解碼與 ROS 訊息）量 FPS 與延遲，並同時跑導航，確認 CPU 夠用。
