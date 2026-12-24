# 模型權重

權重檔不進 git（`.gitignore` 排除 `*.pt`、`*.onnx`）。這份說明會 commit，用來記錄每個權重檔的來源與內容。程式用環境變數 `WILDBOT_WEIGHTS_DIR` 找這個資料夾，不寫死路徑。

| 檔名 | 來源 | 類別（順序已由 V04 確認） | 訓練資訊 | SHA-256 | 用途 |
| --- | --- | --- | --- | --- | --- |
| `course_best.pt` | 助教共享雲端資料夾 `wildbot` 的 `best.pt` | `black_bear`、`purple_panda_figure`、`red_bar`、`robot` | yolo26n 微調，Ultralytics 8.4.50，2026-05-14；訓練資料不明 | `66d96497b4ec265abef1907a701f066919655ef36e1dcba6ef781ab8dc9291e4` | 模擬熊貓、門把與實體門把（`red_bar`），直接使用 |
| `coke_can.pt` | 本組訓練（V03 第一版，`tools/vision/train_can.py`） | `coke_can` | 由 `yolo26n.pt` 微調，Ultralytics 8.4.231、torch 2.15.0+cu132（RTX 3050 Laptop），2026-12-13；手機三個場次共 410 張：訓練 267、驗證 47，走廊場次 96 張只當測試集；imgsz 640、batch 16，第 22 epoch 最佳（第 42 epoch 提早停止）；沒裝 albumentations，未加模糊增強 | `07d59f1a558d43d41df70730b3e8d49f47414081dac152cdce7f282e93ba7a4d` | 實體鋁罐偵測；V03 尚未通過（見下） |
| `coke_can.onnx` | 由 `coke_can.pt` 匯出（Ultralytics 8.4.231，`export(format="onnx", imgsz=(480, 640), opset=17, simplify=True)`），2026-12-13 | `coke_can` | 同 `coke_can.pt` | `c2a9774f4ef8ec7cacc16cee098998ec5b7860be8c3b78a2ae72f171f37aa0e8` | 備用，目前沒有設定檔使用（D49 提議；車上跑 `.pt`）；走廊測試集召回率與 `.pt` 相同 |
| `course_best.onnx` | 由 `course_best.pt` 匯出（同上） | 同 `course_best.pt` | 同 `course_best.pt` | `fda66bc1a2bff19ef31a18c4f7bbb792d8f05b840e7cdf12a4b24ea150041e53` | 備用，目前沒有設定檔使用（D49 提議）；Unity 畫面的框與 `.pt` 一致 |
| `yolo26n.pt` | Ultralytics 官方 GitHub release（`ultralytics/assets` v8.4.0），雜湊與 release 頁面一致 | COCO 80 類 | 官方預訓練 | `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef` | 只當 `coke_can.pt` 的微調起點，節點不載入 |
| `yoloe-26s-seg.pt` | 同上（v8.4.0） | 開放詞彙，執行時以文字提示指定（`prelabel.py` 預設 coke can、aluminum can、soda can） | 官方預訓練 | `48f24206bc8680d60cbbfa296b0140da849669b9515058b72f5a945142df0654` | 只用於 V02 預標（`tools/vision/prelabel.py`），節點不載入 |
| `mobileclip2_b.ts` | 同上（v8.4.0） | YOLOE 的文字編碼器（TorchScript） | 官方預訓練 | `35d7f213e4d75f38514e4656ad3cb91158bd33e3805d8ac349f23b186f66982f` | 只用於 V02 預標；執行 `prelabel.py` 時的工作目錄要有這個檔 |

- 類別順序：2026-12-09 `tests/integration_detector.py` 載入模型讀 `YOLO('course_best.pt').names`，與上表相同（V04）。
- 模擬的遠處熊貓常被認成 `black_bear`（Task1_Panda 沒有黑熊），DetectorNode 用 `label_aliases` 改名為 `purple_panda_figure`。
- `red_bar` 就是實際場地的門把（組員確認，2026-12-09）。Unity 模擬的金色門把認不到（`docs/test_log.md` 2026-12-11）。課程提供的權重直接用；整合測試認不到時才做選做的驗證與補訓（`docs/02_工作拆分與要徑.md` 第 8 節）。
- `coke_can.pt` 在走廊測試集：mAP50 0.973、召回率 0.936（132/141，conf 0.25、IoU 0.5），召回率未達 V03 的 0.95；沒抓到的 9 個是 2 m 外的小罐（7）與畫面邊緣的半罐（2）。誤報 9 個中 8 個是紅色方塊。干擾物誤報率還沒有資料可算。細節見 `docs/ai/log/2026-12-13_A_V01-V03鋁罐資料與第一版模型.md`。
- 新增權重時，在表中加一列，並用 `sha256sum` 算雜湊。
