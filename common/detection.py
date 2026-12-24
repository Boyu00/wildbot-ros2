"""YOLO 偵測包裝與模擬門把的顏色偵測，對應 class_perception.puml 的 common.detection（負責人：A）。

決策 D09：ultralytics 只在這個檔案 import，而且延遲到建立 YoloDetector 時才 import，
其他 common/ 模組與單元測試不需要安裝 ultralytics。
D49（提議）：權重檔是 .onnx 時改用 onnxruntime 推論（車上的容器沒有 PyTorch），onnxruntime 與 cv2
同樣延遲 import；.pt 照舊用 ultralytics。兩種的前處理、後處理對齊 Ultralytics 的預設（置中補邊 114、
信心度門檻、同類別 NMS IoU 0.7），輸出一樣經過 _to_detections。
決策 D06：模擬用 course_best.pt；實車鋁罐用自己訓練的權重。權重不進 git，路徑由呼叫端
（DetectorNode 讀 WILDBOT_WEIGHTS_DIR）給。AGENTS.md：.pt 是 pickle，只載入 weights/README.md 有記錄的檔案。
"""
from __future__ import annotations

import ast
from pathlib import Path
from typing import Any, Sequence

import numpy as np

from common.types import Detection

# 別名合併後，同類別、重疊（IoU）超過這個值的框當成同一個物體，只留信心度最高的。
# YOLO 的 NMS 只在同一類別內做；同一隻熊貓同時被認成 purple_panda_figure 與 black_bear 時，
# 改名後會剩兩個幾乎重疊的框，TargetMemory 會把第二個點當成另一個目標。
_DUPLICATE_IOU = 0.5
# 與 Ultralytics predict 的預設相同，ONNX 與 .pt 兩條路徑才會給出一樣的框
_NMS_IOU = 0.7
_MAX_DET = 300
_PAD_VALUE = 114
_MIN_GAMMA = 0.35      # 最多提亮到這個 gamma，再低雜訊會太重
_GAMMA_STEPS = 64


class YoloDetector:
    """aliases：輸出前把類別改名，例如模擬把 black_bear 當成 purple_panda_figure（遠處熊貓常被認成黑熊）。
    同一個物體類別一致，TargetMemory 才不會因為類別跳動把一隻熊貓記成兩個目標。"""

    def __init__(self, weights_path: str, labels: list[str], min_confidence: float,
                 aliases: dict[str, str] | None = None, imgsz: int = 640, shadow_level: float = 0.0) -> None:
        """imgsz：推論時影像長邊縮到幾像素；shadow_level：> 0 時先用 lift_shadows() 補亮暗處。"""
        if imgsz <= 0:
            raise ValueError("imgsz 必須大於 0")
        if not 0.0 <= shadow_level < 255.0:
            raise ValueError("shadow_level 必須在 0–255 之間（不含 255）")
        if not 0.0 <= min_confidence <= 1.0:
            raise ValueError("min_confidence 必須在 0–1 之間")
        if not labels:
            raise ValueError("labels 不可為空：要明確指定這個模型要輸出哪些類別")
        aliases = dict(aliases or {})
        unknown = [src for src in aliases if src not in labels]
        if unknown:
            raise ValueError(f"aliases 的來源類別 {unknown} 不在 labels 裡，永遠不會用到")
        chained = [src for src, dst in aliases.items() if dst in aliases]
        if chained:
            raise ValueError(f"aliases 不可連鎖改名：{chained} 改成的類別又被改名")
        path = Path(weights_path)
        if not path.is_file():
            raise FileNotFoundError(
                f"找不到權重檔 {path}；確認 WILDBOT_WEIGHTS_DIR 與 weights/README.md 列出的檔名")
        self.weights_path = str(path)
        self.labels = list(labels)
        self.min_confidence = min_confidence
        self.aliases = aliases
        self._imgsz = int(imgsz)
        self._shadow_level = float(shadow_level)
        if path.suffix.lower() == ".onnx":
            self._model = _OnnxModel(path)
            _check_onnx_imgsz(path.name, self._model.input_hw, self._imgsz)
        else:
            try:
                from ultralytics import YOLO  # 延遲 import（D09）
            except ImportError as e:
                raise ImportError("YoloDetector 需要 ultralytics：pip install ultralytics") from e
            self._model = YOLO(self.weights_path)
        self._names = _names_dict(self._model.names)
        missing = [lb for lb in self.labels if lb not in self._names.values()]
        if missing:
            raise ValueError(f"權重 {path.name} 沒有類別 {missing}；模型的類別是 {list(self._names.values())}")

    def detect(self, image_bgr: Any) -> list[Detection]:
        """image_bgr：H×W×3 的 BGR uint8 numpy 陣列（cv2 解碼的格式）。distance_m 一律是 None，由定位節點填。"""
        if self._shadow_level > 0:
            image_bgr = lift_shadows(image_bgr, self._shadow_level)
        if isinstance(self._model, _OnnxModel):
            xyxy, conf, cls = self._model.predict(image_bgr, self.min_confidence)
        else:
            boxes = self._model.predict(image_bgr, conf=self.min_confidence, imgsz=self._imgsz,
                                        verbose=False)[0].boxes
            xyxy, conf, cls = boxes.xyxy.cpu().numpy(), boxes.conf.cpu().numpy(), boxes.cls.cpu().numpy()
        return _to_detections(xyxy, conf, cls, self._names, self.labels, self.min_confidence, self.aliases)


class _OnnxModel:
    """Ultralytics 匯出的 YOLO ONNX（format="onnx"），用 onnxruntime 在 CPU 上推論。
    類別名稱讀 ONNX metadata 的 names；輸入尺寸讀模型的輸入形狀（固定尺寸匯出）。"""

    def __init__(self, path: Path) -> None:
        try:
            import onnxruntime as ort  # 延遲 import（D49）
        except ImportError as e:
            raise ImportError("載入 .onnx 權重需要 onnxruntime：pip install onnxruntime") from e
        self._session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
        meta = self._session.get_modelmeta().custom_metadata_map
        if "names" not in meta:
            raise ValueError(f"{path.name} 的 metadata 沒有 names：要用 Ultralytics 的 export(format='onnx') 匯出")
        self.names = ast.literal_eval(meta["names"])
        inp = self._session.get_inputs()[0]
        self._input_name = inp.name
        _, _, h, w = inp.shape
        if not (isinstance(h, int) and isinstance(w, int)):
            raise ValueError(f"{path.name} 的輸入尺寸不是固定值 {inp.shape}：匯出時不要開 dynamic")
        self.input_hw = (h, w)

    def predict(self, image_bgr: Any, min_confidence: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        import cv2  # 延遲 import（D49）

        r, (top, left), (nh, nw) = _letterbox_params(image_bgr.shape[:2], self.input_hw)
        h, w = self.input_hw
        resized = cv2.resize(image_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
        canvas = np.full((h, w, 3), _PAD_VALUE, np.uint8)
        canvas[top:top + nh, left:left + nw] = resized
        x = np.ascontiguousarray(canvas[:, :, ::-1].transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
        out = self._session.run(None, {self._input_name: x})[0]
        xyxy, conf, cls = _decode_output(out, min_confidence)
        return _unletterbox(xyxy, r, top, left, image_bgr.shape[:2]), conf, cls


def _check_onnx_imgsz(name: str, input_hw: tuple[int, int], imgsz: int) -> None:
    """ONNX 的輸入尺寸匯出時就固定，不能像 .pt 依 imgsz 縮放；長邊不同就報錯，不默默用別的尺寸推論。"""
    if max(input_hw) != imgsz:
        raise ValueError(f"{name} 的輸入是 {input_hw[0]}×{input_hw[1]}，長邊與 imgsz {imgsz} 不同："
                         "用這個 imgsz 重新匯出，或把 imgsz 改成模型的長邊")


def _letterbox_params(src_hw: tuple[int, int], dst_hw: tuple[int, int]) -> tuple[float, tuple[int, int], tuple[int, int]]:
    """與 Ultralytics LetterBox（置中、補邊）相同的縮放比例、上方與左方補邊、縮放後尺寸。"""
    (sh, sw), (dh, dw) = src_hw, dst_hw
    r = min(dh / sh, dw / sw)
    nh, nw = int(round(sh * r)), int(round(sw * r))
    pad_h, pad_w = (dh - nh) / 2, (dw - nw) / 2
    return r, (int(round(pad_h - 0.1)), int(round(pad_w - 0.1))), (nh, nw)


def _unletterbox(xyxy: np.ndarray, r: float, top: int, left: int, src_hw: tuple[int, int]) -> np.ndarray:
    """模型輸入座標 → 原影像座標，並裁在影像範圍內。"""
    out = np.asarray(xyxy, dtype=np.float64).reshape(-1, 4).copy()
    out[:, [0, 2]] = ((out[:, [0, 2]] - left) / r).clip(0, src_hw[1])
    out[:, [1, 3]] = ((out[:, [1, 3]] - top) / r).clip(0, src_hw[0])
    return out


def _decode_output(out: np.ndarray, min_confidence: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """兩種 Ultralytics ONNX 輸出：
    - (1, N, 6)：已去重疊（end2end），每列 x1, y1, x2, y2, conf, cls；
    - (1, 4 + 類別數, N)：原始預測，前 4 列 cx, cy, w, h，其餘是各類別分數，要自己做同類別 NMS。"""
    out = np.asarray(out)
    if out.ndim != 3 or out.shape[0] != 1:
        raise ValueError(f"不認得的 ONNX 輸出形狀 {out.shape}")
    if out.shape[2] == 6 and out.shape[1] != 6:
        p = out[0][out[0, :, 4] >= min_confidence]
        return p[:, :4], p[:, 4], p[:, 5]
    p = out[0].T
    scores = p[:, 4:]
    cls = scores.argmax(1)
    conf = scores[np.arange(len(p)), cls]
    keep = conf >= min_confidence
    p, conf, cls = p[keep], conf[keep], cls[keep]
    xyxy = np.stack([p[:, 0] - p[:, 2] / 2, p[:, 1] - p[:, 3] / 2,
                     p[:, 0] + p[:, 2] / 2, p[:, 1] + p[:, 3] / 2], 1) if len(p) else np.zeros((0, 4))
    idx = _nms_per_class(xyxy, conf, cls, _NMS_IOU)[:_MAX_DET]
    return xyxy[idx], conf[idx], cls[idx].astype(np.float64)


def _nms_per_class(xyxy: np.ndarray, conf: np.ndarray, cls: np.ndarray, iou_thr: float) -> np.ndarray:
    """同類別內依信心度由高到低，丟掉與已留下的框 IoU > iou_thr 的框；回傳留下的索引（信心度由高到低）。"""
    order = np.argsort(-conf, kind="stable")
    kept: list[int] = []
    for i in order:
        if all(cls[k] != cls[i] or _iou(tuple(xyxy[k]), tuple(xyxy[i])) <= iou_thr for k in kept):
            kept.append(int(i))
    return np.array(kept, dtype=np.int64)


def lift_shadows(image_bgr: Any, level: float) -> Any:
    """把暗的區域用 gamma 提亮到平均灰階約 level，已經夠亮的區域不動（M02）。

    依區域而不是整張的平均亮度決定：罐子在陰影裡、畫面其他地方很亮時，整張平均看不出暗。
    2026-12-15 暗光照片的罐子信心約 0.16，補光後才超過門檻；數字見 detector_field.yaml。
    """
    import cv2  # 延遲 import
    import numpy as np
    h, w = image_bgr.shape[:2]
    small = cv2.resize(cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY), (64, 36), interpolation=cv2.INTER_AREA)
    mean = np.clip(cv2.GaussianBlur(small, (0, 0), 4).astype(np.float32), 1.0, 250.0)
    gamma = np.clip(np.log(level / 255.0) / np.log(mean / 255.0), _MIN_GAMMA, 1.0)
    if gamma.min() > 0.99:
        return image_bgr
    # 每個像素查表（列＝gamma 級數、行＝原灰階）；用 remap 查，1280×720 比 numpy 索引快一半以上
    index = cv2.resize((gamma - _MIN_GAMMA) / (1.0 - _MIN_GAMMA) * (_GAMMA_STEPS - 1), (w, h))
    index = np.rint(index).astype(np.int16)
    gammas = np.linspace(_MIN_GAMMA, 1.0, _GAMMA_STEPS)[:, None]
    table = np.rint((np.arange(256) / 255.0)[None, :] ** gammas * 255.0).astype(np.uint8)
    return cv2.merge([cv2.remap(table, cv2.merge([c.astype(np.int16), index]), None, cv2.INTER_NEAREST)
                      for c in cv2.split(image_bgr)])


def _names_dict(names: Any) -> dict[int, str]:
    if isinstance(names, dict):
        return {int(k): str(v) for k, v in names.items()}
    return {i: str(v) for i, v in enumerate(names)}


def _to_detections(xyxy: Sequence[Sequence[float]], conf: Sequence[float], cls: Sequence[float],
                   names: dict[int, str], labels: list[str], min_confidence: float,
                   aliases: dict[str, str] | None = None) -> list[Detection]:
    """把模型輸出的陣列轉成 Detection，只留 labels 內、信心度 ≥ min_confidence 的框，依信心度由高到低。
    再依 aliases 改名，改名後同類別且 IoU > _DUPLICATE_IOU 的框只留信心度最高的。"""
    aliases = aliases or {}
    if not len(xyxy) == len(conf) == len(cls):
        raise ValueError("xyxy、conf、cls 的長度不一致")
    wanted = set(labels)
    out = []
    for box, c, k in zip(xyxy, conf, cls):
        label = names.get(int(k))
        if label is None:
            raise ValueError(f"模型輸出未知的類別編號 {int(k)}")
        if label not in wanted or float(c) < min_confidence:
            continue
        x1, y1, x2, y2 = (float(v) for v in box)
        out.append(Detection(label=aliases.get(label, label), confidence=float(c),
                             box_xyxy=(x1, y1, x2, y2), distance_m=None))
    out.sort(key=lambda d: d.confidence, reverse=True)
    kept: list[Detection] = []
    for d in out:
        if all(k.label != d.label or _iou(k.box_xyxy, d.box_xyxy) <= _DUPLICATE_IOU for k in kept):
            kept.append(d)
    return kept


def _iou(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    inter = w * h
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union


class ColorDetector:
    """HSV 顏色門檻偵測（S09）：模擬的門把是金色橫桿，course_best.pt 的 red_bar 認不到（S18 最高 0.006）。
    只在模擬用；實車門把仍用 YoloDetector（detector_field.yaml）。

    只看 roi_xyxy（x1, y1, x2, y2，像素，右下不含）內的像素：模擬車身也是黃色，影像左右邊緣有門框直桿。
    遮罩做 5×5 閉運算接起斷開的橫桿，輸出面積最大的一塊（≥ min_area_px）的外框，
    類別固定為 label、confidence 1.0。hsv_lower／hsv_upper 是 OpenCV 的 HSV（H 0–179、S 與 V 0–255），
    上下限都包含，H 不能跨過 179→0（紅色要分兩段，這裡用不到）。
    cv2 延遲到建立時才 import，其他 common/ 模組不需要 OpenCV。"""

    def __init__(self, label: str, hsv_lower: tuple[int, int, int], hsv_upper: tuple[int, int, int],
                 roi_xyxy: tuple[int, int, int, int], min_area_px: int) -> None:
        if not label:
            raise ValueError("label 不可為空")
        lower, upper = tuple(int(v) for v in hsv_lower), tuple(int(v) for v in hsv_upper)
        if len(lower) != 3 or len(upper) != 3:
            raise ValueError("hsv_lower、hsv_upper 要各 3 個數（H、S、V）")
        for lo, hi, top in zip(lower, upper, (179, 255, 255)):
            if not 0 <= lo <= hi <= top:
                raise ValueError(f"HSV 範圍不合法：{lower}–{upper}（H 0–179、S/V 0–255，下限 ≤ 上限）")
        roi = tuple(int(v) for v in roi_xyxy)
        if len(roi) != 4 or not (0 <= roi[0] < roi[2] and 0 <= roi[1] < roi[3]):
            raise ValueError(f"roi_xyxy 要是 (x1, y1, x2, y2) 且 x1 < x2、y1 < y2，收到 {roi_xyxy}")
        if min_area_px < 1:
            raise ValueError("min_area_px 必須 ≥ 1")
        try:
            import cv2  # 延遲 import
            import numpy as np
        except ImportError as e:
            raise ImportError("ColorDetector 需要 OpenCV：pip install opencv-python-headless") from e
        self._cv2, self._np = cv2, np
        self.label = label
        self.hsv_lower = lower
        self.hsv_upper = upper
        self.roi_xyxy = roi
        self.min_area_px = int(min_area_px)

    def detect(self, image_bgr: Any) -> list[Detection]:
        """image_bgr：H×W×3 的 BGR uint8 numpy 陣列。distance_m 一律是 None，由定位節點填。"""
        cv2, np = self._cv2, self._np
        h, w = image_bgr.shape[:2]
        x1, y1, x2, y2 = self.roi_xyxy
        if x2 > w or y2 > h:
            # ROI 是對 640×480 調的像素值：影像大小不同時車身與門框可能落在 ROI 內，不能默默裁切
            raise ValueError(f"roi_xyxy {self.roi_xyxy} 超出 {w}×{h} 的影像")
        hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
        mask = np.zeros((h, w), np.uint8)
        mask[y1:y2, x1:x2] = cv2.inRange(hsv[y1:y2, x1:x2], self.hsv_lower, self.hsv_upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        if n <= 1:
            return []
        best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        bx, by, bw, bh, area = (int(v) for v in stats[best])
        if area < self.min_area_px:
            return []
        return [Detection(label=self.label, confidence=1.0,
                          box_xyxy=(float(bx), float(by), float(bx + bw), float(by + bh)), distance_m=None)]
