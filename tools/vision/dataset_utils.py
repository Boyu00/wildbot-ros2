"""鋁罐資料集（V01–V03）共用的純 Python 工具：不需要 cv2 或 ultralytics，可單元測試。

資料夾結構（datasets/ 不進 git，放雲端硬碟）：

    datasets/coke_can/
      images/<場次>/xxx.jpg        # extract_frames.py 抽出的幀；干擾物場次的名稱以 distractor_ 開頭
      labels/<場次>/xxx.txt        # YOLO 格式：class cx cy w h（0–1）；干擾物是空檔
      splits/train.txt、val.txt、test.txt、data.yaml   # make_split.py 產生

Ultralytics 會把影像路徑中的 /images/ 換成 /labels/ 找標註，所以兩個資料夾要平行。
"""
from __future__ import annotations

import random
from pathlib import Path

IMAGE_SUFFIXES = (".jpg", ".jpeg", ".png")
DISTRACTOR_PREFIX = "distractor_"


def sharpness_cutoff(values: list[float], drop_fraction: float, floor: float = 0.0) -> float:
    """一支影片的清晰度門檻：丟掉最模糊的 drop_fraction（0–1），且不低於 floor。

    固定門檻會把光滑地板、木桌這類紋理少的清楚畫面也丟掉；每支影片跟自己比才公平。
    回傳值以上（含）的幀保留。
    """
    if not 0.0 <= drop_fraction < 1.0:
        raise ValueError("drop_fraction 必須在 [0, 1) 之間")
    if not values or drop_fraction == 0.0:
        return floor
    ordered = sorted(values)
    return max(ordered[int(len(ordered) * drop_fraction)], floor)


def xyxy_to_yolo(box: tuple[float, float, float, float], width: int, height: int) -> tuple[float, float, float, float]:
    """像素框 (x1, y1, x2, y2) → YOLO 正規化 (cx, cy, w, h)；超出影像的部分會被裁掉。"""
    if width <= 0 or height <= 0:
        raise ValueError("影像寬高必須大於 0")
    x1, y1, x2, y2 = box
    x1, x2 = sorted((min(max(x1, 0.0), width), min(max(x2, 0.0), width)))
    y1, y2 = sorted((min(max(y1, 0.0), height), min(max(y2, 0.0), height)))
    return ((x1 + x2) / 2 / width, (y1 + y2) / 2 / height, (x2 - x1) / width, (y2 - y1) / height)


def format_label_lines(boxes: list[tuple[float, float, float, float]], width: int, height: int,
                       class_id: int = 0, min_size: float = 0.002) -> str:
    """一張圖的 YOLO 標註檔內容；裁切後寬或高小於 min_size（正規化）的框丟掉。"""
    lines = []
    for b in boxes:
        cx, cy, w, h = xyxy_to_yolo(b, width, height)
        if w < min_size or h < min_size:
            continue
        lines.append(f"{class_id} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}")
    return "\n".join(lines) + ("\n" if lines else "")


def label_path_for(image_path: Path) -> Path:
    """依 Ultralytics 的規則，由影像路徑算出標註路徑（最後一個 images 資料夾換成 labels）。"""
    parts = list(image_path.parts)
    for i in range(len(parts) - 1, -1, -1):
        if parts[i] == "images":
            parts[i] = "labels"
            return Path(*parts).with_suffix(".txt")
    raise ValueError(f"{image_path} 不在 images/ 資料夾底下")


def list_images(folder: Path) -> list[Path]:
    return sorted(p for p in folder.rglob("*") if p.suffix.lower() in IMAGE_SUFFIXES)


def split_by_session(images_root: Path, test_sessions: list[str], val_fraction: float,
                     seed: int = 0) -> dict[str, list[Path]]:
    """依場次切分：test_sessions 整個場次只當測試集（D06：測試集用另一個場次拍攝），
    其餘場次的影像隨機切成 train／val。干擾物場次照同樣規則分配。

    同一場次的連續幀非常相似，所以 test 一定要以場次為單位切；val 只用來挑 epoch，隨機切即可。
    """
    if not 0.0 <= val_fraction < 1.0:
        raise ValueError("val_fraction 必須在 [0, 1)")
    sessions = sorted(p.name for p in images_root.iterdir() if p.is_dir())
    unknown = sorted(set(test_sessions) - set(sessions))
    if unknown:
        raise ValueError(f"找不到測試場次 {unknown}；現有場次 {sessions}")
    if not test_sessions:
        raise ValueError("至少要指定一個測試場次")
    train_pool: list[Path] = []
    test: list[Path] = []
    for s in sessions:
        imgs = list_images(images_root / s)
        (test if s in test_sessions else train_pool).extend(imgs)
    rng = random.Random(seed)
    rng.shuffle(train_pool)
    n_val = int(round(len(train_pool) * val_fraction))
    return {"train": sorted(train_pool[n_val:]), "val": sorted(train_pool[:n_val]), "test": sorted(test)}


def is_distractor(image_path: Path) -> bool:
    return any(part.startswith(DISTRACTOR_PREFIX) for part in image_path.parts)


def iou_xyxy(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def count_matches(gt: list[tuple[float, float, float, float]], pred: list[tuple[float, float, float, float]],
                  iou_threshold: float = 0.5) -> int:
    """一對一貪婪配對（IoU 由高到低），回傳配到的真值框數量；用來算召回率。"""
    pairs = sorted(((iou_xyxy(g, p), i, j) for i, g in enumerate(gt) for j, p in enumerate(pred)), reverse=True)
    used_g: set[int] = set()
    used_p: set[int] = set()
    for iou, i, j in pairs:
        if iou < iou_threshold:
            break
        if i in used_g or j in used_p:
            continue
        used_g.add(i)
        used_p.add(j)
    return len(used_g)


def read_yolo_labels(path: Path, width: int, height: int) -> list[tuple[float, float, float, float]]:
    """讀 YOLO 標註檔 → 像素框 (x1, y1, x2, y2)。"""
    boxes = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        _, cx, cy, w, h = line.split()[:5]
        cx, cy, w, h = float(cx) * width, float(cy) * height, float(w) * width, float(h) * height
        boxes.append((cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2))
    return boxes
