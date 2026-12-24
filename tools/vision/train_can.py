"""V03：從預訓練權重微調 coke_can，完成後把 best.pt 複製到 weights/ 並印出 SHA-256（填 weights/README.md）。

    python tools/vision/train_can.py --base yolo26n.pt --epochs 80
    # Colab：把 datasets/coke_can 上傳後，--data 指到那裡的 splits/data.yaml

需要：pip install ultralytics；有 GPU 時自動使用（CPU 也能跑但很慢）。
增強：亮度與色調變化、縮放、平移、左右翻轉，加上 Ultralytics 預設的 mosaic；
安裝 albumentations 時 Ultralytics 會再加模糊等增強，用來接近車上相機較糊的畫面。
訓練用的影像大小 640，與車上相機 640x480 對齊。
"""
from __future__ import annotations

import argparse
import hashlib
import shutil
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", type=Path, default=REPO_ROOT / "datasets" / "coke_can" / "splits" / "data.yaml")
    ap.add_argument("--base", default="yolo26n.pt", help="預訓練權重；與 course_best.pt 同系列，車上推論較快")
    ap.add_argument("--epochs", type=int, default=80)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default=None, help="例如 0 或 cpu；預設自動")
    ap.add_argument("--name", default="coke_can")
    ap.add_argument("--out-weights", type=Path, default=REPO_ROOT / "weights" / "coke_can.pt")
    args = ap.parse_args()

    if not args.data.is_file():
        print(f"找不到 {args.data}；先執行 make_split.py", file=sys.stderr)
        return 1
    try:
        from ultralytics import YOLO
    except ImportError:
        print("需要 ultralytics：pip install ultralytics", file=sys.stderr)
        return 1

    model = YOLO(args.base)
    results = model.train(
        data=str(args.data), epochs=args.epochs, imgsz=args.imgsz, batch=args.batch, device=args.device,
        project=str(REPO_ROOT / "runs" / "coke_can"), name=args.name, exist_ok=False,
        patience=20, hsv_h=0.015, hsv_s=0.6, hsv_v=0.5, degrees=5.0, translate=0.1, scale=0.5, fliplr=0.5,
    )
    best = Path(results.save_dir) / "weights" / "best.pt"
    if not best.is_file():
        print(f"訓練結束但找不到 {best}", file=sys.stderr)
        return 1
    args.out_weights.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(best, args.out_weights)
    digest = hashlib.sha256(args.out_weights.read_bytes()).hexdigest()
    print(f"權重：{args.out_weights}\nSHA-256：{digest}")
    print("下一步：python tools/vision/eval_can.py，結果與雜湊記入 weights/README.md")
    return 0


if __name__ == "__main__":
    sys.exit(main())
