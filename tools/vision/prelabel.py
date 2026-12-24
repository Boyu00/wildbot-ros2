"""V02：用開放詞彙模型預標 coke_can，輸出 YOLO 格式到 datasets/coke_can/labels/<場次>/。

預標只是起點，一定要人工修正（AGENTS.md：不得把預標當成真值）。所以每個場次會留一個
labels/<場次>/UNREVIEWED 標記檔；人工修正完（例如用 X-AnyLabeling、Label Studio、CVAT 匯入 YOLO 格式）
再刪掉它，make_split.py 才會收這個場次。干擾物場次（distractor_ 開頭）直接寫空標註，不跑模型。

    python tools/vision/prelabel.py --session 1209_lab
    python tools/vision/prelabel.py --session 1209_lab --backend yoloe --model yoloe-11s-seg.pt

需要：pip install ultralytics。--model 是 Ultralytics 官方權重名稱時會自動下載；預設 YOLO-World。
API 依 Ultralytics 文件（YOLO-World：https://docs.ultralytics.com/models/yolo-world/ ，
YOLOE：https://docs.ultralytics.com/models/yoloe/ ）；本機尚未實際執行過，版本不同時以文件為準。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from dataset_utils import DISTRACTOR_PREFIX, format_label_lines, label_path_for, list_images  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[2]
UNREVIEWED = "UNREVIEWED"


def load_model(backend: str, model_name: str, prompts: list[str]):
    if backend == "yolo-world":
        from ultralytics import YOLOWorld
        model = YOLOWorld(model_name)
        model.set_classes(prompts)
        return model
    from ultralytics import YOLOE
    model = YOLOE(model_name)
    try:
        model.set_classes(prompts, model.get_text_pe(prompts))
    except (AttributeError, TypeError):
        model.set_classes(prompts)  # 較新版本可能只需要名稱
    return model


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--session", required=True)
    ap.add_argument("--root", type=Path, default=REPO_ROOT / "datasets" / "coke_can")
    ap.add_argument("--backend", choices=("yolo-world", "yoloe"), default="yolo-world")
    ap.add_argument("--model", default="yolov8s-worldv2.pt")
    ap.add_argument("--prompt", action="append", default=None,
                    help="文字提示，可重複；預設 'coke can'、'aluminum can'、'soda can'，全部輸出成類別 0")
    ap.add_argument("--conf", type=float, default=0.15, help="預標寧可多框，人工刪比補框快")
    ap.add_argument("--overwrite", action="store_true", help="覆寫已存在的標註（預設不覆寫，避免蓋掉人工修正）")
    args = ap.parse_args()

    images_dir = args.root / "images" / args.session
    if not images_dir.is_dir():
        print(f"找不到 {images_dir}；先執行 extract_frames.py", file=sys.stderr)
        return 1
    images = list_images(images_dir)
    if not images:
        print(f"{images_dir} 沒有影像", file=sys.stderr)
        return 1
    labels_dir = args.root / "labels" / args.session
    labels_dir.mkdir(parents=True, exist_ok=True)

    distractor = args.session.startswith(DISTRACTOR_PREFIX)
    model = None
    if not distractor:
        try:
            model = load_model(args.backend, args.model, args.prompt or ["coke can", "aluminum can", "soda can"])
        except ImportError:
            print("需要 ultralytics：pip install ultralytics", file=sys.stderr)
            return 1

    written = skipped = boxes_total = 0
    for img in images:
        out = label_path_for(img)
        if out.exists() and not args.overwrite:
            skipped += 1
            continue
        if distractor:
            out.write_text("", encoding="utf-8")
        else:
            r = model.predict(str(img), conf=args.conf, verbose=False)[0]
            h, w = r.orig_shape
            boxes = [tuple(map(float, b)) for b in r.boxes.xyxy.cpu().numpy()]
            boxes_total += len(boxes)
            out.write_text(format_label_lines(boxes, w, h), encoding="utf-8")
        written += 1
    (labels_dir / UNREVIEWED).write_text("人工修正完成後刪除這個檔案，make_split.py 才會收這個場次。\n",
                                         encoding="utf-8")
    print(f"{args.session}：寫入 {written} 個標註檔（{boxes_total} 個框），略過已存在 {skipped} 個 → {labels_dir}")
    print("下一步：人工修正，完成後刪除", labels_dir / UNREVIEWED)
    return 0


if __name__ == "__main__":
    sys.exit(main())
