"""V03／V05：在測試集上評估鋁罐模型。

    python tools/vision/eval_can.py --weights weights/coke_can.pt                    # V03：手機的獨立場次
    python tools/vision/eval_can.py --weights weights/coke_can.pt --images datasets/coke_can_car/images/1212_car
                                                                                    # V05：車上相機拍的測試集

輸出三個數字，對照 tasks.csv 的門檻：
- mAP50（只在用 --data 的 test 分割時計算，用 Ultralytics val）        V03 門檻 ≥ 0.90
- 召回率：真值框被 IoU ≥ 0.5 的偵測框配到的比例                         V03、V05 門檻 ≥ 0.95
- 干擾物誤報率：干擾物影像（路徑含 distractor_）中有任何偵測的比例         V03 門檻 ≤ 5%

限制：召回率還沒按距離分組。要算「0.3–1.5 m」的召回率，拍測試集時把不同距離放在不同場次資料夾
（例如 1212_car_0.5m），分別用 --images 執行。
需要：pip install ultralytics opencv-python。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from dataset_utils import count_matches, is_distractor, label_path_for, list_images, read_yolo_labels  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[2]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", type=Path, required=True)
    ap.add_argument("--data", type=Path, default=REPO_ROOT / "datasets" / "coke_can" / "splits" / "data.yaml")
    ap.add_argument("--images", type=Path, default=None,
                    help="改用這個資料夾的影像（要有平行的 labels/）；不給就用 data.yaml 的 test 分割")
    ap.add_argument("--conf", type=float, default=0.25, help="與 DetectorNode 的 min_confidence 相同")
    ap.add_argument("--iou", type=float, default=0.5)
    args = ap.parse_args()

    if not args.weights.is_file():
        print(f"找不到權重 {args.weights}", file=sys.stderr)
        return 1
    try:
        import cv2
        from ultralytics import YOLO
    except ImportError:
        print("需要 ultralytics 與 opencv-python：pip install ultralytics opencv-python", file=sys.stderr)
        return 1
    model = YOLO(str(args.weights))

    if args.images is None:
        test_list = args.data.parent / "test.txt"
        if not test_list.is_file():
            print(f"找不到 {test_list}；先執行 make_split.py", file=sys.stderr)
            return 1
        images = [Path(line) for line in test_list.read_text(encoding="utf-8").split() if line]
        metrics = model.val(data=str(args.data), split="test", conf=0.001, iou=0.7, verbose=False)
        print(f"mAP50（test）：{metrics.box.map50:.3f}")
    else:
        images = list_images(args.images)
    if not images:
        print("沒有測試影像", file=sys.stderr)
        return 1

    gt_total = matched = dis_images = dis_with_det = 0
    for img_path in images:
        img = cv2.imread(str(img_path))
        if img is None:
            print(f"讀不到 {img_path}", file=sys.stderr)
            return 1
        h, w = img.shape[:2]
        label = label_path_for(img_path)
        if not label.is_file():
            print(f"缺少標註 {label}", file=sys.stderr)
            return 1
        gt = read_yolo_labels(label, w, h)
        r = model.predict(img, conf=args.conf, verbose=False)[0]
        pred = [tuple(map(float, b)) for b in r.boxes.xyxy.cpu().numpy()]
        if is_distractor(img_path):
            dis_images += 1
            dis_with_det += bool(pred)
        gt_total += len(gt)
        matched += count_matches(gt, pred, args.iou)

    print(f"影像 {len(images)} 張，真值框 {gt_total} 個")
    if gt_total:
        print(f"召回率（conf ≥ {args.conf}、IoU ≥ {args.iou}）：{matched / gt_total:.3f}（{matched}/{gt_total}）")
    if dis_images:
        print(f"干擾物誤報率：{dis_with_det / dis_images:.3f}（{dis_with_det}/{dis_images}）")
    else:
        print("沒有干擾物影像：誤報率無法評估")
    return 0


if __name__ == "__main__":
    sys.exit(main())
