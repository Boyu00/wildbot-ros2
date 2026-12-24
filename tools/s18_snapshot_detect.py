"""S18：Unity 熊貓與門把各拍 10 張，確認 course_best.pt 仍偵測得到。

    # 1. 拍照（容器內，UnityBridgeNode 在跑）：每按一次 Enter 存一張目前的彩色影像
    python3 tools/s18_snapshot_detect.py capture --out shots/panda --count 10
    python3 tools/s18_snapshot_detect.py capture --out shots/door --count 10

    # 2. 偵測（不需要 ROS；需要 ultralytics 與 $WILDBOT_WEIGHTS_DIR/course_best.pt）
    python3 tools/s18_snapshot_detect.py detect shots/panda --labels purple_panda_figure black_bear
    python3 tools/s18_snapshot_detect.py detect shots/door --labels red_bar

detect 先核對權重的 SHA-256 與 detector_sim.yaml（weights/README.md）相同才載入（.pt 是 pickle）。
每張圖輸出偵測到的類別與最高信心值，並把畫好框的圖存到 <資料夾>/detected/，要打開看過。
min_confidence 與 detector_sim.yaml 相同（0.25）。照片與結果圖不進 git。
"""
import argparse
import csv
import hashlib
import os
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
SIM_CONFIG = REPO / "ros2" / "wildbot_team_ros" / "config" / "detector_sim.yaml"


def capture(args) -> int:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("s18_snapshot")
    latest = {}
    node.create_subscription(CompressedImage, args.topic, lambda m: latest.__setitem__("m", m),
                             qos_profile_sensor_data)
    try:
        saved = 0
        while saved < args.count:
            input(f"[{saved + 1}/{args.count}] 調好視角後按 Enter 拍照（Ctrl+C 結束）")
            latest.pop("m", None)
            for _ in range(200):            # 最多等 2 s 拿到按下 Enter 之後的新影像
                rclpy.spin_once(node, timeout_sec=0.01)
                if "m" in latest:
                    break
            if "m" not in latest:
                print(f"2 s 內沒有收到 {args.topic}，這張沒拍到")
                continue
            m = latest["m"]
            ext = "png" if "png" in m.format.lower() else "jpg"
            path = out / f"{out.name}_{saved + 1:02d}.{ext}"
            path.write_bytes(bytes(m.data))
            print(f"存檔 {path}（format={m.format}）")
            saved += 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


def _sim_config():
    import yaml
    return yaml.safe_load(SIM_CONFIG.read_text(encoding="utf-8"))["detector_node"]["ros__parameters"]


def detect(args) -> int:
    import cv2
    sys.path.insert(0, str(REPO))
    from common.detection import YoloDetector

    cfg = _sim_config()
    weights_dir = os.environ.get("WILDBOT_WEIGHTS_DIR")
    if not weights_dir:
        raise SystemExit("沒有設定 WILDBOT_WEIGHTS_DIR（放 course_best.pt 的資料夾）")
    weights = Path(weights_dir) / cfg["targets_weights"]
    if not weights.is_file():
        raise SystemExit(f"找不到 {weights}")
    digest = hashlib.sha256(weights.read_bytes()).hexdigest()
    if digest != cfg["targets_sha256"]:
        raise SystemExit(f"{weights.name} 的 SHA-256 {digest} 與 detector_sim.yaml 不同，不載入")
    min_conf = cfg["min_confidence"] if args.min_confidence is None else args.min_confidence
    # 不套 label_aliases：要看到模型實際輸出的類別。
    det = YoloDetector(str(weights), args.labels, min_conf)

    folder = Path(args.folder)
    images = sorted(p for p in folder.iterdir() if p.suffix.lower() in (".jpg", ".jpeg", ".png"))
    if not images:
        raise SystemExit(f"{folder} 沒有圖")
    out = folder / "detected"
    out.mkdir(exist_ok=True)
    hits = 0
    rows = []
    for p in images:
        img = cv2.imread(str(p))
        if img is None:
            print(f"{p.name}：讀不到，略過")
            continue
        found = det.detect(img)
        best = max(found, key=lambda d: d.confidence, default=None)
        hits += best is not None
        for d in found:
            x0, y0, x1, y1 = (int(round(v)) for v in d.box_xyxy)
            cv2.rectangle(img, (x0, y0), (x1, y1), (0, 255, 0), 2)
            cv2.putText(img, f"{d.label} {d.confidence:.2f}", (x0, max(12, y0 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        cv2.imwrite(str(out / p.name), img)
        txt = f"{best.label} {best.confidence:.2f}" if best else "沒有偵測到"
        print(f"{p.name}  {img.shape[1]}×{img.shape[0]}  {txt}  （共 {len(found)} 個框）")
        rows.append([p.name, img.shape[1], img.shape[0], best.label if best else "",
                     f"{best.confidence:.3f}" if best else "", len(found)])
    with open(out / "summary.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["image", "width", "height", "best_label", "best_confidence", "boxes"])
        w.writerows(rows)
    print(f"偵測到 {hits}/{len(rows)} 張（min_confidence {min_conf}、類別 {args.labels}）；"
          f"畫框的圖在 {out}，請打開看過")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture")
    c.add_argument("--out", required=True)
    c.add_argument("--count", type=int, default=10)
    c.add_argument("--topic", default="/camera/color/image_raw/compressed")
    d = sub.add_parser("detect")
    d.add_argument("folder")
    d.add_argument("--labels", nargs="+", required=True)
    d.add_argument("--min-confidence", type=float)
    args = ap.parse_args(argv)
    return capture(args) if args.cmd == "capture" else detect(args)


if __name__ == "__main__":
    sys.exit(main())
