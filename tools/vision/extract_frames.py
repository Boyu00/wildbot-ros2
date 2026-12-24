"""V01：手機影片 → 抽幀，存到 datasets/coke_can/images/<場次>/。

一個場次一個資料夾的影片（例如同一天、同一個地點與光線）。干擾物（沒有罐子的畫面）的場次名稱以
distractor_ 開頭。測試集要另外一個場次（D06），抽幀時就分開放。

    python tools/vision/extract_frames.py --videos 手機影片/1209_lab --session 1209_lab --every-s 0.5
    python tools/vision/extract_frames.py --videos 手機影片/1209_bg --session distractor_1209 --every-s 1.0

需要：pip install opencv-python。清晰度用 Laplacian 變異數：每支影片丟掉最模糊的 --drop-blurriest
（預設 20%），另可用 --min-sharpness 設絕對下限。每支影片讀兩次：先算清晰度，再存檔。
拍攝時把手機壓低到 WildBot 相機的高度與俯角（E01 實測後填 docs/platform_notes.md）。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from dataset_utils import sharpness_cutoff

VIDEO_SUFFIXES = (".mp4", ".mov", ".avi", ".mkv")
REPO_ROOT = Path(__file__).resolve().parents[2]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--videos", type=Path, required=True, help="這個場次的影片資料夾或單一影片")
    ap.add_argument("--session", required=True, help="場次名稱；干擾物以 distractor_ 開頭")
    ap.add_argument("--out", type=Path, default=REPO_ROOT / "datasets" / "coke_can" / "images")
    ap.add_argument("--every-s", type=float, default=0.5, help="每隔幾秒取一幀")
    ap.add_argument("--max-side", type=int, default=1280, help="長邊縮到這個像素以內（0 = 不縮）")
    ap.add_argument("--drop-blurriest", type=float, default=0.2,
                    help="每支影片丟掉最模糊的比例（0 = 不丟；同一支影片裡比較）")
    ap.add_argument("--min-sharpness", type=float, default=0.0, help="Laplacian 變異數的絕對下限（0 = 不設）")
    args = ap.parse_args()

    try:
        import cv2
    except ImportError:
        print("需要 opencv-python：pip install opencv-python", file=sys.stderr)
        return 1
    if args.every_s <= 0:
        print("--every-s 必須大於 0", file=sys.stderr)
        return 1
    if not 0.0 <= args.drop_blurriest < 1.0:
        print("--drop-blurriest 必須在 [0, 1) 之間", file=sys.stderr)
        return 1
    videos = [args.videos] if args.videos.is_file() else sorted(
        p for p in args.videos.iterdir() if p.suffix.lower() in VIDEO_SUFFIXES)
    if not videos:
        print(f"{args.videos} 沒有影片（{', '.join(VIDEO_SUFFIXES)}）", file=sys.stderr)
        return 1
    out_dir = args.out / args.session
    out_dir.mkdir(parents=True, exist_ok=True)

    def sampled(video: Path):
        """依 --every-s 取樣的幀（已縮小），連同影片裡的幀號。"""
        cap = cv2.VideoCapture(str(video))
        if not cap.isOpened():
            raise OSError(f"打不開 {video}")
        step = max(1, round((cap.get(cv2.CAP_PROP_FPS) or 30.0) * args.every_s))
        idx = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            if idx % step == 0:
                if args.max_side and max(frame.shape[:2]) > args.max_side:
                    scale = args.max_side / max(frame.shape[:2])
                    frame = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                yield idx, frame
            idx += 1
        cap.release()

    def sharpness(frame) -> float:
        return float(cv2.Laplacian(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var())

    kept = blurry = 0
    try:
        for video in videos:
            scores = {idx: sharpness(frame) for idx, frame in sampled(video)}
            cutoff = sharpness_cutoff(list(scores.values()), args.drop_blurriest, args.min_sharpness)
            n_keep = 0
            for idx, frame in sampled(video):
                if scores.get(idx, 0.0) < cutoff:
                    blurry += 1
                    continue
                cv2.imwrite(str(out_dir / f"{args.session}_{video.stem}_{idx:06d}.jpg"), frame,
                            [cv2.IMWRITE_JPEG_QUALITY, 95])
                kept += 1
                n_keep += 1
            print(f"  {video.name}：取樣 {len(scores)} 幀，門檻 {cutoff:.1f}，存 {n_keep} 張")
    except OSError as error:
        print(error, file=sys.stderr)
        return 1
    print(f"{args.session}：{len(videos)} 支影片，存 {kept} 張，丟掉模糊 {blurry} 張 → {out_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
