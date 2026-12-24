"""V03 前置：依場次切 train／val／test，產生 Ultralytics 的 data.yaml。

    python tools/vision/make_split.py --test-session 1210_hall --test-session distractor_1210

- --test-session 指定的整個場次只當測試集（D06：測試集用另一個場次拍攝）；至少要有一個。
- 還有 UNREVIEWED 標記（prelabel.py 留的）或缺標註檔的場次會讓程式失敗：預標沒經人工修正不能訓練。
不需要 cv2 或 ultralytics。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from dataset_utils import is_distractor, label_path_for, split_by_session  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[2]
UNREVIEWED = "UNREVIEWED"


def check_labels(root: Path, splits: dict[str, list[Path]]) -> list[str]:
    problems = []
    sessions = {p.parent.name for imgs in splits.values() for p in imgs}
    for s in sorted(sessions):
        if (root / "labels" / s / UNREVIEWED).exists():
            problems.append(f"場次 {s} 的預標還沒人工修正（labels/{s}/{UNREVIEWED} 還在）")
    for imgs in splits.values():
        missing = [p for p in imgs if not label_path_for(p).exists()]
        if missing:
            problems.append(f"{len(missing)} 張影像沒有標註檔，例如 {missing[0]}")
    return problems


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=REPO_ROOT / "datasets" / "coke_can")
    ap.add_argument("--test-session", action="append", default=[], required=True)
    ap.add_argument("--val-fraction", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    images_root = args.root / "images"
    try:
        splits = split_by_session(images_root, args.test_session, args.val_fraction, args.seed)
    except (ValueError, FileNotFoundError) as e:
        print(e, file=sys.stderr)
        return 1
    problems = check_labels(args.root, splits)
    if problems:
        print("\n".join(problems), file=sys.stderr)
        return 1
    if not splits["train"] or not splits["test"]:
        print("train 或 test 是空的", file=sys.stderr)
        return 1

    out = args.root / "splits"
    out.mkdir(parents=True, exist_ok=True)
    for name, imgs in splits.items():
        (out / f"{name}.txt").write_text("".join(f"{p.resolve().as_posix()}\n" for p in imgs), encoding="utf-8")
    (out / "data.yaml").write_text(
        f"path: {out.resolve().as_posix()}\ntrain: train.txt\nval: val.txt\ntest: test.txt\n"
        "names:\n  0: coke_can\n", encoding="utf-8")
    for name, imgs in splits.items():
        n_dis = sum(is_distractor(p) for p in imgs)
        print(f"{name}: {len(imgs)} 張（干擾物 {n_dis}）")
    print("→", out / "data.yaml")
    return 0


if __name__ == "__main__":
    sys.exit(main())
