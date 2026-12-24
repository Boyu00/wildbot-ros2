"""V05：車上相機 → 存圖，給車上相機的測試集與場地干擾物用（D06：測試集用車上相機另外拍）。

訂閱壓縮影像（sensor_msgs/CompressedImage），JPEG 直接寫檔、不重新編碼。只需要 rclpy 與 sensor_msgs，
不需要 cv2、onnxruntime，所以可以在車上的 wildbot 容器裡跑。

兩種模式：
- 手動（--every-s 0，預設）：按 Enter 存最新一張，存到 <場次>/<子資料夾>/。子資料夾用 --tag 指定起始值，
  或先打字再按 Enter 切換（例如打 in）；之後直接按 Enter 就沿用上一次的子資料夾，不用每張重打。
  打 q 結束。擺好罐子、車停穩再按，畫面不會糊。
- 自動（--every-s 0.5）：每 0.5 s 存一張，--count 張後結束（0＝直到 Ctrl+C）。

檔名：<場次>_<子資料夾>_<序號>.jpg（序號接著資料夾裡已有的檔案，重跑不會蓋掉）。

在車上：wildbot-team 容器把車上的 repo（~/wildbot_team_e03）掛載成 /workspaces/src/wildbot_team，工具已經在容器裡。
照片直接存到主機的 datasets/（已被 .gitignore 排除）；用 -u 讓檔案屬於你的帳號而不是 root（用 -it 才收得到 Enter）：

    docker exec -u $(id -u):$(id -g) -it wildbot-team bash -c 'source /opt/ros/jazzy/setup.bash; python3 /workspaces/src/wildbot_team/tools/vision/capture_frames.py --out /workspaces/src/wildbot_team/datasets/v05 --session v05_1215 --tag in'

--out 是容器裡的路徑；只掛載 repo，所以存到容器的 /tmp 的話，容器重建照片就沒了。
"""
from __future__ import annotations

import argparse
import re
import sys
import threading
import time
from pathlib import Path

_SAFE = re.compile(r"[^0-9A-Za-z._-]+")


def safe_tag(text: str) -> str:
    """使用者打的子資料夾名稱 → 安全的資料夾名稱（只留英數、點、底線、減號）；空字串表示不分子資料夾。"""
    return _SAFE.sub("_", text.strip()).strip("._")


def next_index(folder: Path, prefix: str) -> int:
    """資料夾裡 <prefix><序號>.jpg 的下一個序號（從 0 開始；重跑接著編，不蓋掉舊檔）。"""
    pattern = re.compile(re.escape(prefix) + r"(\d+)\.jpg$")
    nums = [int(m.group(1)) for p in folder.glob("*.jpg") if (m := pattern.match(p.name))]
    return max(nums) + 1 if nums else 0


def image_suffix(fmt: str) -> str | None:
    """CompressedImage.format → 副檔名；不是 JPEG 或 PNG 時回傳 None（例如 compressedDepth）。"""
    f = fmt.lower()
    if "jpeg" in f or "jpg" in f:
        return ".jpg"
    if "png" in f and "compresseddepth" not in f:
        return ".png"
    return None


class FrameSaver:
    """把收到的壓縮影像存到 out/<session>/<tag>/；只依賴檔案系統，可單元測試。"""

    def __init__(self, out: Path, session: str) -> None:
        if not safe_tag(session) or safe_tag(session) != session:
            raise ValueError(f"場次名稱只能用英數、點、底線、減號：{session!r}")
        self.root = out / session
        self.session = session
        self.saved = 0

    def save(self, data: bytes, fmt: str, tag: str = "") -> Path:
        suffix = image_suffix(fmt)
        if suffix is None:
            raise ValueError(f"不是 JPEG／PNG 影像：{fmt!r}")
        tag = safe_tag(tag)
        folder = self.root / tag if tag else self.root
        folder.mkdir(parents=True, exist_ok=True)
        prefix = f"{self.session}_{tag}_" if tag else f"{self.session}_"
        path = folder / f"{prefix}{next_index(folder, prefix):06d}{suffix}"
        path.write_bytes(bytes(data))
        self.saved += 1
        return path


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, required=True, help="存圖的根資料夾（容器裡的路徑）")
    ap.add_argument("--session", required=True, help="場次名稱；干擾物以 distractor_ 開頭")
    ap.add_argument("--topic", default="/camera/color/image_raw/compressed")
    ap.add_argument("--every-s", type=float, default=0.0, help="自動存圖的間隔（0＝手動按 Enter）")
    ap.add_argument("--count", type=int, default=0, help="自動模式存幾張後結束（0＝直到 Ctrl+C）")
    ap.add_argument("--tag", default="", help="子資料夾；手動模式是起始值，之後打字可切換")
    args = ap.parse_args(argv)
    if args.every_s < 0 or args.count < 0:
        print("--every-s、--count 不能是負數", file=sys.stderr)
        return 1
    saver = FrameSaver(args.out, args.session)

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    rclpy.init()
    node = rclpy.create_node("capture_frames")
    lock = threading.Lock()
    state = {"msg": None, "received": 0, "t0": time.monotonic(), "last_save": 0.0}

    def on_image(msg: CompressedImage) -> None:
        with lock:
            state["msg"] = msg
            state["received"] += 1
        if args.every_s > 0 and time.monotonic() - state["last_save"] >= args.every_s:
            state["last_save"] = time.monotonic()
            print(saver.save(msg.data, msg.format, args.tag), flush=True)
            if args.count and saver.saved >= args.count:
                raise SystemExit(0)

    node.create_subscription(CompressedImage, args.topic, on_image, qos_profile_sensor_data)

    def manual() -> None:
        print("按 Enter 存一張；打子資料夾名稱再按 Enter 可切換（之後沿用）；q 結束。", flush=True)
        tag = args.tag
        for line in sys.stdin:
            text = line.strip()
            if text.lower() == "q":
                break
            if text:
                tag = text
            with lock:
                msg = state["msg"]
                rate = state["received"] / max(time.monotonic() - state["t0"], 1e-6)
            if msg is None:
                print(f"還沒收到 {args.topic}", flush=True)
                continue
            age = (node.get_clock().now() - rclpy.time.Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
            print(f"{saver.save(msg.data, msg.format, tag)}（收圖 {rate:.1f} Hz，這張 {age:.2f} s 前）", flush=True)
        rclpy.try_shutdown()

    if args.every_s == 0:
        threading.Thread(target=manual, daemon=True).start()
    print(f"訂閱 {args.topic}，存到 {saver.root}", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception:  # noqa: BLE001  手動模式按 q 後 context 關閉，spin 會丟例外
        if rclpy.ok():
            raise
    finally:
        print(f"共存 {saver.saved} 張 → {saver.root}", flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
