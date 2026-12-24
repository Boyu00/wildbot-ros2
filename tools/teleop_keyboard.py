"""備援建圖用鍵盤遙控：自動建圖（mapping.launch.py）失敗時，人開車讓 slam_toolbox 建圖。

    # 終端機 1（容器內）：機器人層 bringup.launch.py robot:=real 要先在跑，提供 /scan 與 odom→base_link
    ros2 launch wildbot_team_ros teleop_mapping.launch.py
    # 終端機 2（同一個容器）：
    python3 tools/teleop_keyboard.py

按鍵（鍵盤要在這個終端機視窗上；要持續移動就按住，放開約 0.6 s 後自動停車）：
    w／s 前進／後退　a／d 原地左轉／右轉　q／e 前進＋左彎／右彎　z／c 後退＋左彎／右彎
    空白或 x 立刻停車　r／f 加速／減速（同時調線速度與角速度）　Ctrl+C 結束（送零速）

安全（原則 III、決策 D14）：車旁要有人；速度上限不超過 velocity_smoother 的 0.30 m/s；
預設低速，第一次上車先用預設值；程式結束或例外都送零速。
建圖建議：慢慢開（≤ 0.2 m/s）、轉彎用 0.4 rad/s 以下，繞完整圈回起點讓 slam_toolbox 閉環。
不要與 Nav2、MissionNode 同時開（D05：同一時間只有一個來源送 /base_controller/cmd_vel）。
"""
import argparse
import os
import select
import sys
import termios
import time
import tty

CMD_VEL_TOPIC = "/base_controller/cmd_vel"
MAX_LINEAR_MPS = 0.30       # 與 nav2_params.yaml velocity_smoother 的 max_velocity 相同
MAX_ANGULAR_RADPS = 0.8     # 實車 2026-12-15 run 2 以 0.8–0.9 rad/s 轉時 SLAM 跳 0.26 m，建圖不要超過
DEFAULT_LINEAR_MPS = 0.15
DEFAULT_ANGULAR_RADPS = 0.4
SPEED_STEP = 1.2            # r／f 每按一次的倍率
HOLD_TIMEOUT_S = 0.6        # 超過這麼久沒收到按鍵就停（涵蓋按住時的鍵盤重複延遲）
RATE_HZ = 20.0
ACCEL_MPS2 = 0.5            # 速度變化斜率，避免突然起停讓 SLAM 與輪子打滑
ANG_ACCEL_RADPS2 = 1.5

# 鍵 → (線速度比例, 角速度比例)；乘上目前速度檔。x 向前、角度逆時針為正。
KEYS = {
    "w": (1.0, 0.0), "s": (-1.0, 0.0),
    "a": (0.0, 1.0), "d": (0.0, -1.0),
    "q": (1.0, 1.0), "e": (1.0, -1.0),
    "z": (-1.0, 1.0), "c": (-1.0, -1.0),
}
STOP_KEYS = (" ", "x")


def _approach(current: float, target: float, max_step: float) -> float:
    if target > current:
        return min(target, current + max_step)
    return max(target, current - max_step)


class Teleop:
    """按鍵 → 速度指令。不依賴 ROS 與終端機，方便單元測試。"""

    def __init__(self, linear: float = DEFAULT_LINEAR_MPS, angular: float = DEFAULT_ANGULAR_RADPS,
                 hold_timeout_s: float = HOLD_TIMEOUT_S) -> None:
        self.linear = min(linear, MAX_LINEAR_MPS)
        self.angular = min(angular, MAX_ANGULAR_RADPS)
        self.hold_timeout_s = hold_timeout_s
        self._dir = (0.0, 0.0)
        self._last_key_s = float("-inf")
        self._vx = 0.0
        self._wz = 0.0

    def key(self, ch: str, now_s: float) -> None:
        if ch in KEYS:
            self._dir = KEYS[ch]
            self._last_key_s = now_s
        elif ch in STOP_KEYS:
            self.stop()
        elif ch == "r":
            self.linear = min(self.linear * SPEED_STEP, MAX_LINEAR_MPS)
            self.angular = min(self.angular * SPEED_STEP, MAX_ANGULAR_RADPS)
        elif ch == "f":
            self.linear /= SPEED_STEP
            self.angular /= SPEED_STEP

    def stop(self) -> None:
        """立刻停（不經斜率）。"""
        self._dir = (0.0, 0.0)
        self._vx = self._wz = 0.0

    def step(self, now_s: float, dt_s: float) -> tuple[float, float]:
        """回傳這一個週期要送的 (vx, wz)。逾時沒按鍵時目標歸零，並以斜率減速。"""
        held = (now_s - self._last_key_s) <= self.hold_timeout_s
        dx, dw = self._dir if held else (0.0, 0.0)
        self._vx = _approach(self._vx, dx * self.linear, ACCEL_MPS2 * dt_s)
        self._wz = _approach(self._wz, dw * self.angular, ANG_ACCEL_RADPS2 * dt_s)
        return self._vx, self._wz


def read_key(fd: int, timeout_s: float) -> str:
    """最多等 timeout_s 秒讀一個鍵；沒有就回空字串。方向鍵（ESC [ A–D）對應成 w／s／d／a。"""
    if not select.select([fd], [], [], timeout_s)[0]:
        return ""
    ch = os.read(fd, 1).decode(errors="ignore")
    if ch == "\x1b" and select.select([fd], [], [], 0.01)[0]:
        seq = os.read(fd, 2).decode(errors="ignore")
        return {"[A": "w", "[B": "s", "[C": "d", "[D": "a"}.get(seq, "")
    return ch


def main() -> int:
    parser = argparse.ArgumentParser(description="備援建圖用鍵盤遙控")
    parser.add_argument("--linear", type=float, default=DEFAULT_LINEAR_MPS, help="起始線速度 m/s（上限 0.30）")
    parser.add_argument("--angular", type=float, default=DEFAULT_ANGULAR_RADPS, help="起始角速度 rad/s（上限 0.8）")
    args = parser.parse_args()
    if not sys.stdin.isatty():
        print("stdin 不是終端機，無法讀鍵盤；請在互動式終端機執行。", file=sys.stderr)
        return 2
    if args.linear <= 0 or args.angular <= 0:
        print("--linear、--angular 要大於 0。", file=sys.stderr)
        return 2

    import rclpy
    from geometry_msgs.msg import TwistStamped

    rclpy.init()
    node = rclpy.create_node("teleop_keyboard")
    pub = node.create_publisher(TwistStamped, CMD_VEL_TOPIC, 10)

    def send(vx: float, wz: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = vx
        msg.twist.angular.z = wz
        pub.publish(msg)

    teleop = Teleop(args.linear, args.angular)
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    keys_help = "按鍵" + __doc__.split("按鍵", 1)[1].split("安全", 1)[0]
    print(keys_help.rstrip().replace("\n", "\r\n"), end="\r\n")
    print(f"速度：{teleop.linear:.2f} m/s、{teleop.angular:.2f} rad/s", end="\r\n")
    last = time.monotonic()
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            ch = read_key(fd, 1.0 / RATE_HZ)
            if ch == "\x03":          # Ctrl+C（cbreak 不產生 SIGINT 時自行處理）
                break
            now = time.monotonic()
            teleop.key(ch, now)
            vx, wz = teleop.step(now, now - last)
            last = now
            send(vx, wz)
            if ch in ("r", "f"):
                print(f"速度：{teleop.linear:.2f} m/s、{teleop.angular:.2f} rad/s", end="\r\n")
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        try:
            for _ in range(5):        # 多送幾次零速，避免單一封包遺失
                send(0.0, 0.0)
                time.sleep(0.02)
        finally:
            node.destroy_node()
            rclpy.shutdown()
    print("已送零速並結束。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
