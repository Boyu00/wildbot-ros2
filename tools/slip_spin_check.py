"""原地轉打滑實驗（A 探索實驗，未列入 tasks.csv）：角速度一檔一檔加上去，看實際轉速何時跟不上指令。

    python3 tools/slip_spin_check.py                  # 只檢查，不動車
    python3 tools/slip_spin_check.py --spin           # 每檔轉前要按 Enter（車旁要有人）
    python3 tools/slip_spin_check.py --spin --dir cw --levels 0.5,1.0

底盤沒有編碼器，/base_controller/odom 只是指令積分，看不出打滑。
實際轉速用 IMU 陀螺儀 z 軸（/imu/data）；每檔前後各拍一次雷射，ICP 比對出實際轉角
（以陀螺儀積分解開整圈），順便看車有沒有被甩離原地（位移）。
每檔：從靜止直接給目標角速度、維持 HOLD_S 秒、停車；穩態取指令後 STEADY_FROM_S 秒到停車。
比例 = 穩態陀螺儀平均 / 指令。比例明顯掉下去的那一檔就是跟不上的起點；
但沒有編碼器分不出「輪子打滑」和「馬達出力到頂」，要配合錄影看輪子。

需要 IMU 驅動在發 /imu/data（bringup.launch.py robot:=real nav2:=false mission:=false）。
"""
import argparse
import csv
import math
import signal
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan

LEVELS = [0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 3.98]   # rad/s；控制器上限 3.983（configs/safety.yaml）
MAX_W = 3.983
HOLD_S = 3.0
STEADY_FROM_S = 1.0    # 指令到 IMU 有反應約 0.31 s（E01），再留加速時間
ACC, DEC = 1.0, 3.0    # 上游 controllers.yaml 的角加速、減速限制（rad/s²），算控制器實際送出的角度
STALE_S = 0.5          # IMU 超過這麼久沒更新就停
MIN_CLEAR_M = 0.45     # 手臂伸出時爪尖約在中心前方 0.37 m（同 e07）；每檔轉前都檢查
STOP_CLEAR_M = 0.42    # 轉的時候任一筆掃描有 ≥3 點比這近就立刻停車


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def points(scans):
    """多筆掃描取每個角度的中位數，轉成 lidar frame 的點（同 e07）。"""
    n = min(len(s.ranges) for s in scans)
    r = np.array([s.ranges[:n] for s in scans], dtype=float)
    r[~np.isfinite(r) | (r < scans[0].range_min) | (r > 8.0)] = np.nan
    valid = np.sum(~np.isnan(r), axis=0) > len(scans) // 2
    med = np.nanmedian(r[:, valid], axis=0)
    ang = scans[0].angle_min + np.arange(n)[valid] * scans[0].angle_increment
    return np.c_[med * np.cos(ang), med * np.sin(ang)]


def _nearest(a, b):
    d = ((a[:, None, :] - b[None, :, :]) ** 2).sum(axis=2)
    j = d.argmin(axis=1)
    return j, np.sqrt(d[np.arange(len(a)), j])


def icp(before, after, guess):
    """回傳 (航向變化 rad, 位移 m, 殘差 m)：before ≈ R(yaw)·after + t。初值用陀螺儀角度附近 ±30°。"""
    best = None
    for init in wrap(guess) + np.radians(np.arange(-30, 31, 5)):
        yaw, t = init, np.zeros(2)
        for _ in range(30):
            c, s = math.cos(yaw), math.sin(yaw)
            moved = after @ np.array([[c, s], [-s, c]]) + t
            j, d = _nearest(moved, before)
            keep = d <= np.quantile(d, 0.7)
            p, q = after[keep], before[j[keep]]
            pc, qc = p - p.mean(axis=0), q - q.mean(axis=0)
            new = math.atan2((pc[:, 0] * qc[:, 1] - pc[:, 1] * qc[:, 0]).sum(), (pc * qc).sum())
            c, s = math.cos(new), math.sin(new)
            t = q.mean(axis=0) - p.mean(axis=0) @ np.array([[c, s], [-s, c]])
            done = abs(wrap(new - yaw)) < 1e-5
            yaw = new
            if done:
                break
        err = float(np.mean(np.sort(d)[: int(0.7 * len(d))]))
        if best is None or err < best[2]:
            best = (wrap(yaw), float(np.hypot(*t)), err)
    return best


class SlipCheck:
    def __init__(self):
        self.node = rclpy.create_node("slip_spin_check")
        self.scans, self.joints = [], {}
        self.near = 0                  # 最新一筆掃描在 STOP_CLEAR_M 內的點數
        self.gyro = []                 # (monotonic, wz)
        self.recording = False
        self.imu_stamp = 0.0
        n = self.node
        n.create_subscription(Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)
        n.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        n.create_subscription(JointState, "/joint_states",
                              lambda m: self.joints.update(zip(m.name, m.position)), qos_profile_sensor_data)
        self.cmd = n.create_publisher(TwistStamped, "/base_controller/cmd_vel", 10)
        self.cmd_log = []              # (monotonic, 指令)

    def on_scan(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        self.near = int(np.sum(np.isfinite(r) & (r > msg.range_min) & (r < STOP_CLEAR_M)))
        self.scans.append(msg)
        del self.scans[:-50]

    def on_imu(self, msg):
        now = time.monotonic()
        self.imu_stamp = now
        if self.recording:
            self.gyro.append((now, msg.angular_velocity.z))

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def send(self, wz):
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.angular.z = float(wz)
        self.cmd.publish(msg)
        if self.recording:
            self.cmd_log.append((time.monotonic(), float(wz)))

    def stop(self):
        for _ in range(10):
            self.send(0.0)
            rclpy.spin_once(self.node, timeout_sec=0.05)   # 停車時也收 IMU，時間才不會擠在一起

    def snapshot(self):
        self.spin_for(3.0)
        self.scans.clear()
        self.spin_for(1.5)
        return points(self.scans)

    def preflight(self):
        self.spin_for(5.0)
        others = self.node.count_publishers("/base_controller/cmd_vel") - 1
        imu_ok = time.monotonic() - self.imu_stamp < STALE_S
        if not self.scans or not imu_ok:
            print(f"缺資料：scan {len(self.scans)}、IMU {'有' if imu_ok else '沒有'}")
            return False
        pts = points(self.scans[-10:])
        dist = np.hypot(pts[:, 0], pts[:, 1])
        print(f"雷射最近距離 {dist.min():.2f} m（{len(pts)} 點，<{MIN_CLEAR_M} m 有 {(dist < MIN_CLEAR_M).sum()} 點）")
        print("手臂 " + "、".join(f"{k} {math.degrees(v):.0f}°" for k, v in sorted(self.joints.items())
                                 if k.startswith(("arm", "gripper"))))
        print(f"其他 cmd_vel 發布者 {others}")
        return others == 0 and (dist < MIN_CLEAR_M).sum() < 3

    def level(self, w, rows):
        """轉一檔，回傳 (是否正常結束, 結果字典)。"""
        before = self.snapshot()
        dist = np.hypot(before[:, 0], before[:, 1])
        close = int((dist < MIN_CLEAR_M).sum())
        if close >= 3:
            print(f"淨空不足：{MIN_CLEAR_M} m 內有 {close} 點（最近 {dist.min():.2f} m），不轉這一檔")
            return False, None
        self.gyro.clear()
        self.cmd_log.clear()
        self.recording = True
        start = time.monotonic()
        reason = "完成"
        try:
            while time.monotonic() - start < HOLD_S:
                if time.monotonic() - self.imu_stamp > STALE_S:
                    reason = "IMU 中斷"
                    break
                if self.near >= 3:
                    reason = f"雷射 {STOP_CLEAR_M} m 內有東西，緊急停車"
                    break
                self.send(w)
                rclpy.spin_once(self.node, timeout_sec=0.05)
        finally:
            hold = time.monotonic() - start
            self.stop()
        after = self.snapshot()         # 這段也在記錄陀螺儀，滑行算進總角度
        self.recording = False

        g = np.array(self.gyro) if self.gyro else np.zeros((0, 2))
        t = g[:, 0] - start
        gyro_total = float(np.sum(np.diff(g[:, 0]) * g[1:, 1])) if len(g) > 1 else 0.0
        steady = g[(t >= abs(w) / ACC + STEADY_FROM_S) & (t <= hold), 1]   # 斜坡加完再算穩態
        mean_w = float(steady.mean()) if len(steady) else float("nan")
        peak = float(g[np.argmax(np.abs(g[:, 1])), 1]) if len(g) else float("nan")
        hit = t[np.abs(g[:, 1]) >= 0.9 * abs(w)]
        rise = float(hit[0]) if len(hit) else float("nan")
        up = min(abs(w) / ACC, hold)
        cmd_total = math.copysign(ACC * up * up / 2 + ACC * up * (hold - up) + (ACC * up) ** 2 / (2 * DEC), w)
        yaw, shift, err = icp(before, after, gyro_total)
        true_total = gyro_total + wrap(yaw - gyro_total)
        res = dict(cmd=w, reason=reason, mean_w=mean_w, ratio=mean_w / w, std=float(steady.std()) if len(steady) else float("nan"),
                   peak=peak, rise=rise, cmd_deg=math.degrees(cmd_total), gyro_deg=math.degrees(gyro_total),
                   icp_deg=math.degrees(true_total), shift=shift, err=err)
        print(f"指令 {w:+.2f} rad/s｜穩態 {mean_w:+.2f}（±{res['std']:.2f}）比例 {res['ratio']:.2f}｜峰值 {peak:+.2f}"
              f"｜到 90% {rise:.2f} s｜總角度 控制器送出 {res['cmd_deg']:.0f}°、陀螺儀 {res['gyro_deg']:.0f}°、"
              f"雷射 {res['icp_deg']:.0f}°｜位移 {shift:.3f} m、殘差 {err:.3f} m｜{reason}")
        for (ts, wz) in self.gyro:
            rows.append(dict(cmd=w, t=round(ts - start, 4), gyro_z=wz))
        return reason == "完成", res


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--spin", action="store_true", help="真的轉（車旁要有人）")
    parser.add_argument("--dir", choices=["ccw", "cw", "both"], default="both")
    parser.add_argument("--levels", default=",".join(map(str, LEVELS)), help="rad/s，逗號分隔")
    parser.add_argument("--out", default=f"/tmp/slip_{time.strftime('%Y%m%d_%H%M%S')}.csv", help="陀螺儀原始資料 CSV")
    args = parser.parse_args()
    levels = [float(x) for x in args.levels.split(",")]
    if any(not 0 < x <= MAX_W for x in levels):
        print(f"角速度要在 0–{MAX_W} rad/s")
        return 1
    signs = {"ccw": [1], "cw": [-1], "both": [1, -1]}[args.dir]

    def interrupted(*_):
        raise KeyboardInterrupt

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    check = SlipCheck()
    rows, results = [], []
    try:
        ok = check.preflight()
        print("檢查通過" if ok else "檢查未通過，不動車")
        if not (ok and args.spin):
            return 0 if ok else 1
        for sign in signs:
            for w in levels:
                name = "逆時針" if sign > 0 else "順時針"
                ans = input(f"下一檔：{name} {w:.2f} rad/s，{HOLD_S:.0f} 秒。Enter 開始，q 結束：")
                if ans.strip().lower() == "q":
                    return 0
                done, res = check.level(sign * w, rows)
                if res:
                    results.append(res)
                if not done:
                    return 1
        return 0
    finally:
        check.stop()
        if rows:
            with open(args.out, "w", newline="") as f:
                wr = csv.DictWriter(f, fieldnames=["cmd", "t", "gyro_z"])
                wr.writeheader()
                wr.writerows(rows)
            print(f"原始資料：{args.out}")
        if results:
            print("cmd,mean_w,ratio,std,peak,rise_s,cmd_deg,gyro_deg,icp_deg,shift_m,icp_err_m,reason")
            for r in results:
                print(",".join(f"{r[k]:.3f}" if isinstance(r[k], float) else str(r[k])
                               for k in ["cmd", "mean_w", "ratio", "std", "peak", "rise", "cmd_deg", "gyro_deg",
                                         "icp_deg", "shift", "err", "reason"]))
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
