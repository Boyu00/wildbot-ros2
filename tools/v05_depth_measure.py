"""V05 深度定位量測：收集 /team/detections_3d 一段時間，算中位數與誤差。只訂閱，不發布。

先啟動 detector_node 與 target_localizer_node（detector_field.yaml、target_localizer_field.yaml），車靜止、罐子放好，再在
wildbot-team 容器裡執行（每個點一次）：
    docker exec -it wildbot-team bash -c 'source /opt/ros/jazzy/setup.bash; python3 /workspaces/src/wildbot_team/tools/v05_depth_measure.py --point 1 --f 0.35 --l 0.0'

座標：base_link（x 前、y 左、z 上，m）。f、l 是「彩色鏡頭正下方地面點」到罐子中心的前方與左方距離（右邊 l 為負）。
預期罐子中心 = (CAM_X + f, CAM_Y + l)；CAM_Y 用彩色鏡頭的 0.010（驅動 TF，尺量彩色鏡頭偏左約 1 cm）。
另外也算 CAM_Y=0.020（E01 紀錄值）當對照，不用來判定。
誤差 (a)：輸出 xy 與罐子中心的平面距離。
誤差 (b)：定位點在罐子朝向相機的表面，所以把預期點沿「相機→中心」方向往相機拉 RADIUS（0.033 m）再算。
"""
import argparse
import math
import statistics
import sys
import time

CAM_X = 0.1025
CAM_Y_COLOR = 0.010     # 彩色鏡頭（驅動 TF；尺量約 1 cm）
CAM_Y_E01 = 0.020       # E01 紀錄值，只當對照
RADIUS = 0.033          # 罐子半徑
MIN_SAMPLES = 10


def expected(f, l, cam_y):
    cx, cy = CAM_X + f, cam_y + l
    dx, dy = cx - CAM_X, cy - cam_y
    n = math.hypot(dx, dy)
    sx, sy = cx - RADIUS * dx / n, cy - RADIUS * dy / n
    return (cx, cy), (sx, sy)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--point", type=int, required=True)
    ap.add_argument("--f", type=float, required=True, help="前方距離 m（鏡頭正下方地面點起算）")
    ap.add_argument("--l", type=float, required=True, help="左方距離 m（右邊為負）")
    ap.add_argument("--seconds", type=float, default=5.0)
    args = ap.parse_args()

    import rclpy
    from rclpy.qos import QoSProfile
    from vision_msgs.msg import Detection3DArray

    (cx, cy), _ = expected(args.f, args.l, CAM_Y_COLOR)
    xs, ys, zs = [], [], []
    n_msgs = n_empty = n_multi = 0

    rclpy.init()
    node = rclpy.create_node("v05_depth_measure")

    def on_msg(msg):
        nonlocal n_msgs, n_empty, n_multi
        n_msgs += 1
        if not msg.detections:
            n_empty += 1
            return
        if len(msg.detections) > 1:
            n_multi += 1
        best = min((d.bbox.center.position for d in msg.detections),
                   key=lambda p: math.hypot(p.x - cx, p.y - cy))   # 離預期位置最近的那個
        xs.append(best.x)
        ys.append(best.y)
        zs.append(best.z)

    node.create_subscription(Detection3DArray, "/team/detections_3d", on_msg, QoSProfile(depth=10))
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.try_shutdown()

    n = len(xs)
    print(f"[點 {args.point}] f={args.f} l={args.l}｜{args.seconds:.0f} s 收到 {n_msgs} 筆，空 {n_empty}，"
          f"多框 {n_multi}，有效樣本 {n}")
    if n < MIN_SAMPLES:
        print(f"[點 {args.point}] 樣本不足（{n} < {MIN_SAMPLES}），不計算；請調整罐子位置或光線後重量", file=sys.stderr)
        print(f"CSV,{args.point},{args.f},{args.l},,,,{n},,,,,樣本不足")
        return 1
    x, y, z = statistics.median(xs), statistics.median(ys), statistics.median(zs)
    spread = (statistics.pstdev(xs), statistics.pstdev(ys))
    out = []
    for name, cam_y in (("彩色鏡頭 0.010", CAM_Y_COLOR), ("E01 0.020", CAM_Y_E01)):
        (ecx, ecy), (esx, esy) = expected(args.f, args.l, cam_y)
        ea = math.hypot(x - ecx, y - ecy)
        eb = math.hypot(x - esx, y - esy)
        out.append((ea, eb))
        print(f"  預期基準 {name}：中心 ({ecx:.3f}, {ecy:.3f})；(a) 原始誤差 {ea*100:.1f} cm；"
              f"(b) 補償半徑後 {eb*100:.1f} cm；dx={x - esx:+.3f} dy={y - esy:+.3f}（相對補償後表面點）")
    print(f"  輸出 x={x:.3f} y={y:.3f} z={z:.3f}（標準差 x {spread[0]*100:.1f} cm、y {spread[1]*100:.1f} cm）")
    (ea, eb), (ea2, eb2) = out
    print(f"CSV,{args.point},{args.f},{args.l},{x:.4f},{y:.4f},{z:.4f},{n},{ea:.4f},{eb:.4f},{ea2:.4f},{eb2:.4f},")
    return 0


if __name__ == "__main__":
    sys.exit(main())
