#!/usr/bin/env python3
"""開場前核對起點：收一幀 /scan，對地圖暴力比對，印出車在 map 的位姿，並和航點檔的 home 比較。

只讀，不動車。12/21 用同樣方法標 door_front（平均誤差 3.4 cm）。
    python3 tools/scan_match_pose.py                       # 預設 run6 地圖＋configs/waypoints_field.yaml
    python3 tools/scan_match_pose.py --map <map.yaml> --waypoints <路點檔>
雷射假設在 base_link 原點、朝前（frame lidar，靜態 TF 0,0,0.18 無旋轉）。
"""
from __future__ import annotations

import argparse
import math
import os

import numpy as np
import yaml
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def grab_scan():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node("scan_match_pose")
    box = []
    node.create_subscription(LaserScan, "/scan", box.append, qos_profile_sensor_data)
    while not box:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()
    return box[0]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default=os.path.join(ROOT, "ros2/wildbot_team_ros/maps/field_1220_run6.yaml"))
    ap.add_argument("--waypoints", default=os.path.join(ROOT, "configs/waypoints_field.yaml"))
    a = ap.parse_args()
    meta = yaml.safe_load(open(a.map))
    im = np.array(Image.open(os.path.join(os.path.dirname(a.map), meta["image"])))
    res, (ox, oy) = meta["resolution"], meta["origin"][:2]
    h, w = im.shape
    occ, free = im < 100, im > 250
    ys, xs = np.nonzero(occ)
    gy, gx = np.mgrid[0:h, 0:w]
    dt = np.full((h, w), np.inf)
    for k in range(0, len(xs), 200):  # 到最近牆格的距離（m）
        dt = np.minimum(dt, np.min(np.hypot(gx[..., None] - xs[k:k + 200], gy[..., None] - ys[k:k + 200]), axis=2))
    dt *= res
    s = grab_scan()
    r = np.array(s.ranges)
    ang = s.angle_min + s.angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.05) & (r < 6.0)
    ang, r = ang[ok], r[ok]
    fy, fx = np.nonzero(free)
    X, Y = ox + (fx + 0.5) * res, oy + (h - 1 - fy + 0.5) * res
    best = []
    for yaw in np.radians(np.arange(0, 360, 2)):
        px, py = r * np.cos(ang + yaw), r * np.sin(ang + yaw)
        cx = ((X[:, None] + px - ox) / res).astype(int)
        cy = h - 1 - ((Y[:, None] + py - oy) / res).astype(int)
        inside = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < h)
        d = np.where(inside, dt[np.clip(cy, 0, h - 1), np.clip(cx, 0, w - 1)], 1.0)
        score = np.minimum(d, 0.5).mean(axis=1)
        i = int(score.argmin())
        best.append((float(score[i]), float(X[i]), float(Y[i]), math.degrees(yaw)))
    best.sort()
    sc, x, y, yaw = best[0]
    yaw = (yaw + 180) % 360 - 180
    print(f"比對結果：x={x:.3f} y={y:.3f} yaw={yaw:.0f}°｜平均誤差 {sc * 100:.1f} cm（< 5 cm 才可信）")
    print("次佳：" + "；".join(f"({b[1]:.2f}, {b[2]:.2f}, {(b[3] + 180) % 360 - 180:.0f}°)" for b in best[1:4]))
    home = yaml.safe_load(open(a.waypoints)).get("home")
    if home:
        hx, hy, hyaw = home["x"], home["y"], home["yaw_deg"]
        dist = math.hypot(x - hx, y - hy)
        dyaw = (yaw - hyaw + 180) % 360 - 180
        print(f"航點檔 home=({hx}, {hy}, {hyaw}°)；差 {dist * 100:.0f} cm、{dyaw:+.0f}°"
              + ("（差太多：挪車或改 home）" if dist > 0.10 or abs(dyaw) > 8 else "（OK）"))


if __name__ == "__main__":
    main()
