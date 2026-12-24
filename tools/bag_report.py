"""一趟建圖 bag → 可討論的報告（N01；只讀 bag，不連 ROS 圖，車不會動）。

在 team 容器內執行（需要 rosbag2_py、numpy、matplotlib、cv2）：
    python3 tools/bag_report.py bags/mapping_real_20261216_101500 -o reports/run1 [--end-offset-m 0.07]

產出（-o 目錄）：
- summary.json   所有數字與事件清單（給 AI 與人直接讀、對照）。
- report.html    單檔：感測健康表、軌跡與地圖、SLAM 修正時間線、事件卡（附雷達／地圖／影像）、時間滑桿播放器。
- fig_*.png、event_*.png
事件編號（E1、E2…）在 summary.json 與 report.html 相同，討論時直接引用。
bag 缺的 topic 會在報告「缺資料」欄明講，不補假資料。
"""
from __future__ import annotations

import argparse
import base64
import collections
import html
import io
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bag_analysis as ba  # noqa: E402

GEOMETRY = {"front": 0.3475, "rear": 0.203, "left": 0.173, "right": 0.173}   # config/robot_geometry.yaml real
LAST_KEEP = ("/map", "/team/nav_map", "/global_costmap/costmap", "/global_costmap/depth_layer_raw", "/team/depth_memory")
TOPIC_NEED = {   # 缺了會影響哪一段分析
    "/scan": "雷達點、貼近障礙", "/tf": "SLAM 修正、位姿", "/tf_static": "雷達與相機外參",
    "/map": "最終地圖", "/cmd_vel": "卡住判斷（無則用 /base_controller/cmd_vel）",
    "/local_costmap/costmap": "事件卡的局部 costmap", "/camera/color/image_raw/compressed": "事件卡彩色",
    "/camera/depth/image_raw/compressedDepth": "事件卡深度", "/team/nav_map": "規劃用地圖（_nav）圖層",
    "/global_costmap/costmap": "膨脹與 lethal 圖層",
    "/local_costmap/depth_layer_raw": "深度層標記格（事件卡、地圖版本）", "/team/depth_memory": "深度記憶點（事件卡、地圖版本）", "/imu/data": "轉動量對照",
    "/plan": "事件卡與播放器的目標點、規劃路徑", "/collision_monitor_state": "碰撞防護事件", "/rosout": "警告與錯誤", "/behavior_tree_log": "行為樹失敗",
}


# ───────────────────────── 讀 bag ─────────────────────────
def _store(d, name, t, msg):
    """依訊息種類存進 d：格網（占據／costmap）、nav2 Costmap（深度層）、點雲（深度記憶）、影像。"""
    if hasattr(msg, "info") and hasattr(msg, "data") and hasattr(msg.info, "origin"):      # OccupancyGrid
        g = np.array(msg.data, np.int16).reshape(msg.info.height, msg.info.width)
        o = msg.info.origin
        d["grid:" + name].append((t, g, msg.info.resolution, o.position.x, o.position.y,
                                  ba.yaw_from_quat(o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w),
                                  msg.header.frame_id))
    elif hasattr(msg, "metadata"):                                                         # nav2_msgs/Costmap
        md = msg.metadata
        arr = np.array(msg.data, np.uint8).reshape(md.size_y, md.size_x)
        d["depthlayer:" + name].append((t, arr, md.resolution, md.origin.position.x, md.origin.position.y,
                                        msg.header.frame_id))
    elif hasattr(msg, "point_step"):                                                       # PointCloud2
        offs = {f.name: f.offset for f in msg.fields}
        n = msg.width * msg.height
        if n and {"x", "y"} <= set(offs):
            arr = np.ndarray((n,), dtype=np.dtype({"names": ["x", "y"], "formats": ["<f4", "<f4"],
                                                    "offsets": [offs["x"], offs["y"]], "itemsize": msg.point_step}),
                             buffer=bytes(msg.data))
            pts = np.column_stack([arr["x"], arr["y"]]).astype(float)
            pts = pts[np.isfinite(pts).all(axis=1)]
        else:
            pts = np.zeros((0, 2))
        d["cloud:" + name].append((t, pts, msg.header.frame_id))
    elif "color" in name:
        d["color"].append((t, bytes(msg.data)))
    elif "depth" in name:
        d["depth"].append((t, bytes(msg.data)))


def read_bag(path, sample_dt=0.5):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    storage = "mcap" if any(f.endswith(".mcap") for f in os.listdir(path)) else "sqlite3"
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    classes = {}
    for name, tp in types.items():
        try:
            classes[name] = get_message(tp)
        except Exception:
            classes[name] = None

    d = collections.defaultdict(list)
    d["types"] = types
    stamps = collections.defaultdict(list)
    last_sample = {}
    t0 = None
    tf = collections.defaultdict(list)   # (parent, child) → [(t, x, y, yaw)]
    tf_static = {}
    last_raw = {}
    sampled = {"/scan": 0.5, "/team/scan": 2.0, "/local_costmap/costmap": 1.0, "/global_costmap/costmap": 3.0,
               "/map": 4.0, "/camera/color/image_raw/compressed": sample_dt,
               "/camera/depth/image_raw/compressedDepth": sample_dt, "/team/nav_map": 4.0,
               "/local_costmap/depth_layer_raw": 0.5, "/team/depth_memory": 2.0}
    while reader.has_next():
        name, raw, tns = reader.read_next()
        cls = classes.get(name)
        if cls is None:
            continue
        if t0 is None:
            t0 = tns
        t = (tns - t0) * 1e-9
        stamps[name].append(t)
        need = name in sampled and t - last_sample.get(name, -1e9) >= sampled[name]
        always = name in ("/tf", "/tf_static", "/imu/data", "/cmd_vel", "/base_controller/cmd_vel", "/cmd_vel_nav",
                          "/odometry/filtered", "/base_controller/odom", "/collision_monitor_state",
                          "/behavior_tree_log", "/rosout", "/explore/status", "/plan")
        if name in LAST_KEEP:
            last_raw[name] = (t, raw)    # 取樣可能漏掉最後一版，各圖層都留最後一張
        if not (need or always or name == "/scan"):
            continue
        msg = deserialize_message(raw, cls)
        if name in ("/tf", "/tf_static"):
            for tr in msg.transforms:
                q = tr.transform.rotation
                row = (t, tr.transform.translation.x, tr.transform.translation.y,
                       ba.yaw_from_quat(q.x, q.y, q.z, q.w))
                key = (tr.header.frame_id.lstrip("/"), tr.child_frame_id.lstrip("/"))
                if name == "/tf":
                    tf[key].append(row)
                else:
                    tf_static[key] = row[1:]
        elif name == "/scan":
            if need:
                d["scan_samples"].append((t, msg))
                last_sample[name] = t
            d["scan_frame"] = msg.header.frame_id
        elif name == "/plan":
            if msg.poses:
                d["plan"].append((t, msg.header.frame_id,
                                  np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses], float)))
        elif name == "/imu/data":
            d["imu"].append((t, msg.angular_velocity.z, msg.linear_acceleration.x, msg.linear_acceleration.y))
        elif name in ("/odometry/filtered", "/base_controller/odom"):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            d["odom:" + name].append((t, p.x, p.y, ba.yaw_from_quat(q.x, q.y, q.z, q.w),
                                      msg.twist.twist.linear.x, msg.twist.twist.angular.z))
        elif name in ("/cmd_vel", "/base_controller/cmd_vel", "/cmd_vel_nav"):
            tw = msg.twist if hasattr(msg, "twist") else msg
            d["cmd:" + name].append((t, tw.linear.x, tw.angular.z))
        elif name == "/collision_monitor_state":
            d["collision"].append((t, int(msg.action_type), msg.polygon_name))
        elif name == "/behavior_tree_log":
            for ev in msg.event_log:
                if ev.current_status == "FAILURE":
                    d["bt_fail"].append((t, ev.node_name))
        elif name == "/rosout":
            if msg.level >= 30:
                d["rosout"].append((t, msg.level, msg.name, msg.msg))
        elif name == "/explore/status":
            d["explore_status"].append((t, str(getattr(msg, "data", msg))[:80]))
        elif name in sampled and need:
            last_sample[name] = t
            _store(d, name, t, msg)
    for name, (tl, raw) in last_raw.items():
        _store(d, name, tl, deserialize_message(raw, classes[name]))
    d["tf"] = tf
    d["tf_static"] = tf_static
    d["stamps"] = stamps
    d["duration"] = max((s[-1] for s in stamps.values() if s), default=0.0)
    return d


# ───────────────────────── 分析 ─────────────────────────
def to_series(rows):
    a = np.array(rows, float)
    return ba.PoseSeries(a[:, 0], a[:, 1], a[:, 2], a[:, 3])


def analyze(d, geometry, end_offset):
    s = {"missing": {}, "topics": {}, "warnings": []}
    for name, why in TOPIC_NEED.items():
        if not d["stamps"].get(name):
            s["missing"][name] = why
    for name, st in sorted(d["stamps"].items()):
        s["topics"][name] = ba.rate_stats(st)
    s["duration_s"] = d["duration"]

    tf = d["tf"]
    o2b = to_series(tf[("odom", "base_link")]) if ("odom", "base_link") in tf else None
    m2o = to_series(tf[("map", "odom")]) if ("map", "odom") in tf else None
    if o2b is None:
        for name in ("/odometry/filtered", "/base_controller/odom"):
            if d.get("odom:" + name):
                a = np.array(d["odom:" + name])
                o2b = ba.PoseSeries(a[:, 0], a[:, 1], a[:, 2], a[:, 3])
                s["warnings"].append(f"bag 沒有 odom→base_link 的 /tf，位姿改用 {name}")
                break
    if o2b is None:
        s["warnings"].append("bag 沒有 odom→base_link 的 /tf 也沒有里程 topic，位姿相關分析全部略過")
        return s, None, None
    if m2o is None:
        s["warnings"].append("bag 沒有 map→odom（SLAM 沒發布或沒錄到），軌跡改用 odom 座標，無法評估 SLAM 修正")
    # 兩個發布者打架：同一對 frame 的樣本間隔異常短且位姿反覆跳
    t_o = o2b.t
    if len(t_o) > 20 and (np.diff(t_o) < 0.002).mean() > 0.3:
        s["warnings"].append("odom→base_link 疑似有兩個發布者（EKF 與底盤）同時發布，位姿可能來回跳")
    # 軌跡（map 座標）
    tt = np.arange(o2b.t[0], o2b.t[-1], 0.2)
    traj = np.array([ba.pose_in_map(t, m2o, o2b) for t in tt])
    s["path_length_m"] = float(np.hypot(np.diff(traj[:, 0]), np.diff(traj[:, 1])).sum())
    s["frame"] = "map" if m2o is not None else "odom"
    start, end = traj[0], traj[-1]
    s["start_end"] = {"start": list(map(float, start)), "end": list(map(float, end)),
                      "slam_return_error_m": float(math.hypot(*(end[:2] - start[:2]))),
                      "slam_return_yaw_deg": float(math.degrees(abs(ba.wrap(end[2] - start[2])))),
                      "measured_end_offset_m": end_offset}
    # 輪式里程 vs EKF：回到起點應該是 0
    for name in ("/base_controller/odom", "/odometry/filtered"):
        rows = d.get("odom:" + name)
        if rows:
            a = np.array(rows)
            s.setdefault("odom_return", {})[name] = {
                "end_minus_start_m": float(math.hypot(a[-1, 1] - a[0, 1], a[-1, 2] - a[0, 2])),
                "yaw_deg": float(math.degrees(abs(ba.wrap(a[-1, 3] - a[0, 3]))))}
    # SLAM 修正
    events = []
    if m2o is not None:
        s["slam_total_shift_m"] = float(np.hypot(m2o.x - m2o.x[0], m2o.y - m2o.y[0]).max())
        imu = np.array(d["imu"]) if d["imu"] else None
        for t, dd, rr in ba.find_jumps(m2o, o2b):
            w = None
            if imu is not None:
                w = float(np.interp(t, imu[:, 0], np.abs(imu[:, 1])))
            events.append(ba.Event("slam_jump", t, t, 3 if dd > 0.2 else 2,
                                   f"SLAM 修正把車在 map 挪了 {dd:.2f} m／轉 {math.degrees(rr):.1f}°"
                                   + (f"，當時 |ω|={w:.2f} rad/s" if w is not None else ""),
                                   {"shift_m": dd, "rot_deg": math.degrees(rr), "abs_gyro": w}))
    # 卡住
    cmd = d.get("cmd:/cmd_vel") or d.get("cmd:/base_controller/cmd_vel")
    pose_for_stall = ba.PoseSeries(tt, traj[:, 0], traj[:, 1], traj[:, 2])
    if cmd:
        c = np.array(cmd)
        for a, b, mv, tn in ba.find_stalls(c[:, 0], np.abs(c[:, 1]), np.abs(c[:, 2]), pose_for_stall):
            events.append(ba.Event("stall", a, b, 3 if b - a > 8 else 2,
                                   f"有速度指令但 {b - a:.0f} s 內只移動 {mv * 100:.1f} cm／轉 {math.degrees(tn):.1f}°",
                                   {"dur_s": b - a, "moved_m": mv}))
    else:
        s["warnings"].append("bag 沒有 /cmd_vel，卡住偵測略過")
    # 貼近障礙（雷達點到車體外框）
    static = d["tf_static"].get(("base_link", d.get("scan_frame", "")))
    laser_in_base = static if static else (0.0, 0.0, 0.0)
    if not static:
        s["warnings"].append(f"tf_static 沒有 base_link→{d.get('scan_frame')}，貼近障礙以雷射座標＝base_link 計算")
    near = []
    for t, msg in d["scan_samples"]:
        pts = ba.scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
        if len(pts):
            pb = ba.transform_points(pts, laser_in_base)
            dist = ba.footprint_distance(pb, **geometry)
            near.append((t, float(dist.min())))
    if near:
        n = np.array(near)
        s["nearest_to_body_m"] = {"min": float(n[:, 1].min()), "at_s": float(n[n[:, 1].argmin(), 0])}
        for a, b in ba.intervals(n[:, 0], n[:, 1] < 0.06, 0.0):
            events.append(ba.Event("close_call", a, b, 2 if n[(n[:, 0] >= a) & (n[:, 0] <= b), 1].min() > 0.02 else 3,
                                   f"雷達點離車體外框 {n[(n[:, 0] >= a) & (n[:, 0] <= b), 1].min() * 100:.1f} cm",
                                   {"min_m": float(n[(n[:, 0] >= a) & (n[:, 0] <= b), 1].min())}))
        d["near_series"] = n
    # 碰撞防護
    if d["collision"]:
        c = np.array([(t, a) for t, a, _ in d["collision"]], float)
        for a, b in ba.intervals(c[:, 0], c[:, 1] > 0, 0.0):
            names = sorted({p for t, ac, p in d["collision"] if a <= t <= b and ac > 0})
            real, why = ba.classify_collision(names)
            events.append(ba.Event("collision_monitor", a, b, 3 if real else 1, f"碰撞防護介入 {b - a:.1f} s：{why}",
                                   {"real": real}))
    # 感測空窗
    for name in ("/scan", "/imu/data", "/camera/depth/image_raw/compressedDepth", "/tf"):
        for t, gap in s["topics"].get(name, {}).get("gaps", []):
            if gap > 0.5:
                events.append(ba.Event("sensor_gap", t - gap, t, 3 if gap > 2 else 2, f"{name} 空窗 {gap:.2f} s", {"topic": name}))
    # 行為樹失敗、rosout
    bt = collections.Counter(n for _, n in d["bt_fail"])
    s["bt_failures"] = dict(bt.most_common(10))
    ro = collections.Counter((lvl, name, m[:100]) for _, lvl, name, m in d["rosout"])
    s["rosout_top"] = [{"level": "ERROR" if k[0] >= 40 else "WARN", "node": k[1], "msg": k[2], "count": v}
                       for k, v in ro.most_common(12)]
    # 地圖牆向
    grids = d.get("grid:/map")
    if grids:
        wa = ba.dominant_wall_angle(grids[-1][1])
        if wa:
            sy = math.degrees(start[2])
            s["map_walls"] = {"wall_angle_deg": wa[0], "consistency_R": wa[1], "start_heading_deg_in_map": sy,
                              "start_heading_vs_wall_deg": ((sy - wa[0] + 45) % 90) - 45}
        s["map_cells"] = {"w": int(grids[-1][1].shape[1]), "h": int(grids[-1][1].shape[0]),
                          "res": grids[-1][2], "occupied": int((grids[-1][1] >= 65).sum())}
    events.sort(key=lambda e: (e.t0, -e.severity))
    for i, e in enumerate(events, 1):
        e.data["id"] = f"E{i}"
    s["events"] = [{"id": e.data["id"], "kind": e.kind, "t0": e.t0, "t1": e.t1, "severity": e.severity,
                    "text": e.text, **{k: v for k, v in e.data.items() if k != "id"}} for e in events]
    s["event_counts"] = dict(collections.Counter(e.kind for e in events))
    return s, (m2o, o2b), (events, traj, tt)


# ───────────────────────── 繪圖 ─────────────────────────
def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = ["Droid Sans Fallback", "Noto Sans CJK TC", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    return plt


def png64(fig, dpi=70):
    buf = io.BytesIO()
    fig.savefig(buf, format="png", dpi=dpi, bbox_inches="tight")
    return base64.b64encode(buf.getvalue()).decode()


def _grid_transform(ax, g, m2o, t):
    """格網的 frame 是 odom（local costmap）時，回傳 odom→map 的繪圖轉換；map 座標的格網回 None。
    沒有這一步，local costmap 會被畫在 odom 座標，與 map 座標的雷達牆差 map→odom 的平移與旋轉。"""
    if g[6] == "odom" and m2o is not None and len(m2o):
        from matplotlib.transforms import Affine2D
        x, y, th = m2o.at(t)
        return Affine2D().rotate(th).translate(x, y) + ax.transData
    return None


def draw_grid(ax, g, alpha=1.0, cmap="Greys", vmin=0, vmax=100, m2o=None, t=None):
    _, arr, res, ox, oy, _, _ = g
    a = np.ma.masked_where(arr < 0, arr)
    im = ax.imshow(a, origin="lower", extent=[ox, ox + arr.shape[1] * res, oy, oy + arr.shape[0] * res],
                   cmap=cmap, vmin=vmin, vmax=vmax, alpha=alpha, interpolation="nearest")
    tr = _grid_transform(ax, g, m2o, t)
    if tr is not None:
        im.set_transform(tr)


def costmap_rgba(arr):
    """costmap 值 → RGBA：100（lethal）暗紅、99（inscribed，車身中心到這裡就會被擋）紅、
    1–98 衰減區依值由淡到稍深的粉紅（只是讓規劃器離牆遠一點，不會擋車）；0 與未知透明。"""
    a = np.asarray(arr)
    out = np.zeros(a.shape + (4,), float)
    dec = (a >= 1) & (a <= 98)
    v = np.where(dec, a, 0) / 98.0
    out[dec] = np.stack([np.ones_like(v), 0.55 - 0.25 * v, 0.55 - 0.25 * v, 0.10 + 0.30 * v], -1)[dec]
    out[a == 99] = (0.86, 0.08, 0.08, 0.85)
    out[a == 100] = (0.45, 0.0, 0.0, 0.95)
    return out


def draw_costmap(ax, g, m2o=None, t=None):
    _, arr, res, ox, oy, _, _ = g
    im = ax.imshow(costmap_rgba(arr), origin="lower",
                   extent=[ox, ox + arr.shape[1] * res, oy, oy + arr.shape[0] * res], interpolation="nearest", zorder=1)
    tr = _grid_transform(ax, g, m2o, t)
    if tr is not None:
        im.set_transform(tr)


def nearest(items, t):
    if not items:
        return None
    return min(items, key=lambda it: abs(it[0] - t))


def at_or_before(items, t):
    best = None
    for it in items:
        if it[0] <= t:
            best = it
    return best or (items[0] if items else None)


def depth_overlay(ax, d, t, m2o, layer_topic="/local_costmap/depth_layer_raw", cell_size=14, memory=True):
    """疊上深度實際標到的東西：深度層標記格（洋紅方塊，nav2 Costmap，odom 座標轉 map）與深度記憶點（橙點）。"""
    layer = nearest(d.get("depthlayer:" + layer_topic, []), t)
    if layer is not None:
        _, arr, res, ox, oy, frame = layer
        ys, xs = np.nonzero((arr > 0) & (arr < 255))      # 255＝未知（NO_INFORMATION），不是障礙
        if len(xs):
            pts = np.column_stack([ox + (xs + 0.5) * res, oy + (ys + 0.5) * res])
            if frame == "odom" and m2o is not None and len(m2o):
                pts = ba.transform_points(pts, m2o.at(t))
            ax.scatter(pts[:, 0], pts[:, 1], marker="s", s=cell_size, color="magenta", alpha=0.85, linewidths=0, zorder=4)
    if memory:
        mem = at_or_before(d.get("cloud:/team/depth_memory", []), t)
        if mem is not None and len(mem[1]):
            ax.plot(mem[1][:, 0], mem[1][:, 1], ".", ms=3, color="darkorange", zorder=3)


PLAN_MAX_AGE_S = 8.0   # 規劃路徑超過這麼久沒更新就不畫（planner 已停、目標已結束的可能性高）


def plan_at(d, t, m2o, max_age=PLAN_MAX_AGE_S):
    """t 之前最新的 /plan：回傳 (路徑 N×2（map 座標）, 目標點, 距上次更新秒數)；沒有或太舊回 None。
    bag 沒錄目標 topic，目標點用規劃路徑最後一點（planner 可能把它挪到最近的可走格）。"""
    it = None
    for x in d.get("plan", []):
        if x[0] <= t:
            it = x
    if it is None or t - it[0] > max_age or len(it[2]) == 0:
        return None
    pts = it[2]
    if it[1] == "odom" and m2o is not None and len(m2o):
        pts = ba.transform_points(pts, m2o.at(it[0]))
    return pts, pts[-1], t - it[0]


def draw_plan(ax, d, t, m2o, pose=None, lw=1.6):
    """畫規劃路徑（青色虛線）與目標點（金色星）；回傳說明文字（給標題用）。"""
    r = plan_at(d, t, m2o)
    if r is None:
        return "目標：此刻沒有規劃路徑"
    pts, goal, age = r
    ax.plot(pts[:, 0], pts[:, 1], "--", color="tab:cyan", lw=lw, zorder=6)
    ax.plot(goal[0], goal[1], marker="*", ms=13, color="gold", mec="black", mew=0.8, zorder=7, ls="none")
    txt = f"目標 ({goal[0]:.2f},{goal[1]:.2f})"
    if pose is not None:
        txt += f" 距車 {math.hypot(goal[0] - pose[0], goal[1] - pose[1]):.2f} m"
    return txt + f"　路徑 {age:.1f} s 前更新"


def draw_robot(ax, pose, geometry, color="tab:red", circle=False):
    x, y, th = pose
    if circle:   # 車寬一半（內切半徑）：costmap 值 ≥ 99 的格子與此圈相交，車身就會被擋
        from matplotlib.patches import Circle
        ax.add_patch(Circle((x, y), min(geometry["left"], geometry["right"]), fill=False, ls="--", ec="black", lw=1.0, zorder=8))
    f, r, l, rr = geometry["front"], geometry["rear"], geometry["left"], geometry["right"]
    box = np.array([[f, l], [f, -rr], [-r, -rr], [-r, l], [f, l]])
    p = ba.transform_points(box, pose)
    ax.plot(p[:, 0], p[:, 1], color=color, lw=1.5)
    ax.annotate("", xy=(x + 0.3 * math.cos(th), y + 0.3 * math.sin(th)), xytext=(x, y),
                arrowprops=dict(arrowstyle="->", color=color))


def scan_map_pts(d, t, m2o, o2b, laser_in_base):
    it = at_or_before(d["scan_samples"], t) if d["scan_samples"] else None
    if it is None:
        return None, None
    ts, msg = it
    pts = ba.scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
    # 用收到時間查位姿：本 bag 雷達的 header.stamp 比收到時間早約 0.1 s，而 odom 轉速與雷達轉速
    # 要往後對約 0.11 s 才最吻合（N01 2026-12-18），收到時間比 header.stamp 更接近雷達實際量測時刻
    pose = ba.pose_in_map(ts, m2o, o2b)
    return ba.transform_points(ba.transform_points(pts, laser_in_base), pose), ts


def decode_jpeg(b):
    import cv2
    return cv2.imdecode(np.frombuffer(b, np.uint8), cv2.IMREAD_COLOR)


def _small(img, width=320):
    import cv2
    h, w = img.shape[:2]
    return cv2.resize(img, (width, int(h * width / w))) if w > width else img


def decode_depth(b):
    import cv2
    i = b.find(b"\x89PNG")
    if i < 0:
        return None
    return cv2.imdecode(np.frombuffer(b[i:], np.uint8), cv2.IMREAD_UNCHANGED)


def event_card(plt, d, e, m2o, o2b, traj, tt, geometry, laser_in_base):
    tm = (e.t0 + e.t1) / 2 if e.t1 - e.t0 < 6 else e.t0 + 3
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.2), gridspec_kw={"width_ratios": [1.3, 1, 1]})
    ax = axs[0]
    pose = ba.pose_in_map(tm, m2o, o2b)
    cm = nearest(d.get("grid:/local_costmap/costmap", []), tm)
    gm = d.get("grid:/map")
    if gm:
        draw_grid(ax, nearest(gm, tm), 0.5)
    if cm is not None:
        draw_costmap(ax, cm, m2o, tm)
    depth_overlay(ax, d, tm, m2o)
    sel = (tt >= e.t0 - 15) & (tt <= e.t1 + 3)
    ax.plot(traj[sel, 0], traj[sel, 1], "-", color="tab:blue", lw=1.2)
    pts, ts = scan_map_pts(d, tm, m2o, o2b, laser_in_base)
    if pts is not None:
        ax.plot(pts[:, 0], pts[:, 1], ".", ms=3, color="tab:green", zorder=5)
    draw_robot(ax, pose, geometry, circle=True)
    plan_txt = draw_plan(ax, d, tm, m2o, pose)
    lo = np.array([pose[0] - 1.6, pose[1] - 1.6])
    hi = np.array([pose[0] + 1.6, pose[1] + 1.6])
    pl = plan_at(d, tm, m2o)
    if pl is not None and np.hypot(*(pl[1] - pose[:2])) <= 4.0:    # 目標在 4 m 內就把視窗放大到包住它
        lo = np.minimum(lo, pl[1] - 0.25)
        hi = np.maximum(hi, pl[1] + 0.25)
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_aspect("equal")
    ax.set_title(f"{e.data['id']} {e.kind}  t={e.t0:.1f}–{e.t1:.1f}s\n灰＝地圖 深紅＝costmap 99–100（車身會被擋） 淡紅＝膨脹衰減（只影響規劃） 虛線圈＝車寬一半 0.173 m\n洋紅＝深度層標記格 橙＝深度記憶 綠＝雷達 藍＝軌跡 青虛線＝規劃路徑 ★＝目標\n{plan_txt}", fontsize=7)
    for k, key, dec in ((1, "color", decode_jpeg), (2, "depth", decode_depth)):
        a = axs[k]
        it = nearest(d.get(key, []), tm)
        a.axis("off")
        if it is None:
            a.text(0.5, 0.5, f"bag 沒有{('彩色' if key == 'color' else '深度')}影像", ha="center")
            continue
        img = dec(it[1])
        if img is None:
            a.text(0.5, 0.5, "解碼失敗", ha="center")
            continue
        if key == "color":
            a.imshow(img[:, :, ::-1])
        else:
            a.imshow(np.where(img > 0, img, np.nan) * 1e-3, cmap="viridis", vmin=0.2, vmax=3.0)
        a.set_title(f"{key} (t={it[0]:.1f}s)", fontsize=9)
    out = png64(fig, 75)
    plt.close(fig)
    return out


def build_player(plt, d, m2o, o2b, traj, tt, geometry, laser_in_base, events, max_frames=240):
    dur = d["duration"]
    step = max(1.0, dur / max_frames)
    times = np.arange(0, dur, step)
    gm = d.get("grid:/map", [])
    ext = [traj[:, 0].min() - 1.5, traj[:, 0].max() + 1.5, traj[:, 1].min() - 1.5, traj[:, 1].max() + 1.5]
    fig, (ax, axc) = plt.subplots(1, 2, figsize=(9.5, 4.4), gridspec_kw={"width_ratios": [1, 1]})
    colors = d.get("color", [])
    frames = []
    for t in times:
        ax.clear()
        axc.clear()
        axc.axis("off")
        it = at_or_before(colors, t) if colors else None
        if it is None:
            axc.text(0.5, 0.5, "bag 沒有彩色影像", ha="center", transform=axc.transAxes)
        else:
            img = decode_jpeg(it[1])
            if img is None:
                axc.text(0.5, 0.5, "彩色解碼失敗", ha="center", transform=axc.transAxes)
            else:
                axc.imshow(_small(img)[:, :, ::-1])
                axc.set_title(f"彩色（取樣 t={it[0]:.1f}s）", fontsize=9)
        g = at_or_before(gm, t) if gm else None
        if g is not None and g[0] <= t + 4:
            draw_grid(ax, g, 0.6)
        cm = at_or_before(d.get("grid:/local_costmap/costmap", []), t)
        if cm is not None and cm[0] <= t:
            draw_costmap(ax, cm, m2o, t)
        depth_overlay(ax, d, t, m2o, cell_size=5)
        sel = tt <= t
        ax.plot(traj[sel, 0], traj[sel, 1], "-", color="tab:blue", lw=1)
        pts, _ = scan_map_pts(d, t, m2o, o2b, laser_in_base)
        if pts is not None:
            ax.plot(pts[:, 0], pts[:, 1], ".", ms=2, color="tab:green", zorder=5)
        prob = ba.pose_in_map(t, m2o, o2b)
        draw_robot(ax, prob, geometry, circle=True)
        plan_txt = draw_plan(ax, d, t, m2o, prob, lw=1.2)
        active = [e.data["id"] for e in events if e.t0 - 1 <= t <= e.t1 + 1]
        ax.set_xlim(ext[0], ext[1])
        ax.set_ylim(ext[2], ext[3])
        ax.set_aspect("equal")
        ax.set_title(f"t={t:.0f}s  " + " ".join(active) + f"\n{plan_txt}", fontsize=8)
        frames.append(png64(fig, 55))
    plt.close(fig)
    return list(map(float, times)), frames


def map_versions_fig(plt, d, traj, tt, s, m2o=None):
    """同一條軌跡疊在六種圖層上：雷達 /map、規劃用 _nav、膨脹、lethal／inscribed、深度實際標到的、深度新增的障礙。

    costmap 發布值：0 空、1–98 膨脹、99 內切（inscribed）、100 lethal、-1 未知。
    """
    laser = d.get("grid:/map")
    nav = d.get("grid:/team/nav_map")
    cost = d.get("grid:/global_costmap/costmap")
    fig, axs = plt.subplots(2, 3, figsize=(18, 12))
    titles = ["雷達地圖 /map（slam_toolbox）", "規劃用地圖 _nav（/team/nav_map，含深度記憶）",
              "膨脹：global costmap 1–98（99、100 另色）", "lethal(100，黑) 與 inscribed(99，紅)：global costmap",
              "深度實際標到的：深度記憶（橙）、global（藍方塊）與最後一次 local（洋紅方塊）深度層", "深度新增的障礙：_nav 有、雷達 /map 沒有（紅）"]
    for k, (ax, title) in enumerate(zip(axs.flat, titles)):
        g = (laser, nav, cost, cost, laser, nav)[k]
        if not g:
            ax.text(0.5, 0.5, "bag 沒有這個圖層", ha="center", transform=ax.transAxes)
        else:
            gg = g[-1]
            _, arr, res, ox, oy, _, _ = gg
            ext = [ox, ox + arr.shape[1] * res, oy, oy + arr.shape[0] * res]
            if k == 2:
                ax.imshow(np.ma.masked_where((arr < 1) | (arr > 98), arr), origin="lower", extent=ext, cmap="YlOrRd",
                          vmin=1, vmax=98, interpolation="nearest")
                ax.imshow(np.ma.masked_where(arr < 99, arr), origin="lower", extent=ext, cmap="Greys", vmin=0, vmax=100,
                          interpolation="nearest")
            elif k == 3:
                ax.imshow(np.ma.masked_where(arr != 99, arr), origin="lower", extent=ext, cmap="Reds", vmin=0, vmax=100,
                          interpolation="nearest")
                ax.imshow(np.ma.masked_where(arr != 100, arr), origin="lower", extent=ext, cmap="Greys", vmin=0, vmax=100,
                          interpolation="nearest")
            elif k == 4:
                draw_grid(ax, gg, 0.35)
                tl = d["duration"]
                glayer = d.get("depthlayer:/global_costmap/depth_layer_raw")
                if glayer:
                    _, garr, gres, gox, goy, gframe = glayer[-1]
                    ys, xs = np.nonzero((garr > 0) & (garr < 255))
                    gp = np.column_stack([gox + (xs + 0.5) * gres, goy + (ys + 0.5) * gres])
                    if gframe == "odom" and m2o is not None and len(m2o):
                        gp = ba.transform_points(gp, m2o.at(tl))
                    ax.scatter(gp[:, 0], gp[:, 1], marker="s", s=12, color="tab:blue", alpha=0.6, linewidths=0)
                depth_overlay(ax, d, tl, m2o, cell_size=16)
            elif k == 5 and laser:
                lg = laser[-1][1]
                if lg.shape == arr.shape:
                    ax.imshow(np.ma.masked_where(lg < 65, lg), origin="lower", extent=ext, cmap="Greys", vmin=0, vmax=100,
                              interpolation="nearest")
                    extra = (arr >= 65) & (lg < 65)
                    ax.imshow(np.ma.masked_where(~extra, extra.astype(float)), origin="lower", extent=ext, cmap="autumn",
                              vmin=0, vmax=1, interpolation="nearest")
                    title += f"（{int(extra.sum())} 格）"
                else:
                    ax.text(0.5, 0.5, "兩張圖尺寸不同，略過", ha="center", transform=ax.transAxes)
            else:
                draw_grid(ax, gg, 0.8)
            title += f"\n（t={gg[0]:.0f}s 的最後一版）"
        ax.plot(traj[:, 0], traj[:, 1], "-", color="tab:blue", lw=1.2)
        ax.plot(*traj[0, :2], "go", ms=8)
        ax.plot(*traj[-1, :2], "bs", ms=7)
        ax.set_aspect("equal")
        ax.set_title(title, fontsize=9)
    out = png64(fig, 62)
    plt.close(fig)
    return out


def overview_figs(plt, d, s, m2o, o2b, traj, tt, geometry, laser_in_base, events):
    figs = {}
    gm = d.get("grid:/map")
    fig, ax = plt.subplots(figsize=(7, 7))
    if gm:
        draw_grid(ax, gm[-1], 0.7)
    sc = ax.scatter(traj[:, 0], traj[:, 1], c=tt, s=3, cmap="plasma")
    plt.colorbar(sc, ax=ax, label="時間 s", shrink=0.7)
    ax.plot(*traj[0, :2], "go", ms=10, label="起點")
    ax.plot(*traj[-1, :2], "rs", ms=9, label="終點")
    for e in events:
        p = ba.pose_in_map((e.t0 + e.t1) / 2, m2o, o2b)
        ax.annotate(e.data["id"], p[:2], color="red" if e.severity >= 3 else "darkorange", fontsize=8, weight="bold")
    for label, lm in (s.get("landmarks") or {}).get("poses", {}).items():
        ax.plot(lm["x"], lm["y"], "o", mfc="none", mec="tab:blue", ms=12, mew=2)
        ax.annotate(label, (lm["x"], lm["y"]), xytext=(6, 6), textcoords="offset points", color="tab:blue", fontsize=8)
    ax.legend(loc="upper right", fontsize=8)
    ax.set_aspect("equal")
    ax.set_title(f"最終地圖與軌跡（{s['frame']} 座標）；事件標在發生位置")
    figs["map"] = png64(fig, 80)
    plt.close(fig)
    figs["maps"] = map_versions_fig(plt, d, traj, tt, s, m2o)

    fig, axs = plt.subplots(4, 1, figsize=(11, 8), sharex=True)
    if m2o is None:
        axs[0].text(0.5, 0.5, "bag 沒有 map→odom", ha="center", transform=axs[0].transAxes)
    if m2o is not None:
        axs[0].plot(m2o.t, np.hypot(m2o.x - m2o.x[0], m2o.y - m2o.y[0]), label="|map→odom 平移|")
        axs[0].set_ylabel("m")
        a2 = axs[0].twinx()
        a2.plot(m2o.t, np.degrees(m2o.yaw - m2o.yaw[0]), color="tab:orange", label="yaw")
        a2.set_ylabel("deg")
        axs[0].set_title("SLAM 修正量（map→odom 相對起點）：階梯＝回環／重新比對，緩升＝里程漂移")
    cmd = d.get("cmd:/cmd_vel") or d.get("cmd:/base_controller/cmd_vel")
    if cmd:
        c = np.array(cmd)
        axs[1].plot(c[:, 0], c[:, 1], label="指令 v", lw=0.8)
        axs[1].plot(c[:, 0], c[:, 2], label="指令 ω", lw=0.8)
    od = d.get("odom:/odometry/filtered") or d.get("odom:/base_controller/odom")
    if od:
        o = np.array(od)
        axs[1].plot(o[:, 0], o[:, 4], "--", label="實際 v", lw=0.8)
        axs[1].plot(o[:, 0], o[:, 5], "--", label="實際 ω", lw=0.8)
    axs[1].legend(ncol=4, fontsize=7)
    axs[1].set_title("指令 vs 實際（輪式／EKF 里程）")
    if "near_series" in d:
        n = d["near_series"]
        axs[2].plot(n[:, 0], n[:, 1] * 100)
        axs[2].axhline(6, color="r", ls=":")
    axs[2].set_ylabel("cm")
    axs[2].set_title("雷達點到車體外框最近距離（取樣 0.5 s）")
    for name, tm in (("/scan", "tab:green"), ("/imu/data", "tab:blue"), ("/camera/depth/image_raw/compressedDepth", "tab:purple")):
        st = np.array(d["stamps"].get(name, []))
        if len(st) > 3:
            h, edges = np.histogram(st, bins=np.arange(0, d["duration"] + 1, 1.0))
            axs[3].plot(edges[:-1], h, color=tm, label=name.strip("/").split("/")[0], lw=0.8)
    axs[3].legend(fontsize=7)
    axs[3].set_title("各感測每秒訊息數（掉到 0＝斷線）")
    axs[3].set_xlabel("t (s)")
    for e in events:
        for a in axs:
            a.axvspan(e.t0, max(e.t1, e.t0 + 0.5), color="red" if e.severity >= 3 else "orange", alpha=0.15)
    figs["timeline"] = png64(fig, 70)
    plt.close(fig)
    return figs


# ───────────────────────── HTML ─────────────────────────
def load_landmarks(prefix):
    """tools/save_map.sh 存的 <prefix>_landmarks.yaml 與 .png；回傳 (summary 用的 dict, PNG base64 或 None)。"""
    import yaml
    doc = yaml.safe_load(open(prefix + "_landmarks.yaml", encoding="utf-8")) or {}
    sources = doc.get("sources", {})
    poses = {k: doc[k] for k in ("home", "bridge_end_a", "bridge_end_b", "door_front") if k in doc}
    missing = [k for k in ("home", "bridge_end_a", "bridge_end_b", "door_front") if sources.get(k) != "auto"]
    png = prefix + "_landmarks.png"
    image = base64.b64encode(open(png, "rb").read()).decode() if os.path.isfile(png) else None
    return {"poses": poses, "sources": sources, "missing": missing}, image


def landmarks_section(lm, image):
    if lm is None:
        return "<h2>固定位置點</h2><p class=warn>這次沒有給 --landmarks：報告沒檢查地標。</p>"
    rows = "".join(
        f"<tr><td>{html.escape(k)}</td><td>{html.escape(lm['sources'].get(k, '—'))}</td>"
        + (f"<td>{v['x']:.2f}</td><td>{v['y']:.2f}</td><td>{v['yaw_deg']:.0f}</td></tr>" if k in lm['poses']
           else "<td colspan=3>沒有（缺項）</td></tr>")
        for k, v in ((k, lm["poses"].get(k)) for k in ("home", "bridge_end_a", "bridge_end_b", "door_front")))
    warn = (f"<div class=warn>缺項：{', '.join(lm['missing'])}（要人工補或重建圖時開 record_keyframes）</div>"
            if lm["missing"] else "")
    pic = f'<img src="data:image/png;base64,{image}">' if image else ""
    return (f"<h2>固定位置點（建圖後自動標定）</h2>{warn}<table><tr><th>地標</th><th>來源</th><th>x m</th><th>y m</th>"
            f"<th>yaw°</th></tr>{rows}</table><p>橘色＝只有深度看到的低矮障礙（_nav 比雷射地圖多的格子），藍線＝橋軸。</p>{pic}")


def write_html(out, s, figs, cards, ptimes, pframes):
    def img(b):
        return f'<img src="data:image/png;base64,{b}">'

    def gap(v):
        return "" if v["max_gap"] is None else f"{v['max_gap']:.2f}"

    rows = "".join(
        f"<tr><td>{html.escape(n)}</td><td>{v['count']}</td><td>{v['hz']:.1f}</td>"
        f"<td>{gap(v)}</td></tr>" for n, v in s["topics"].items())
    ev = "".join(f"<li><b>{e['id']}</b> t={e['t0']:.1f}s　[{e['kind']}]　{html.escape(e['text'])}</li>" for e in s["events"])
    miss = "".join(f"<li>{html.escape(k)}（{html.escape(v)}）</li>" for k, v in s["missing"].items())
    warn = "".join(f"<li>{html.escape(w)}</li>" for w in s["warnings"])
    ro = "".join(f"<li>[{r['level']}] {html.escape(r['node'])}：{html.escape(r['msg'])} ×{r['count']}</li>" for r in s["rosout_top"])
    bt = "".join(f"<li>{html.escape(k)} ×{v}</li>" for k, v in s["bt_failures"].items())
    se = s.get("start_end", {})
    summary = (f"時長 {s['duration_s']:.0f} s｜路徑 {s.get('path_length_m', 0):.1f} m｜"
               f"回起點（SLAM 位姿）差 {se.get('slam_return_error_m', float('nan')):.2f} m／{se.get('slam_return_yaw_deg', float('nan')):.1f}°"
               f"｜地圖牆向 {s.get('map_walls', {}).get('wall_angle_deg', float('nan')):.1f}°（一致度 R={s.get('map_walls', {}).get('consistency_R', float('nan')):.2f}）")
    landmarks_html = landmarks_section(s.get("landmarks"), figs.get("landmarks"))
    cards_html = "".join(f"<div class=card><h3>{c[0]}</h3>{img(c[1])}</div>" for c in cards)
    page = f"""<!DOCTYPE html><html lang="zh-Hant"><head><meta charset="utf-8"><title>建圖 bag 報告</title>
<style>body{{font-family:sans-serif;margin:20px;max-width:1200px}}img{{max-width:100%}}table{{border-collapse:collapse}}
td,th{{border:1px solid #bbb;padding:2px 8px;font-size:13px}}.card{{margin:12px 0;border-top:2px solid #ddd}}
.warn{{background:#fff3cd;padding:6px 12px}}</style></head><body>
<h1>建圖 bag 報告</h1><p><b>{summary}</b></p>
{'<div class=warn><b>警告</b><ul>' + warn + '</ul></div>' if warn else ''}
{'<div class=warn><b>bag 缺資料</b><ul>' + miss + '</ul></div>' if miss else ''}
<h2>事件（討論時用編號）</h2><ul>{ev or '<li>沒有偵測到事件</li>'}</ul>
<h2>地圖與軌跡</h2>{img(figs['map'])}
<h2>地圖版本：雷達／_nav／膨脹／lethal（藍線＝軌跡，綠點起點，藍方塊終點）</h2>{img(figs['maps'])}
{landmarks_html}<h2>時間線</h2>{img(figs['timeline'])}
<h2>播放器</h2><input id=sl type=range min=0 max={len(pframes) - 1} value=0 style="width:520px"> <span id=lb></span><br><img id=fr>
<h2>事件卡</h2>{cards_html}
<h2>感測頻率</h2><table><tr><th>topic</th><th>數量</th><th>Hz</th><th>最大間隔 s</th></tr>{rows}</table>
<h2>rosout 警告／錯誤（前 12）</h2><ul>{ro or '<li>無</li>'}</ul>
<h2>行為樹失敗節點</h2><ul>{bt or '<li>無</li>'}</ul>
<script>const F={json.dumps(pframes)},T={json.dumps(ptimes)};const sl=document.getElementById('sl'),fr=document.getElementById('fr'),lb=document.getElementById('lb');
function s(){{fr.src='data:image/png;base64,'+F[sl.value];lb.textContent='t='+T[sl.value].toFixed(0)+' s';}}
sl.oninput=s;s();document.onkeydown=e=>{{if(e.key=='ArrowRight'){{sl.value=+sl.value+1;s()}}if(e.key=='ArrowLeft'){{sl.value=+sl.value-1;s()}}}};</script>
</body></html>"""
    with open(os.path.join(out, "report.html"), "w", encoding="utf-8") as f:
        f.write(page)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("--end-offset-m", type=float, default=None, help="人工實量：車停回起點後與起點標記的距離（m）")
    ap.add_argument("--sample-dt", type=float, default=0.5, help="彩色／深度取樣間隔 s（越小報告與記憶體越大）")
    ap.add_argument("--max-event-cards", type=int, default=12)
    ap.add_argument("--landmarks", default=None,
                    help="地圖路徑前綴（maps/<名稱>，tools/save_map.sh 會存 <名稱>_landmarks.yaml／.png），報告加固定位置點一節")
    a = ap.parse_args()
    if not os.path.isdir(a.bag):
        sys.exit(f"找不到 bag 目錄：{a.bag}")
    os.makedirs(a.out, exist_ok=True)
    d = read_bag(a.bag, a.sample_dt)
    s, tfs, ev = analyze(d, GEOMETRY, a.end_offset_m)
    landmark_png = None
    if a.landmarks:
        try:
            s["landmarks"], landmark_png = load_landmarks(a.landmarks)
        except OSError as error:
            s["warnings"].append(f"讀不到地標檔 {a.landmarks}_landmarks.yaml：{error}")
    with open(os.path.join(a.out, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(s, f, ensure_ascii=False, indent=1, default=float)
    if tfs is None:
        print("缺 odom→base_link，只輸出 summary.json：", s["warnings"])
        return 1
    m2o, o2b = tfs
    events, traj, tt = ev
    plt = _plt()
    laser_in_base = d["tf_static"].get(("base_link", d.get("scan_frame", "")), (0.0, 0.0, 0.0))
    figs = overview_figs(plt, d, s, m2o, o2b, traj, tt, GEOMETRY, laser_in_base, events)
    if landmark_png:
        figs["landmarks"] = landmark_png
    top = sorted(events, key=lambda e: (-e.severity, e.t0))[:a.max_event_cards]
    cards = [(f"{e.data['id']} [{e.kind}] t={e.t0:.1f}s　{e.text}",
              event_card(plt, d, e, m2o, o2b, traj, tt, GEOMETRY, laser_in_base)) for e in sorted(top, key=lambda e: e.t0)]
    ptimes, pframes = build_player(plt, d, m2o, o2b, traj, tt, GEOMETRY, laser_in_base, events)
    for k, v in figs.items():
        with open(os.path.join(a.out, f"fig_{k}.png"), "wb") as f:
            f.write(base64.b64decode(v))
    write_html(a.out, s, figs, cards, ptimes, pframes)
    print(f"完成：{a.out}/report.html、summary.json；事件 {len(events)} 個 {s['event_counts']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
