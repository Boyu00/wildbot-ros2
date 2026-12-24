"""bag_report.py 用的純數值分析函式（N01；不依賴 ROS，單元測試見 tests/test_bag_analysis.py）。

座標一律 SI（m、rad、s）。時間 t 是 bag 的接收時間（秒，相對第一筆訊息）。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


def wrap(a):
    """角度包到 (-π, π]。"""
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def compose(a, b):
    """SE(2) 合成：a∘b，每個是 (x, y, yaw)。"""
    ax, ay, ath = a
    bx, by, bth = b
    c, s = math.cos(ath), math.sin(ath)
    return (ax + c * bx - s * by, ay + s * bx + c * by, float(wrap(ath + bth)))


def inverse(a):
    x, y, th = a
    c, s = math.cos(th), math.sin(th)
    return (-(c * x + s * y), s * x - c * y, float(wrap(-th)))


class PoseSeries:
    """時間排序的 (x, y, yaw) 序列；at(t) 線性內插（yaw 走最短弧），範圍外取端點。"""

    def __init__(self, t, x, y, yaw):
        order = np.argsort(t, kind="stable")
        self.t = np.asarray(t, float)[order]
        self.x = np.asarray(x, float)[order]
        self.y = np.asarray(y, float)[order]
        self.yaw = np.unwrap(np.asarray(yaw, float)[order])

    def __len__(self):
        return len(self.t)

    def at(self, t):
        if len(self.t) == 0:
            raise ValueError("空的位姿序列")
        return (float(np.interp(t, self.t, self.x)), float(np.interp(t, self.t, self.y)),
                float(wrap(np.interp(t, self.t, self.yaw))))


def pose_in_map(t, map_to_odom: PoseSeries | None, odom_to_base: PoseSeries):
    """base_link 在 map 的位姿；沒有 map→odom 時退回 odom 座標（呼叫端要標明）。"""
    p = odom_to_base.at(t)
    return compose(map_to_odom.at(t), p) if map_to_odom is not None and len(map_to_odom) else p


@dataclass
class Event:
    kind: str          # stall｜slam_jump｜close_call｜collision_monitor｜sensor_gap｜bt_failure
    t0: float
    t1: float
    severity: int      # 1 提示、2 注意、3 嚴重
    text: str
    data: dict


def resample(t, v, dt, t_end=None):
    """等間隔重取樣（線性）；回傳 (t_new, v_new)。"""
    t = np.asarray(t, float)
    v = np.asarray(v, float)
    if len(t) < 2:
        return t, v
    t_end = t[-1] if t_end is None else t_end
    tn = np.arange(t[0], t_end, dt)
    return tn, np.interp(tn, t, v)


def find_stalls(cmd_t, cmd_speed, cmd_turn, pose: PoseSeries, min_dur=3.0, cmd_lin=0.05, cmd_ang=0.15,
                move_m=0.03, turn_rad=math.radians(3), step=0.5):
    """有指令但 map 位姿幾乎沒變的區間。

    cmd_speed、cmd_turn 是最後送到底盤的指令（|v|、|ω|）。用 SLAM 的 map 位姿，而不是輪式里程，
    才看得出輪子空轉。回傳 [(t0, t1, 位移 m, 轉角 rad)]。
    """
    if len(cmd_t) < 2 or len(pose) < 2:
        return []
    tg = np.arange(max(cmd_t[0], pose.t[0]), min(cmd_t[-1], pose.t[-1]), step)
    if len(tg) < 2:
        return []
    cmd_on = ((np.interp(tg, cmd_t, cmd_speed) > cmd_lin) | (np.interp(tg, cmd_t, cmd_turn) > cmd_ang))
    px = np.interp(tg, pose.t, pose.x)
    py = np.interp(tg, pose.t, pose.y)
    pth = np.interp(tg, pose.t, pose.yaw)
    n = max(1, int(round(min_dur / step)))
    out = []
    i = 0
    while i < len(tg) - n:
        window = slice(i, i + n + 1)
        moved = math.hypot(px[window].max() - px[window].min(), py[window].max() - py[window].min())
        turned = float(pth[window].max() - pth[window].min())
        if cmd_on[window].all() and moved < move_m and turned < turn_rad:
            j = i + n
            while j + 1 < len(tg) and cmd_on[j + 1] and math.hypot(px[j + 1] - px[i], py[j + 1] - py[i]) < move_m \
                    and abs(pth[j + 1] - pth[i]) < turn_rad:
                j += 1
            out.append((float(tg[i]), float(tg[j]), math.hypot(px[j] - px[i], py[j] - py[i]),
                        float(abs(pth[j] - pth[i]))))
            i = j + 1
        else:
            i += 1
    return out


def find_jumps(m2o: PoseSeries, o2b: PoseSeries, min_m=0.10, min_rad=math.radians(3)):
    """SLAM 修正（map→odom 相鄰樣本）造成車在 map 裡被挪的距離。回傳 [(t, 位移 m, 轉角 rad)]。

    位移＝同一時刻（取後一個樣本的時間）用修正前、後的 map→odom 各乘上 odom→base_link 得到 base_link
    在 map 的位置，兩者相差。不能直接拿 map→odom 的平移量：它記的是 odom 原點被甩出多遠，旋轉繞著
    odom 原點，車離原點越遠，同樣的小轉角就被算成越大的跳動；平移與旋轉互相抵消時又會低估
    （PR #66 留言）。轉角是 map→odom 的 yaw 變化（＝車頭被轉的角度）。o2b 必須給，沒有就無法量，
    不退回舊量法。
    """
    if o2b is None or len(o2b) == 0:
        raise ValueError("find_jumps 需要 odom→base_link：只看 map→odom 的平移量會誤判")
    out = []
    for i in range(1, len(m2o)):
        t = float(m2o.t[i])
        p = o2b.at(t)
        before = compose((m2o.x[i - 1], m2o.y[i - 1], m2o.yaw[i - 1]), p)
        after = compose((m2o.x[i], m2o.y[i], m2o.yaw[i]), p)
        d = math.hypot(after[0] - before[0], after[1] - before[1])
        r = abs(float(wrap(m2o.yaw[i] - m2o.yaw[i - 1])))
        if d >= min_m or r >= min_rad:
            out.append((t, d, r))
    return out


def footprint_distance(points_xy, front, rear, left, right):
    """點（base_link 座標，N×2）到車體外框的距離；在框內為 0。"""
    p = np.asarray(points_xy, float).reshape(-1, 2)
    dx = np.maximum(np.maximum(-rear - p[:, 0], p[:, 0] - front), 0.0)
    dy = np.maximum(np.maximum(-right - p[:, 1], p[:, 1] - left), 0.0)
    return np.hypot(dx, dy)


def scan_to_points(ranges, angle_min, angle_inc, range_min, range_max):
    """LaserScan → 雷射座標 N×2；丟掉無效值。"""
    r = np.asarray(ranges, float)
    ang = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    return np.column_stack([r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])])


def transform_points(points, pose):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    p = np.asarray(points, float).reshape(-1, 2)
    return np.column_stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]])


INVALID_SOURCE = "invalid source"


def classify_collision(names) -> tuple[bool, str]:
    """碰撞防護事件是真的前方有東西，還是資料中斷的誤判。回傳 (real, 說明)。

    /collision_monitor_state 的 polygon_name 是 "invalid source" 時，是雷射或 TF 沒及時更新而停車，不是任何多邊形被碰到；
    其他名稱（設定檔裡的多邊形，如 FootprintApproach）才是雷射點進了預測的車體範圍。兩者都有時當作真的。
    """
    real_names = sorted(n for n in names if n != INVALID_SOURCE)
    if real_names:
        return True, f"真的有障礙進入預測範圍（{', '.join(real_names)}）"
    return False, "誤判：資料中斷（invalid source：雷射或 TF 沒在容許時間內更新，與前方距離無關）"


def intervals(t, mask, min_len=0.0):
    """布林序列的連續 True 區間 → [(t0, t1)]。"""
    out, start = [], None
    for i, m in enumerate(mask):
        if m and start is None:
            start = i
        if (not m or i == len(mask) - 1) and start is not None:
            end = i if m else i - 1
            if t[end] - t[start] >= min_len:
                out.append((float(t[start]), float(t[end])))
            start = None
    return out


def dominant_wall_angle(grid, occupied=65, max_pixels=200000):
    """地圖牆面方向（度，0–90，與地圖 x 軸的夾角）與一致度 R（1＝全部平行或垂直）。

    用佔據格的區域梯度方向取 4 倍角平均：牆平直時 R 接近 1；牆彎曲或多方向則 R 小。
    """
    g = np.asarray(grid)
    occ = (g >= occupied).astype(float)
    if occ.sum() < 20:
        return None
    gy, gx = np.gradient(_box_blur(occ))
    mag = np.hypot(gx, gy)
    sel = mag > 0.05
    if sel.sum() < 20:
        return None
    ang = np.arctan2(gy[sel], gx[sel])
    w = mag[sel]
    if len(ang) > max_pixels:
        idx = np.random.default_rng(0).choice(len(ang), max_pixels, replace=False)
        ang, w = ang[idx], w[idx]
    z = (w * np.exp(4j * ang)).sum() / w.sum()
    return float(math.degrees(np.angle(z) / 4.0) % 90.0), float(abs(z))


def _box_blur(a):
    k = np.ones(3) / 3.0
    a = np.apply_along_axis(lambda r: np.convolve(r, k, mode="same"), 0, a)
    return np.apply_along_axis(lambda r: np.convolve(r, k, mode="same"), 1, a)


def rate_stats(stamps, nominal_gap_factor=3.0):
    """各 topic 的接收頻率與最大空窗；空窗＝間隔超過中位數間隔的倍數（預設 3 倍）。"""
    t = np.sort(np.asarray(stamps, float))
    if len(t) < 3:
        return {"count": int(len(t)), "hz": 0.0, "median_dt": None, "max_gap": None, "gaps": []}
    dt = np.diff(t)
    med = float(np.median(dt))
    gaps = [(float(t[i]), float(dt[i])) for i in np.where(dt > max(med * nominal_gap_factor, 0.2))[0]]
    return {"count": int(len(t)), "hz": float(1.0 / med) if med > 0 else 0.0, "median_dt": med,
            "max_gap": float(dt.max()), "gaps": gaps}
