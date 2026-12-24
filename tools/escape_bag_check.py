"""用錄製的建圖 bag 檢查脫困邏輯（N01；需要 ROS 2，在容器內跑）。

    python3 tools/escape_bag_check.py <bag 資料夾>                 # 每次 Nav2 失敗當下，脫困會怎麼做
    python3 tools/escape_bag_check.py <bag 資料夾> --live 132.4    # 把 bag 的原始訊息送給真的代理節點，在該秒讓目標失敗

第一種：失敗＝/rosout 的 Controller patience exceeded、Collision Ahead（倒車中止）。障礙固定為當下的雷射點＋局部 costmap
致命格，車用單輪車模型照 TurnEscape 的指令走。bag 裡的車沒有照新指令動過，所以這是模擬，不是實車結果。
第二種：/scan、/tf、/tf_static、/local_costmap/costmap 照錄製時間重播，節點、訂閱、時間檢查都是真的；Nav2 是假的，只負責回失敗。
車的位置仍照 bag（開環），所以只看有沒有觸發、第一個動作是什麼；之後會因為「沒動」而停。
"""
from __future__ import annotations

import argparse
import bisect
import math
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO), str(REPO / "ros2" / "wildbot_team_ros")]

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from common.escape import TrailRetreat, TurnEscape
from wildbot_team_ros._nav2_setup import load_geometry
from wildbot_team_ros._sense import rear_blind, yaw_of

GEOMETRY = REPO / "ros2" / "wildbot_team_ros" / "config" / "robot_geometry.yaml"
SENSORS = ("/tf", "/tf_static", "/scan", "/local_costmap/costmap")
MAX_SEGMENTS = 6          # 與 explore_goal_proxy_node 的 _MAX_SEGMENTS 相同
SENSE_WAIT_S = 1.0        # 與 explore_goal_proxy_node 的 _SENSE_WAIT_S 相同


def read(bag: str, topics) -> tuple[list[tuple[float, str, object]], dict[str, str]]:
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=""), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    missing = [t for t in topics if t not in types]
    if missing:
        raise SystemExit(f"bag 缺少 topic：{', '.join(missing)}")
    start = reader.get_metadata().starting_time.nanoseconds * 1e-9
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    out = []
    while reader.has_next():
        topic, data, t = reader.read_next()
        out.append((t * 1e-9 - start, topic, deserialize_message(data, get_message(types[topic]))))
    return out, types


def body() -> tuple[float, float, float]:
    g = load_geometry(str(GEOMETRY), "real")
    cx, cy = g["rotation_center_x_m"], g["rotation_center_y_m"]
    return g["body_front_m"] - cx, g["body_rear_m"] + cx, max(g["body_left_m"] - cy, g["body_right_m"] + cy)


def to_local(points, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (np.asarray(points, dtype=float) - pose[:2]) @ np.array([[c, -s], [s, c]])


def offline(bag: str, every: float | None = None) -> int:
    front, rear, half = body()
    messages, _ = read(bag, (*SENSORS, "/rosout"))
    poses, scans, costs, failures, lidar = [], [], [], [], None
    for t, topic, m in messages:
        if topic in ("/tf", "/tf_static"):
            for x in m.transforms:
                p = (x.transform.translation.x, x.transform.translation.y, yaw_of(x.transform.rotation))
                if (x.header.frame_id, x.child_frame_id) == ("odom", "base_link"):
                    poses.append((t, p))
                elif x.child_frame_id == "lidar":
                    lidar = p
        elif topic == "/scan":
            scans.append((t, m))
        elif topic == "/local_costmap/costmap":
            costs.append((t, m))
        elif "patience exceeded" in m.msg or "Collision Ahead" in m.msg:
            failures.append((t, "倒車中止" if "Collision" in m.msg else "控制器放棄"))
    if lidar is None or not (poses and scans and costs):
        raise SystemExit("bag 沒有 lidar 靜態 TF、里程 TF、/scan 或局部 costmap，無法檢查")
    if not failures:
        raise SystemExit("bag 裡沒有 Nav2 失敗，沒有東西可檢查")

    def last(seq, t):
        i = bisect.bisect_right([s[0] for s in seq], t) - 1
        return seq[max(i, 0)][1]

    trail, k = TrailRetreat(front, rear, half), 0
    escape = TurnEscape(front, rear, half)
    scan_t = [s[0] for s in scans]

    def blind(m) -> bool:
        n = np.asarray(m.ranges, dtype=float)
        return rear_blind(n, m.angle_min + np.arange(len(n)) * m.angle_increment + lidar[2], m.range_min, m.angle_increment)

    if every is not None:                       # 不只失敗當下：整趟每隔幾秒都當成失敗來試
        failures = [(float(t), "逐秒試算") for t in np.arange(max(scans[0][0], costs[0][0], poses[0][0]), scans[-1][0], every)]
    needed = solved = hits = old_ok = unseen = 0
    print("   t(s)  失敗        最近障礙 雷射/全部  舊判斷  新邏輯")
    for t, kind in failures:
        while k < len(poses) and poses[k][0] <= t:
            trail.record(*poses[k][1])
            k += 1
        pose, cost = last(poses, t), last(costs, t)
        # 節點看不清車尾時最多等 SENSE_WAIT_S 秒；取這段時間內第一張看得清的
        i = max(bisect.bisect_right(scan_t, t) - 1, 0)
        usable = [m for u, m in scans[i:i + 40] if u <= t + SENSE_WAIT_S and not blind(m)]
        scan = usable[0] if usable else scans[i][1]
        r = np.asarray(scan.ranges, dtype=float)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment + lidar[2]
        ok = np.isfinite(r) & (r > scan.range_min)
        laser = np.c_[lidar[0] + r[ok] * np.cos(a[ok]), lidar[1] + r[ok] * np.sin(a[ok])]
        info = cost.info
        rows, cols = np.nonzero(np.asarray(cost.data, dtype=np.int16).reshape(info.height, info.width) >= 100)
        cells = to_local(np.c_[info.origin.position.x + (cols + 0.5) * info.resolution,
                               info.origin.position.y + (rows + 0.5) * info.resolution], pose)
        world = np.vstack([laser, cells])
        old = trail.plan(laser, *pose) > 0.0
        head = (f"{t:7.1f}  {kind}  {np.hypot(*laser.T).min():.2f}/{np.hypot(*world.T).min():.2f}"
                f"  {'倒退' if old else '不動'}  ")
        if escape.can_rotate(world):
            print(head + "轉得開，不脫困（備案）")
            continue
        needed += 1
        if not usable:
            unseen += 1
            print(head + f"轉不開，但連續 {SENSE_WAIT_S:.0f} s 看不清車尾：不動，改用備案")
            continue
        old_ok += old
        path, at, moves, hit = trail.path(*pose), (0.0, 0.0, 0.0), [], False
        while not escape.can_rotate(to_local(world, at)) and len(moves) < MAX_SEGMENTS:
            plan = escape.plan(to_local(world, at), to_local(path, at))
            if plan is None:
                break
            moves.append(f"轉{math.degrees(plan[0]):+.0f}°走{plan[1]:+.2f}m")
            escape.start(*plan, *at, 0.0)
            now = 0.0
            while (cmd := escape.step(to_local(world, at), *at, now)) is not None:
                yaw = at[2] + cmd.w_radps * 0.1
                at = (at[0] + cmd.v_mps * math.cos(yaw) * 0.1, at[1] + cmd.v_mps * math.sin(yaw) * 0.1, yaw)
                now += 0.1
                x, y = to_local(world, at).T           # 獨立於 TurnEscape 的碰撞判定
                hit |= bool(((x > -rear) & (x < front) & (np.abs(y) < half)).any())
        free = escape.can_rotate(to_local(world, at))
        solved += free and not hit
        hits += hit
        print(head + (" → ".join(moves) or "找不到動作") + ("，轉得開了" if free else "，仍轉不開") + ("，途中壓到障礙" if hit else ""))
    print(f"失敗 {len(failures)} 次；其中轉不開 {needed} 次：看不清車尾而不動 {unseen} 次、走到轉得開 {solved} 次、"
          f"走不出去 {needed - unseen - solved} 次、途中壓到障礙 {hits} 次；"
          f"舊判斷會動的 {old_ok} 次")
    return 0 if solved == needed else 1


def live(bag: str, fail_at: float, lead_s: float, watch_s: float) -> int:
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav2_msgs.action import BackUp, NavigateToPose
    from rclpy.action import ActionClient, ActionServer
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    from wildbot_team_ros.explore_goal_proxy_node import ExploreGoalProxyNode

    messages, types = read(bag, SENSORS)
    stamp0 = next(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - t for t, k, m in messages if k == "/scan")
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true", "-p", f"geometry_file:={GEOMETRY}",
                     "-p", "precheck_enabled:=false", "-p", "fallback_wait_s:=0.5"])
    player = rclpy.create_node("escape_bag_player", use_global_arguments=False)
    latched = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    qos = {"/tf": 100, "/tf_static": latched, "/scan": qos_profile_sensor_data, "/local_costmap/costmap": latched}
    pubs = {k: player.create_publisher(get_message(types[k]), k, qos[k]) for k in SENSORS}
    clock = player.create_publisher(Clock, "/clock", 10)
    commands, backups = [], []
    player.create_subscription(TwistStamped, "/base_controller/cmd_vel",
                               lambda m: commands.append((m.twist.linear.x, m.twist.angular.z)), 50)

    def aborted(gh):
        gh.abort()
        return NavigateToPose.Result(error_code=104)

    def backup(gh):
        backups.append(gh.request.target.x)
        gh.abort()
        return BackUp.Result()

    servers = [ActionServer(player, NavigateToPose, "navigate_to_pose", aborted),
               ActionServer(player, BackUp, "backup", backup)]
    client = ActionClient(player, NavigateToPose, "patrol_navigate_to_pose")
    proxy = ExploreGoalProxyNode()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(player)
    executor.add_node(proxy)
    threading.Thread(target=executor.spin, daemon=True).start()

    # /tf_static 各發布者分開送：合成一則重播，才不會被 latched 深度擠掉
    static = [m for _, k, m in messages if k == "/tf_static"]
    for m in static[1:]:
        static[0].transforms.extend(m.transforms)
    pubs["/tf_static"].publish(static[0])
    begin, sent, wall, at = max(fail_at - lead_s, 0.0), False, time.monotonic(), max(fail_at - lead_s, 0.0)
    for t, topic, m in messages:
        if topic == "/tf_static" or t < begin:
            continue
        if t > fail_at + watch_s:
            break
        rate = 1.0 if t > fail_at - 2.0 else 3.0        # 前段只是讓節點記軌跡，3 倍速
        wall += (t - at) / rate
        at = t
        time.sleep(max(wall - time.monotonic(), 0.0))
        now = Clock()
        now.clock.sec, now.clock.nanosec = int(stamp0 + t), int((stamp0 + t) % 1 * 1e9)
        clock.publish(now)
        pubs[topic].publish(m)
        if not sent and t >= fail_at:
            sent = True
            commands.clear()
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.pose.position.x = goal.pose.pose.position.y = 50.0      # 遠離起點，不會被當成回起點
            goal.pose.pose.orientation.w = 1.0
            if not client.wait_for_server(timeout_sec=2.0):
                raise SystemExit("代理節點沒有起來")
            client.send_goal_async(goal)
    moving = [c for c in commands if c != (0.0, 0.0)]
    print(f"重播 {begin:.1f}–{fail_at + watch_s:.1f} s，{fail_at} s 讓目標失敗：非零速度指令 {len(moving)} 個，"
          f"第一個 (v, w)={moving[0] if moving else None}，最後一個 {commands[-1] if commands else None}；backup {len(backups)} 次")
    proxy._stop_motion()
    executor.shutdown(timeout_sec=2.0)
    del servers
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--every", type=float, metavar="秒", help="不只失敗當下，整趟每隔幾秒都試算一次")
    ap.add_argument("--live", type=float, metavar="秒", help="用真的代理節點，在 bag 的這一秒讓目標失敗")
    ap.add_argument("--lead", type=float, default=50.0, help="失敗前先重播幾秒（3 倍速，讓節點記軌跡）")
    ap.add_argument("--watch", type=float, default=10.0, help="失敗後再重播幾秒")
    a = ap.parse_args()
    sys.exit(offline(a.bag, a.every) if a.live is None else live(a.bag, a.live, a.lead, a.watch))
