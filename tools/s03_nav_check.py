"""S03 驗收：用已存地圖的 AMCL＋Nav2 依序開到航點檔的點（見 acceptance_goals），量到達誤差與閒置時的速度訊息。

先在 Unity 按 Play、車落定，再依序執行（repo 根目錄）：
    python3 tools/s03_truth_tap.py &                       # 佔 9092，轉送到 19092 並記下真值
    ros2 launch wildbot_team_ros bringup.launch.py bridge_params_file:=<lidar_port 改成 19092 的 yaml>
    python3 tools/s03_nav_check.py --truth-file /tmp/s03_truth.json

真值來源（決策 D12：只做驗收，不進控制迴路）：
- --truth-file：Unity LiDAR 訊息裡雷射的世界座標與朝向，由 s03_truth_tap.py 記下。
- 不給 --truth-file：由組員在起點與每個目標手動輸入 Inspector 裡 base_link 的 Position X、Z 與
  Rotation Y（父物件不能有旋轉）。
兩種都只用與起點的差，所以要在車子還在起始位置時開始。
--no-truth 只看 Nav2 有沒有回報到達與閒置速度，不能當驗收結果。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
from common.types import BehaviorStatus, Pose2D  # noqa: E402

MAX_POSITION_ERROR_M = 0.15
MAX_YAW_ERROR_DEG = 15.0
# 四輪中心相對 base_link 物件原點：前、左（m），docs/test_log.md 2026-12-09
_CENTER_FWD_M, _CENTER_LEFT_M = -0.114, 0.334
_IDLE_WINDOW_S = 5.0
REQUIRED_GOALS = 9


def lidar_reading(msg) -> tuple[float, float, float]:
    """Unity LiDAR 訊息的雷射位置與朝向 → (X, Z, rotY 度)，與 Inspector 讀值同一種表示。"""
    return (msg["scannerX"], msg["scannerZ"],
            math.degrees(math.atan2(msg["scannerForwardX"], msg["scannerForwardZ"])))


def _center(reading, offset):
    x, z, rot_y_deg = reading
    yaw = math.radians(rot_y_deg)
    forward = (math.sin(yaw), math.cos(yaw))
    left = (-math.cos(yaw), math.sin(yaw))
    return (x + offset[0] * forward[0] + offset[1] * left[0],
            z + offset[0] * forward[1] + offset[1] * left[1]), forward, left, yaw


class UnityReference:
    """以起點的讀值與起點的 map 位姿，把之後的讀值換成 map 座標。

    center_offset：車中心相對讀值所指點的（前, 左）m；預設是 base_link 物件原點（Inspector）。
    """

    def __init__(self, start_reading, start_pose: Pose2D,
                 center_offset=(_CENTER_FWD_M, _CENTER_LEFT_M)) -> None:
        self._offset = center_offset
        self._origin, self._forward, self._left, self._yaw = _center(start_reading, center_offset)
        self._pose = start_pose

    def to_map(self, reading) -> Pose2D:
        center, _, _, yaw = _center(reading, self._offset)
        d = (center[0] - self._origin[0], center[1] - self._origin[1])
        ahead = d[0] * self._forward[0] + d[1] * self._forward[1]
        aside = d[0] * self._left[0] + d[1] * self._left[1]
        c, s = math.cos(self._pose.yaw), math.sin(self._pose.yaw)
        # Unity 的 rotY 順時針為正，ROS 的 yaw 逆時針為正
        return Pose2D(self._pose.x + c * ahead - s * aside, self._pose.y + s * ahead + c * aside,
                      self._pose.yaw - (yaw - self._yaw))


def goal_errors(goal: Pose2D, actual: Pose2D) -> tuple[float, float]:
    turn = math.atan2(math.sin(actual.yaw - goal.yaw), math.cos(actual.yaw - goal.yaw))
    return math.hypot(actual.x - goal.x, actual.y - goal.y), abs(turn)


def passes(position_m: float, yaw_rad: float) -> bool:
    return position_m <= MAX_POSITION_ERROR_M + 1e-9 and math.degrees(yaw_rad) <= MAX_YAW_ERROR_DEG + 1e-9


def point_passes(reached: bool, driving_nonzero: int, idle_nonzero: int) -> bool:
    """行駛中要收得到非零速度（證明訂閱有接上），閒置時不可有（D05）。"""
    return reached and driving_nonzero > 0 and idle_nonzero == 0


def exit_code(passed: int, verified: bool) -> int:
    return 0 if verified and passed >= REQUIRED_GOALS else 1


def acceptance_goals(doc) -> list:
    """驗收要開到的點：任務會用到的航點全部加上 check_goals，最後回起點。"""
    return ([doc["door_front"], doc["bridge_end_a"], *doc["check_goals"], *doc["viewpoints"],
             doc["bridge_end_b"], doc["home"]])


def _pose(item) -> Pose2D:
    return Pose2D(float(item["x"]), float(item["y"]), math.radians(float(item["yaw_deg"])))


def _ask_reading(when: str):
    while True:
        text = input(f"base_link 的 Position X、Position Z、Rotation Y（{when}，空白分隔）：").split()
        if len(text) == 3:
            try:
                return tuple(float(v) for v in text)
            except ValueError:
                pass
        print("要三個數字，例如：1.234 -0.5 90")


def _read_truth_file(path: str):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if time.time() - data["time"] > 2.0:
        raise RuntimeError(f"{path} 的真值超過 2 秒沒更新：s03_truth_tap.py 或 Unity 停了")
    return lidar_reading(data)


def _spin_for(node, seconds: float) -> None:
    import rclpy
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def main() -> int:
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener
    from wildbot_team_ros.nav2_navigator import Nav2Navigator

    parser = argparse.ArgumentParser(description="S03 導航驗收")
    parser.add_argument("--waypoints", default=str(REPO / "configs" / "waypoints_sim_task2_3.yaml"))
    parser.add_argument("--timeout", type=float, default=120.0, help="每個目標最久幾秒")
    parser.add_argument("--no-truth", action="store_true", help="不比對 Unity 真值（不能當驗收）")
    parser.add_argument("--truth-file", help="s03_truth_tap.py 寫的真值檔")
    args = parser.parse_args()
    doc = yaml.safe_load(Path(args.waypoints).read_text(encoding="utf-8"))
    home = _pose(doc["home"])

    rclpy.init()
    node = rclpy.create_node("s03_nav_check")
    amcl: list = []
    velocities: list = []
    # 不要求 TRANSIENT_LOCAL：localizer:=slam_toolbox 的位姿不是 latched；這裡先訂閱、後送初始位姿，不需要舊值
    node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", amcl.append, 1)
    node.create_subscription(TwistStamped, "/base_controller/cmd_vel", velocities.append, 50)
    coverage = yaml.safe_load((REPO / "ros2/wildbot_team_ros/config/coverage.yaml").read_text(encoding="utf-8"))
    navigator = Nav2Navigator(node, coverage["coverage_patrol_node"]["ros__parameters"]["path_planner_id"])
    tf = Buffer()
    tf_listener = TransformListener(tf, node)  # noqa: F841 — 要留著參考才會收 TF

    def estimated() -> str:
        try:
            t = tf.lookup_transform("map", "base_link", Time()).transform
        except TransformException:
            return "?"
        yaw = math.degrees(2.0 * math.atan2(t.rotation.z, t.rotation.w))
        return f"({t.translation.x:.2f}, {t.translation.y:.2f}, {yaw:.0f}°)"

    def read(when: str):
        return _read_truth_file(args.truth_file) if args.truth_file else _ask_reading(when)

    reference = None
    if not args.no_truth:
        if args.truth_file:
            bridge = yaml.safe_load((REPO / "ros2" / "wildbot_team_ros" / "config" / "unity_bridge_sim.yaml")
                                    .read_text(encoding="utf-8"))["unity_bridge_node"]["ros__parameters"]
            reference = UnityReference(read("起點"), home, center_offset=(-bridge["laser_x_m"], 0.0))
        else:
            reference = UnityReference(read("起點"), home)
    navigator.set_initial_pose(home)
    deadline = time.monotonic() + 30.0   # Unity 剛按 Play 時 odom 與 TF 要幾秒才到齊
    while not amcl and time.monotonic() < deadline:
        _spin_for(node, 0.5)
    if not amcl:
        print("收不到 /amcl_pose：bringup.launch.py 是否在跑、地圖是否載入？", file=sys.stderr)
        return 1
    # 導航要在拿到初始位姿後才啟用完成；太早送目標會被拒絕
    navigator.wait_until_active()

    results = []
    for index, item in enumerate(acceptance_goals(doc), start=1):
        goal = _pose(item)
        print(f"\n[{index}] 前往 x={goal.x:.2f} y={goal.y:.2f} yaw={item['yaw_deg']}°")
        velocities.clear()
        started = time.monotonic()
        navigator.go_to(goal)
        status = BehaviorStatus.RUNNING
        while status is BehaviorStatus.RUNNING and time.monotonic() - started < args.timeout:
            _spin_for(node, 0.2)
            status = navigator.status()
        if status is BehaviorStatus.RUNNING:
            navigator.cancel()
        elapsed = time.monotonic() - started
        driving = sum(1 for m in velocities if m.twist.linear.x or m.twist.angular.z)
        # D05：Nav2 閒置後不應再有非零速度。先等停穩，再看 5 秒。
        _spin_for(node, 2.0)
        velocities.clear()
        _spin_for(node, _IDLE_WINDOW_S)
        moving = sum(1 for m in velocities if m.twist.linear.x or m.twist.angular.z)
        line = (f"[{index}] Nav2={status.value} 耗時 {elapsed:.0f} s；行駛中非零 cmd_vel {driving} 則；閒置 {_IDLE_WINDOW_S:.0f} s 內 cmd_vel "
                f"{len(velocities)} 則（非零 {moving}）")
        ok = status is BehaviorStatus.SUCCEEDED
        if reference is not None:
            actual = reference.to_map(read(f"目標 {index}"))
            position, yaw = goal_errors(goal, actual)
            ok = ok and passes(position, yaw)
            line += (f"；真值誤差 {position:.3f} m、{math.degrees(yaw):.1f}°（實際 "
                     f"({actual.x:.2f}, {actual.y:.2f})，估計 {estimated()}）")
        ok = point_passes(ok, driving, moving)
        print(line + ("；通過" if ok else "；未通過"))
        results.append((ok, line, moving))

    reached = sum(ok for ok, _, _ in results)
    label = "Nav2 回報到達（未對真值，不是驗收）" if reference is None else "到達（真值在門檻內）"
    print("\n" + "\n".join(line for _, line, _ in results))
    print(f"\n{label}：{reached}/{len(results)}；閒置時非零速度共 {sum(m for _, _, m in results)} 則")
    node.destroy_node()
    rclpy.try_shutdown()
    return exit_code(reached, verified=reference is not None)


if __name__ == "__main__":
    sys.exit(main())
