"""MissionNode（C，M05）：任務節點，對應 class_mission_ros.puml 的 MissionNode（run() : int）。

- 建立 rclpy node、RosIO、ArmSkills、Nav2Navigator（B）、TargetMemory（A）與行為，交給 common.mission.MissionRunner。
- executor（MultiThreadedExecutor）在背景執行緒轉；主執行緒以 rate_hz（10 Hz）呼叫 MissionRunner.tick()。
  ArmSkills 的方法會卡住等手臂，背景 executor 才收得到 action 結果。
- tick() 的輸入：
  sensors_ready＝RosIO.missing_sensors() 是空的；
  localized／localization_lost＝最新 /amcl_pose 的共變異數（x、y 變異數和與 yaw 變異數）低於／高於門檻；
  在 LOCALIZE 時，localized 只認「進入 LOCALIZE 後請 AMCL 做過 no-motion 更新（/request_nomotion_update）
  之後才收到的 /amcl_pose」：剛給的初始位姿會被 AMCL 原樣回傳，車子不動時 AMCL 也不更新，
  不這樣擋會把沒用雷射比對過的初始位姿當成收斂（2026-12-11 Unity 實測）。
  estop＝/team/estop（std_msgs/Bool）最新值，預設 False（D15）。
- /team/estop 的訂閱有自己的 callback group、在 RosIO 之前建立：其他 callback（深度圖、影像、雷射）都在 node 的
  預設互斥 group，忙的時候不會擋到急停。收到的值改變時記一行 log，實車才分得出「沒收到」和「收到沒反應」。
- executor 執行緒的 callback 拋例外時，rclpy 會讓整個 executor 停掉：之後所有訂閱（含急停）都收不到，
  主迴圈與 Nav2（Nav2Navigator 在主執行緒 spin）卻照跑。主迴圈每次 tick 檢查 executor 執行緒還活著，
  死了就記下例外、停車並以非 0 結束（bringup 會關掉整個 launch）。2026-12-18 實車急停沒反應（M06）後加。
- 發布：/team/mission_state（std_msgs/String，狀態改變時）、/team/target_cloud（PointCloud2，map，每次 tick）、
  /team/detector_mode（std_msgs/String，OPEN_DOOR 時 door，其他 targets；改變時發布）。
- /team/target_points（PoseArray，map）進 TargetMemory.update(target_label, …)：callback 只把點放進佇列，
  主執行緒在 tick 前取出，TargetMemory 只在主執行緒用。
- Ctrl+C（SIGINT）與 SIGTERM：rclpy 不裝自己的訊號處理（SignalHandlerOptions.NO），
  主執行緒收到 KeyboardInterrupt 後：取消手臂指令、在另一個執行緒取消導航（Nav2 也會發布 cmd_vel，
  要先叫它停），同時每 0.05 s 送一次零速，共 0.5 s，再關掉 rclpy（E04／M05 要求 0.5 s 內停車）。
  例外結束也一樣先停車。

設定（ros2/wildbot_team_ros/config/mission.yaml 與 launch 參數）：
- waypoints_path：航點檔（configs/waypoints_sim_*.yaml、waypoints_field.yaml，B 在 S03、N03 建立），格式
      home: {x: 0.0, y: 0.0, yaw_deg: 0.0}
      bridge_end_a: {...}  bridge_end_b: {...}  door_front: {...}
      viewpoints: [{x: ..., y: ..., yaw_deg: ...}, ...]
  沒用到的鍵可以省略（例如任務三不需要 bridge_*）。
- Nav2Navigator（B，nav2_navigator.py）的建構子是 Nav2Navigator(node, planner_id)，planner_id 讀 config/coverage.yaml 的 path_planner_id；還沒有這個檔時啟動失敗並說明。
  第一次在 LOCALIZE 定位收斂時（已給初始位姿、還沒送任何導航目標），呼叫一次 Nav2Navigator.wait_until_active()：
  bt_navigator 還沒啟用時送的目標會被拒（B 在 #13 提醒）。這段時間會卡住迴圈、算在 LOCALIZE 的逾時內，車子不動。
  不放在 SELECT_TASK：那裡逾時只有 5 s，等太久會 STEP_TIMEOUT 進 RECOVERY 而後退。
- 覆蓋搜尋（S23）：mission_profile 含 SEARCH 而且 coverage_search 為 true 時，建立 CoverageSearch（參數讀
  config/coverage.yaml 的 coverage_patrol_node，和建圖巡邏同一份）與 CoverageFeed，交給 MissionRunner。
  Nav2 啟用後、定位沒遺失時每次迴圈呼叫 CoverageFeed.update()（夾著東西時相機被擋，只記車走過的位置）。
  coverage_search:=false 只用航點檔的 viewpoints（備案）。
- 行為參數在 mission.yaml 的 approach_params_sim／_field、bridge_params_sim／_field、door_params_sim／_field
  （YAML 字串，直接當 Params 的欄位；robot:=sim 用 _sim，robot:=real 用 _field，因為馬達死區、夾爪幾何不同）；
  行為模組還沒合併時該行為是 None，走到那一步時 MissionRunner 記錄原因並送失敗事件。
"""
from __future__ import annotations

import importlib
import math
import signal
import threading
import time
import traceback
from collections import deque
from pathlib import Path

import rclpy
import yaml

import common
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Empty

from common.mission.planner import MissionProfile, TaskPlanner, TaskType, parse_start_pose
from common.mission.runner import MissionRunner
from common.mission.states import MissionMachine, MissionState
from common.safety import ArmLimits, SafetyGate
from common.types import Pose2D
from wildbot_team_ros.arm_skills import ArmSkills
from wildbot_team_ros._ros_io_math import approach_margins, nearest_distance, occupied_cells
from wildbot_team_ros.ros_io import RosIO

# repo 根目錄：PYTHONPATH 含 repo 根（D16），所以由 common 套件的位置找，不依賴安裝方式
REPO_ROOT = Path(common.__file__).resolve().parents[1]


class MissionNode:
    def __init__(self) -> None:
        self._node = rclpy.create_node("mission_node")
        p = self._declare_parameters()
        self._p = p
        log = self._node.get_logger()

        profile = MissionProfile(p["mission_profile"])
        safety = _load_yaml(_repo_path(p["safety_path"]))
        gate = SafetyGate(safety["max_v_mps"], safety["max_w_radps"], safety["stop_distance_m"])
        limits = ArmLimits({j: (math.radians(lo), math.radians(hi)) for j, (lo, hi) in safety["arm_limits_deg"].items()})

        arm_poses_path = p["arm_poses_path"] or f"configs/arm_poses_{p['robot']}.yaml"
        self._arm = ArmSkills(
            self._node, limits, _load_yaml(_repo_path(arm_poses_path)), list(p["joint_names"]),
            p["gripper_joint"], p["arm_move_time_s"], p["arm_result_timeout_s"], p["grasp_settle_s"],
            hold=_arm_hold(p),
        )
        self._lock = threading.Lock()
        self._estop = False
        # 急停先訂閱、用自己的 group：見檔頭說明
        self._node.create_subscription(Bool, "/team/estop", self._on_estop, 10,
                                       callback_group=MutuallyExclusiveCallbackGroup())
        self._spin_error: str | None = None
        self._geometry: dict | None = None
        if p["approach_margin_m"] > 0:
            if not p["held_target_offset_m"] > 0:
                raise RuntimeError("approach_margin_m > 0 需要 held_target_offset_m（夾取時目標在 base_link 前方的距離）")
            self._geometry = _load_yaml(_repo_path(p["robot_geometry_path"]))[p["robot"]]
        self._map_cells: list[tuple[float, float]] | None = None   # /team/nav_map 的佔據格（停靠點距離檢查）
        if not p["waypoints_path"]:
            raise RuntimeError("需要 waypoints_path（B 在 S03、N03 建立的 configs/waypoints_*.yaml）")
        waypoints = _load_yaml(_repo_path(p["waypoints_path"]))
        home = _pose(waypoints["home"])
        # 指定 start_pose＝這次從哪個起點開機：LOCALIZE 的初始位姿，也是 RETURN_HOME 要回的起始區（2026-12-20 實測：
        # 從北端起點出發卻回到航點檔 home（南端）不對）。沒指定就用航點檔的 home。
        # 要在建立 RosIO 之前決定：RosIO 用 home 排除已送回起始區的目標。
        start_pose = parse_start_pose(p["start_pose"])
        if start_pose is not None:
            log.info(f"起點用指定的 {start_pose}（航點檔 home {home} 不用）")
            home = start_pose
        else:
            start_pose = home
        # 空字串：依 profile 選（模擬熊貓、實車鋁罐）
        self._target_label = p["target_label"] or ("coke_can" if profile.value.startswith("field") else
                                                   "purple_panda_figure")
        self._io = RosIO(
            self._node, self._arm,
            map_frame=p["map_frame"], odom_frame=p["odom_frame"], base_frame=p["base_frame"],
            image_topic=p["image_topic"], depth_topic=p["depth_topic"], camera_info_topic=p["camera_info_topic"],
            gripper_joint=p["gripper_joint"],
            front_half_angle_rad=math.radians(p["front_half_angle_deg"]),
            rear_half_angle_rad=math.radians(p["rear_half_angle_deg"]),
            sensor_timeout_s=p["sensor_timeout_s"], detection_timeout_s=p["detection_timeout_s"],
            required_sensors=list(p["required_sensors"]),
            # 起始區（已送回的）與車前貼地的假目標：選目標（_on_target_points）與靠近（observe）都排除
            target_label=self._target_label, home_xy=(home.x, home.y), home_radius_m=p["home_radius_m"],
            near_range_m=p["near_reject_range_m"], near_min_z_m=p["near_min_z_m"],
        )
        # 問路徑長度用的規劃器與 coverage_patrol_node 相同，數值只寫在 coverage.yaml（S23）
        coverage = _load_yaml(_repo_path(p["coverage_params_path"]))
        planner_id = coverage["coverage_patrol_node"]["ros__parameters"]["path_planner_id"]
        navigator = _import("wildbot_team_ros.nav2_navigator", "Nav2Navigator", "B 的 Nav2Navigator（S03）")(
            self._node, planner_id)

        planner = self._build_planner(profile, waypoints, home)
        allowed = profile.allowed()
        memory = None
        if TaskType.GRASP_TARGET in allowed:
            memory_cls = _import("common.world", "TargetMemory", "A 的 TargetMemory（S12）")
            memory = memory_cls(p["merge_radius_m"], home, p["home_radius_m"])
        approach, bridge, door = self._build_behaviors(allowed)
        search = self._feed = None
        if TaskType.SEARCH in allowed and p["coverage_search"]:
            search, self._feed = _coverage(self._node, coverage["coverage_patrol_node"]["ros__parameters"],
                                           p["map_frame"])
            log.info("任務一搜尋用覆蓋搜尋（CoverageSearch），給不出目標時用 viewpoints")

        self._runner = MissionRunner(
            machine=MissionMachine(), planner=planner, io=self._io, navigator=navigator, arm=self._arm, gate=gate,
            start_pose=start_pose, memory=memory, approach=approach, bridge=bridge, door=door, search=search,
            localize_settle_s=p["localize_settle_s"], recovery_backup_mps=p["recovery_backup_mps"],
            recovery_backup_s=p["recovery_backup_s"], recovery_turn_radps=p["recovery_turn_radps"],
            recovery_clear_wait_s=p["recovery_clear_wait_s"],
            release_backup_mps=p["release_backup_mps"], release_backup_s=p["release_backup_s"],
            held_target_offset_m=p["held_target_offset_m"], release_radius_m=p["release_radius_m"],
            return_radius_m=p["return_radius_m"],
            start_forward_m=p["start_forward_m"], deliver_staging_m=p["deliver_staging_m"],
            deliver_blind_mps=p["deliver_blind_mps"],
            clearance=self._clearance, standoff_clearance_m=p["standoff_clearance_m"],
            approach_margins=self._approach_margins, approach_margin_m=p["approach_margin_m"],
            grasp_nav_timeout_s=p["grasp_nav_timeout_s"], deliver_blind_stop_m=p["deliver_blind_stop_m"],
            bridge_arm_pose=p["bridge_arm_pose"], home_check_s=p["home_check_s"],
            home_check_radius_m=p["home_check_radius_m"], home_check_max_retries=int(p["home_check_max_retries"]),
            initial_scan_s=p["initial_scan_s"], log=lambda msg: log.info(msg),
        )
        self._navigator = navigator
        self._memory = memory

        self._covariance: tuple[float, float] | None = None   # (x、y 變異數和, yaw 變異數)
        self._amcl_received_s = -math.inf      # 最新 /amcl_pose 收到的時間（time.monotonic）
        self._trust_amcl_after_s = math.inf    # LOCALIZE 中，比這個時間晚收到的 /amcl_pose 才算雷射比對過
        self._nomotion = self._node.create_client(Empty, "/request_nomotion_update")
        self._new_points: deque = deque(maxlen=100)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if p["standoff_clearance_m"] > 0 or p["approach_margin_m"] > 0:   # 停靠點、送回盲走、夾取方向都用
            self._node.create_subscription(OccupancyGrid, p["nav_map_topic"], self._on_nav_map, latched)
        self._state_pub = self._node.create_publisher(String, "/team/mission_state", latched)
        self._mode_pub = self._node.create_publisher(String, "/team/detector_mode", latched)
        self._cloud_pub = self._node.create_publisher(PointCloud2, "/team/target_cloud", 10)
        self._node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl_pose, 10)
        if memory is not None:
            self._node.create_subscription(PoseArray, "/team/target_points", self._on_target_points, 10)
        log.info(f"mission_profile {profile.value}，robot {p['robot']}，{p['rate_hz']} Hz")

    def _build_planner(self, profile: MissionProfile, waypoints: dict, home: Pose2D) -> TaskPlanner:
        p = self._p
        target_count = p["target_count_field"] if profile.value.startswith("field") else p["target_count_sim"]
        # 航點檔寫的是橋的兩端，不分入口出口；TaskPlanner 選任務時才用當下位姿決定（S04）
        ends = _pose(waypoints.get("bridge_end_a")), _pose(waypoints.get("bridge_end_b"))
        bridge_ends = ends if None not in ends else None
        return TaskPlanner(
            profile=profile, target_count=target_count, max_failures=p["max_failures"], min_hits=p["min_hits"],
            home=home,
            home_radius_m=p["home_radius_m"], viewpoints=[_pose(v) for v in waypoints.get("viewpoints") or []],
            bridge_ends=bridge_ends, door_front=_pose(waypoints.get("door_front")),
            standoff_m=p["standoff_m"], deliver=_pose(waypoints.get("deliver")),
        )

    def _build_behaviors(self, allowed: set[TaskType]) -> tuple:
        """這個 profile 用得到的 (TargetApproach, BridgeCrossing, DoorOpening)；用不到的是 None。"""
        p, log = self._p, self._node.get_logger()
        approach = bridge = door = None
        suffix = "sim" if p["robot"] == "sim" else "field"
        if TaskType.GRASP_TARGET in allowed:
            approach = _behavior("common.behaviors.target_approach", "TargetApproach", "ApproachParams",
                                 p[f"approach_params_{suffix}"], log)
        if TaskType.BRIDGE in allowed:
            bridge = _behavior("common.behaviors.bridge", "BridgeCrossing", "BridgeParams",
                               p[f"bridge_params_{suffix}"], log)
        if TaskType.DOOR in allowed:
            door = _behavior("common.behaviors.door", "DoorOpening", "DoorParams", p[f"door_params_{suffix}"], log)
        return approach, bridge, door

    def _declare_parameters(self) -> dict:
        defaults = {
            "robot": "sim",
            "mission_profile": "sim_task2",
            "rate_hz": 10.0,
            "safety_path": "configs/safety.yaml",
            "coverage_params_path": "ros2/wildbot_team_ros/config/coverage.yaml",   # path_planner_id 與覆蓋搜尋參數
            "coverage_search": True,              # 任務一 SEARCH 用覆蓋搜尋（S23）；false 只用 viewpoints
            "arm_poses_path": "",                 # 空字串：configs/arm_poses_<robot>.yaml
            "start_pose": "",                     # 空字串＝LOCALIZE 用 home；"x,y,yaw_deg" 寫死開機位姿（起點不只一個時）
            "waypoints_path": "",                 # 必填：configs/waypoints_sim_*.yaml 或 waypoints_field.yaml
            "map_frame": "map", "odom_frame": "odom", "base_frame": "base_link",
            "image_topic": "/camera/color/image_raw/compressed",   # 待確認：E01
            "depth_topic": "/camera/depth/image_raw",              # 待確認：E01、S16
            "camera_info_topic": "/camera/color/camera_info",      # 待確認：E01
            "required_sensors": ["scan", "image", "depth", "camera_info", "joint_states", "tf"],
            "joint_names": ["arm_1_joint", "arm_2_joint", "gripper_joint"],
            "gripper_joint": "gripper_joint",
            "front_half_angle_deg": 20.0, "rear_half_angle_deg": 20.0,
            "sensor_timeout_s": 2.0, "detection_timeout_s": 0.5,
            "arm_move_time_s": 2.0, "arm_result_timeout_s": 10.0, "grasp_settle_s": 1.0,
            "arm_hold_current": False, "arm_settle_tol_deg": 0.25, "arm_settle_count": 3,
            "arm_settle_poll_s": 0.25, "arm_settle_timeout_s": 5.0, "arm_hold_move_time_s": 0.5,
            "arm_hold_regrip_delay_s": 3.0,
            "target_count_sim": 1, "target_count_field": 5, "max_failures": 2, "min_hits": 3,
            "home_radius_m": 0.5, "standoff_m": 0.6, "merge_radius_m": 0.15, "target_label": "",
            "localized_xy_var_m2": 0.05, "localized_yaw_var_rad2": 0.05,
            "lost_xy_var_m2": 0.5, "lost_yaw_var_rad2": 0.5,
            "localize_settle_s": 2.0, "nomotion_delay_s": 0.5, "nomotion_period_s": 1.0,
            "recovery_backup_mps": 0.1, "recovery_backup_s": 1.0, "recovery_turn_radps": 0.3,
            "recovery_clear_wait_s": 0.0,         # RECOVERY 清除 costmap 後停車等多久；0＝不清（見 MissionRunner）
            "release_backup_mps": 0.1, "release_backup_s": 1.5,
            "held_target_offset_m": 0.0,          # 夾著時目標在 base_link 前方的距離；0＝停用（見 MissionRunner）
            "release_radius_m": 0.0,              # 送回時目標離 home 這麼近就放下（held_target_offset_m > 0 才有用）
            "return_radius_m": 0.0,               # RETURN_HOME 時車離 home 這麼近就算到，不等朝向；0＝等 Nav2 抵達
            "start_forward_m": 0.0,               # 開場先往前（見 MissionRunner）；0＝不做
            "deliver_staging_m": 0.0,             # 送回先到 home 外這麼遠的集合點再盲走；0＝照舊開往 home
            "deliver_blind_mps": 0.0,
            "standoff_clearance_m": 0.0,          # GRASP_TARGET 停靠點離 /team/nav_map 障礙物至少這麼遠；0＝不檢查
            "approach_margin_m": 0.0,             # 夾取方向：比較整段路的車身與夾爪餘裕；0＝不做
            "robot_geometry_path": "ros2/wildbot_team_ros/config/robot_geometry.yaml",
            "grasp_nav_timeout_s": 0.0,           # 去停靠點超過這麼久 → NAV_FAILED；0＝只靠 NAVIGATE 狀態逾時
            "deliver_blind_stop_m": 0.0,          # 送回盲走時雷射前方 ≤ 這個值就不前進；0＝不看
            "nav_map_topic": "/team/nav_map",     # 規劃用的地圖（navigation.launch.py）
            "near_reject_range_m": 0.0,           # 離 base_link 這麼近、高度低於 near_min_z_m 的目標當假的；0＝停用
            "near_min_z_m": 0.0,
            "bridge_arm_pose": "",
            "home_check_s": 0.0, "home_check_radius_m": 0.0, "home_check_max_retries": 0,
            "initial_scan_s": 0.0,                # 任務一開場第一次 SELECT_TASK 停著等偵測的上限；0＝不等
            "target_cloud_z_m": 0.05,
            "approach_params_sim": "", "approach_params_field": "",
            "bridge_params_sim": "", "bridge_params_field": "",
            "door_params_sim": "", "door_params_field": "",
        }
        return {name: self._node.declare_parameter(name, value).value for name, value in defaults.items()}

    # ------------------------------------------------------------------ 執行

    def run(self) -> int:
        executor = MultiThreadedExecutor()
        executor.add_node(self._node)
        spinner = threading.Thread(target=self._spin, args=(executor,), daemon=True)
        spinner.start()
        log = self._node.get_logger()
        period = 1.0 / self._p["rate_hz"]
        last_state = None
        last_mode = None
        last_missing_log = 0.0
        nav_active = False
        localize_entered_s = None
        last_nomotion_s = -math.inf
        code = 0
        try:
            next_tick = time.monotonic()
            while rclpy.ok():
                if not spinner.is_alive() and rclpy.ok():
                    raise RuntimeError(f"executor 執行緒已結束，收不到 /team/estop 與感測器：{self._spin_error}")
                now = time.monotonic()
                missing = self._io.missing_sensors()
                if missing and now - last_missing_log > 5.0 and last_state in (None, MissionState.INIT):
                    log.info(f"等待感測器：{missing}")
                    last_missing_log = now
                self._drain_points()
                localizing = last_state is MissionState.LOCALIZE and localize_entered_s is not None \
                    and now - localize_entered_s >= self._p["nomotion_delay_s"]
                # 回起始區到達核對：停車後也請 AMCL 原地更新（MissionRunner.checking_home）
                if (localizing or self._runner.checking_home) \
                        and now - last_nomotion_s >= self._p["nomotion_period_s"]:
                    self._request_nomotion(now)
                    last_nomotion_s = now
                localized, lost = self._localization(last_state is MissionState.LOCALIZE)
                with self._lock:
                    estop = self._estop
                if not nav_active and last_state is MissionState.LOCALIZE and localized and not estop:
                    log.info("定位已收斂，等 Nav2 啟用（bt_navigator）")
                    self._io.stop()
                    self._navigator.wait_until_active()
                    nav_active = True
                    log.info("Nav2 已啟用")
                    now = time.monotonic()
                if self._feed is not None and nav_active and not lost:
                    self._feed.update(camera_in_view=not self._arm.holding())
                state = self._runner.tick(now, not missing, localized, lost, estop)
                if state is not last_state:
                    if state is MissionState.LOCALIZE:
                        # tick 剛送了初始位姿：之前的共變異數與 no-motion 請求都不算
                        localize_entered_s = time.monotonic()
                        last_nomotion_s = -math.inf
                        with self._lock:
                            self._trust_amcl_after_s = math.inf
                    self._state_pub.publish(String(data=state.name))
                    last_state = state
                mode = "door" if state is MissionState.OPEN_DOOR else "targets"
                if mode != last_mode:
                    self._mode_pub.publish(String(data=mode))
                    last_mode = mode
                self._publish_cloud()
                if state is MissionState.DONE:
                    log.info("任務結束（DONE）")
                    break
                next_tick += period
                delay = next_tick - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    next_tick = time.monotonic()   # 落後（例如手臂動作卡住）就不補拍
        except KeyboardInterrupt:
            log.info("收到 Ctrl+C，停車")
            code = 130
        except Exception as error:
            log.error(f"任務迴圈例外，停車：{error}")
            raise
        finally:
            self._shutdown()
            executor.shutdown(timeout_sec=1.0)
        return code

    def _spin(self, executor: MultiThreadedExecutor) -> None:
        """背景執行緒：callback 的例外會讓 executor.spin() 結束，記下來給主迴圈停車用。"""
        try:
            executor.spin()
        except Exception:  # noqa: BLE001 — 由主迴圈停車並以非 0 結束
            self._spin_error = traceback.format_exc()
            self._node.get_logger().error(f"executor 執行緒例外，任務會停車結束：\n{self._spin_error}")

    def _shutdown(self) -> None:
        self._arm._set_abort(True)
        canceller = threading.Thread(target=self._cancel_navigation, daemon=True)
        canceller.start()
        # Nav2 收到取消前仍可能發布速度：0.5 s 內持續送零速蓋過去
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            self._io.stop()
            time.sleep(0.05)
        canceller.join(timeout=1.0)
        self._io.stop()

    def _cancel_navigation(self) -> None:
        try:
            self._navigator.cancel()
        except Exception as error:  # noqa: BLE001 — 結束時盡量停，不讓取消失敗蓋掉停車
            self._node.get_logger().warning(f"取消導航失敗：{error}")

    # ------------------------------------------------------------------ callback

    def _on_estop(self, msg: Bool) -> None:
        with self._lock:
            changed = self._estop != bool(msg.data)
            self._estop = bool(msg.data)
        if changed:
            self._node.get_logger().warning(f"收到 /team/estop {bool(msg.data)}")
        self._arm._set_abort(bool(msg.data))   # 手臂動作卡住迴圈時也要能停

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        c = msg.pose.covariance
        with self._lock:
            self._covariance = (c[0] + c[7], c[35])
            self._amcl_received_s = time.monotonic()

    def _request_nomotion(self, now_s: float) -> None:
        if not self._nomotion.service_is_ready():
            self._node.get_logger().warning("AMCL 的 /request_nomotion_update 還沒就緒", throttle_duration_sec=5.0)
            return
        self._nomotion.call_async(Empty.Request())   # 不等回應：AMCL 收到後下一次掃描就更新並發布 /amcl_pose
        with self._lock:
            self._trust_amcl_after_s = min(self._trust_amcl_after_s, now_s)

    def _on_nav_map(self, msg: OccupancyGrid) -> None:
        info = msg.info
        cells = occupied_cells(msg.data, info.width, info.height, info.resolution,
                               info.origin.position.x, info.origin.position.y)
        self._map_cells = cells
        self._node.get_logger().info(f"{self._p['nav_map_topic']}：{len(cells)} 個佔據格（停靠點距離檢查用）")

    def _clearance(self, goal: Pose2D) -> float | None:
        """停靠點離規劃地圖障礙物的距離；地圖還沒收到回 None（不檢查）。"""
        cells = self._map_cells
        return None if cells is None else nearest_distance(cells, goal.x, goal.y)

    def _approach_margins(self, target: Pose2D, yaw: float, start_m: float) -> tuple[float, float] | None:
        """從 yaw 方向靠近目標時（車身, 夾爪）離規劃地圖障礙物的距離；地圖還沒收到回 None（不檢查）。"""
        if self._map_cells is None or self._geometry is None:
            return None
        g, near = self._geometry, start_m + 0.5     # 0.5 m：車尾到停靠點 0.2 m ＋比較餘裕用的距離
        cells = [(x, y) for x, y in self._map_cells if abs(x - target.x) <= near and abs(y - target.y) <= near]
        return approach_margins(cells, (target.x, target.y), yaw, start_m, self._p["held_target_offset_m"],
                                g["chassis_front_m"], g["body_rear_m"], max(g["body_left_m"], g["body_right_m"]),
                                g["body_front_m"], g["gripper_half_width_m"])

    def _on_target_points(self, msg: PoseArray) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # 起始區與車前貼地的假目標不進 TargetMemory；規則和靠近時（RosIO.observe）同一個
        points = [Pose2D(p.position.x, p.position.y, 0.0) for p in msg.poses
                  if not self._io._rejected(p.position, msg.header)]
        self._new_points.append((stamp, points))

    def _drain_points(self) -> None:
        while self._new_points:
            stamp, points = self._new_points.popleft()
            # 夾著東西時，相機看到的爪上目標不建成新目標（2026-12-20 實車）
            self._memory.update(self._target_label, points, stamp, ignore_near=self._runner.held_target_position())

    def _localization(self, localizing: bool) -> tuple[bool, bool]:
        with self._lock:
            cov = self._covariance
            scan_matched = self._amcl_received_s > self._trust_amcl_after_s
        if cov is None:
            return False, False
        xy, yaw = cov
        localized = xy <= self._p["localized_xy_var_m2"] and yaw <= self._p["localized_yaw_var_rad2"]
        if localizing and not scan_matched:
            localized = False
        lost = xy > self._p["lost_xy_var_m2"] or yaw > self._p["lost_yaw_var_rad2"]
        return localized, lost

    def _publish_cloud(self) -> None:
        header = Header(frame_id=self._p["map_frame"], stamp=self._node.get_clock().now().to_msg())
        z = self._p["target_cloud_z_m"]
        points = [(p.x, p.y, z) for p in self._runner.target_cloud()]
        self._cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points))


# ---------------------------------------------------------------------- 工具

def _coverage(node, c: dict, map_frame: str):
    """CoverageSearch 與 CoverageFeed（S23）；參數和 coverage_patrol_node 相同（D23）。"""
    from common.coverage import CoveragePlanner, CoverageSearch
    from wildbot_team_ros.coverage_feed import CoverageFeed

    planner = CoveragePlanner(c["view_radius_m"], c["min_gain_m2"], c["candidate_spacing_m"], c["max_cost"],
                              c["min_face_cells"], view_min_m=c["view_min_m"], driven_radius_m=c["driven_radius_m"],
                              visited_radius_m=c["visited_radius_m"], visited_weight=c["visited_weight"])
    search = CoverageSearch(planner)
    # 車的位置用 coverage.yaml 的 base_frame（旋轉中心），和建圖巡邏記「走過」的點一致
    feed = CoverageFeed(node, search, map_frame=map_frame, base_frame=c["base_frame"],
                        camera_info_topic=c["camera_info_topic"])
    return search, feed


def _repo_path(path: str) -> Path:
    p = Path(path)
    return p if p.is_absolute() else REPO_ROOT / p


def _load_yaml(path: Path) -> dict:
    if not path.is_file():
        raise FileNotFoundError(f"找不到設定檔 {path}")
    return yaml.safe_load(path.read_text(encoding="utf-8")) or {}


def _pose(entry) -> Pose2D | None:
    if entry is None:
        return None
    return Pose2D(float(entry["x"]), float(entry["y"]), math.radians(float(entry["yaw_deg"])))


def _import(module: str, name: str, what: str):
    try:
        return getattr(importlib.import_module(module), name)
    except (ImportError, AttributeError) as error:
        raise RuntimeError(f"需要 {what}，目前沒有 {module}.{name}：{error}") from error


def _behavior(module: str, cls_name: str, params_name: str, params_yaml: str, log):
    try:
        mod = importlib.import_module(module)
    except ImportError:
        log.warning(f"{module} 還沒有，{cls_name} 走到時會失敗")
        return None
    if not params_yaml:
        raise RuntimeError(f"{cls_name} 需要 mission.yaml 的參數（{params_name} 的欄位）")
    params = getattr(mod, params_name)(**yaml.safe_load(params_yaml))
    return getattr(mod, cls_name)(params)


def _arm_hold(p: dict) -> dict | None:
    """mission.yaml 的 arm_hold_* → ArmSkills 的 hold 設定；arm_hold_current false 時不 hold（模擬）。"""
    if not p["arm_hold_current"]:
        return None
    return {
        "settle_tol_rad": math.radians(p["arm_settle_tol_deg"]), "settle_count": int(p["arm_settle_count"]),
        "poll_s": p["arm_settle_poll_s"], "timeout_s": p["arm_settle_timeout_s"],
        "move_time_s": p["arm_hold_move_time_s"], "regrip_delay_s": p["arm_hold_regrip_delay_s"],
    }


def _raise_keyboard_interrupt(_signum, _frame) -> None:
    raise KeyboardInterrupt


def main(args=None) -> int:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # SIGTERM（launch 結束時）也走同一條停車路徑
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    node = None
    try:
        node = MissionNode()
        return node.run()
    except KeyboardInterrupt:
        return 130
    finally:
        if node is not None:
            node._node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
