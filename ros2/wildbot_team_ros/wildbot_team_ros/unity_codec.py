"""Unity 本機測試橋接腳本的訊息格式 ↔ ROS 慣例的換算（S01；IMU 與開迴路 odom 為 S15）。

純 Python，不 import rclpy，可在沒有 ROS 的環境做單元測試。
只給 UnityBridgeNode 使用；模擬與實車的差異只放在這一層（類別圖 class_unity.puml）。

座標慣例：
- Unity：左手座標、y 朝上、z 朝前、x 朝右；繞 y 軸正轉是由上往下看的順時針（往右轉）。
- ROS（REP 103）：右手座標、x 朝前、y 朝左、z 朝上；yaw 逆時針為正。
- 平面換算：x_ros = z_unity、y_ros = -x_unity；Unity 的偏航角 a（度）對應 ROS 的 -a。

Unity 端格式來源：unity_patch/Assets/Scripts/ 的 StudentWheelRosbridge.cs、
StudentLidarBridge.cs、StudentArmBridge.cs、StudentCameraBridge.cs（S16 深度）。
"""
from __future__ import annotations

import base64
import math
import random
from dataclasses import dataclass, replace
from pathlib import Path

import cv2
import numpy as np
import yaml

# StudentWheelRosbridge.cs 的 fullScaleWheelSpeed：四輪數值 500 = 控制器滿速。
UNITY_WHEEL_FULL_SCALE = 500.0
# StudentArmBridge.cs 的 BeginControl 會把偏移夾在 ±150°。
UNITY_ARM_OFFSET_LIMIT_DEG = 150.0
# StudentArmBridge.cs 的 BeginControl 依序處理的四個 Unity 關節；
# axis1、axis2 各一個，gripper 一個值同時驅動兩片夾爪。
UNITY_ARM_AXES = ("axis1", "axis2", "gripper")
_UNITY_RESULT_INDEX = {"axis1": 0, "axis2": 1, "gripper": 2}


def _wrap_pi(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def _camera_optical_quaternion(pitch_rad: float) -> tuple[float, float, float, float]:
    """base_link → 相機光學座標系（REP 103：z 朝前、x 朝右、y 朝下）的旋轉 (x, y, z, w)。

    pitch_rad 為正＝相機往下俯。先繞 base_link 的 y 軸轉 pitch（車體座標的相機），
    再接上車體座標 → 光學座標的固定旋轉 (-0.5, 0.5, -0.5, 0.5)。
    """
    s, c = math.sin(pitch_rad / 2.0), math.cos(pitch_rad / 2.0)
    ax, ay, az, aw = 0.0, s, 0.0, c          # 繞 y 轉 pitch
    bx, by, bz, bw = -0.5, 0.5, -0.5, 0.5    # 車體座標 → 光學座標
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


@dataclass
class UnityImu:
    """S15：兩次 LiDAR 掃描之間 Unity 物理步的平均角速度與比力，已換成 imu_link 的 ROS 慣例。

    imu_link 與 base_link 方向相同（x 前、y 左、z 上）；linear_acceleration_mps2 是比力，
    靜止時 z ≈ +9.81（與實體加速度計相同）。window_s 是這段平均涵蓋的 Unity 物理時間。
    """

    angular_velocity_radps: tuple[float, float, float]
    linear_acceleration_mps2: tuple[float, float, float]
    window_s: float


@dataclass
class UnityScan:
    """一次 Unity LiDAR 掃描換成 ROS LaserScan 慣例後的內容（雷射座標系）。"""

    angle_min_rad: float
    angle_increment_rad: float
    range_min_m: float
    range_max_m: float
    ranges_m: list[float]
    # base_link 在 Unity odom 座標系的位姿 (x, y, yaw)，SI 單位；Unity 沒有 odom 時為 None。
    odom_pose: tuple[float, float, float] | None
    # S15：Unity 端有送 IMU 欄位時才有；舊版 unity_patch 為 None。
    imu: UnityImu | None = None


def _unity_vector_to_ros(x_u: float, y_u: float, z_u: float) -> tuple[float, float, float]:
    """Unity 車體座標（x 右、y 上、z 前，左手）的一般向量 → ROS（x 前、y 左、z 上）。"""
    return (z_u, -x_u, y_u)


def _unity_angular_to_ros(x_u: float, y_u: float, z_u: float) -> tuple[float, float, float]:
    """角速度是軸向量：左手座標換右手座標時，除了換軸還要整體變號。

    例：Unity 繞 +y 轉（由上往下看順時針，往右轉）→ ROS 的 z 角速度為負。
    """
    x, y, z = _unity_vector_to_ros(x_u, y_u, z_u)
    return (-x, -y, -z)


class UnityCodec:
    """輪速指令與 LiDAR／odom 訊息的換算。

    full_scale_linear_mps、full_scale_angular_radps 是四輪數值 500 時的車速，
    要在 Unity 實測標定（S01 驗收條件）；轉向相反時把 full_scale_angular_radps 設成負值。
    laser_x_m 是雷射在 base_link 前方的距離（Unity 的 odom 給的是雷射的位置）。
    """

    def __init__(self, full_scale_linear_mps: float, full_scale_angular_radps: float,
                 laser_x_m: float = 0.0) -> None:
        self.full_scale_linear_mps = full_scale_linear_mps
        self.full_scale_angular_radps = full_scale_angular_radps
        self.laser_x_m = laser_x_m

    def _wheel_fractions(self, linear_mps: float, angular_radps: float) -> tuple[float, float]:
        if not (math.isfinite(linear_mps) and math.isfinite(angular_radps)):
            raise ValueError(f"速度要是有限值，收到 {linear_mps}、{angular_radps}")
        if self.full_scale_linear_mps <= 0.0 or self.full_scale_angular_radps == 0.0:
            raise ValueError("輪速尚未標定：full_scale_linear_mps 要 > 0、"
                             "full_scale_angular_radps 不可為 0（S01 標定）")
        forward = linear_mps / self.full_scale_linear_mps
        turn = -angular_radps / self.full_scale_angular_radps
        left = forward + turn
        right = forward - turn
        peak = max(abs(left), abs(right))
        if peak > 1.0:
            left /= peak
            right /= peak
        return left, right

    def sent_velocity(self, linear_mps: float, angular_radps: float) -> tuple[float, float]:
        """wheel_command 實際送給 Unity 的車速（超出滿速時等比例縮小後），SI 單位。

        S15 的開迴路 odom 用它累加，模擬實車控制器依指令推算 odom。
        """
        left, right = self._wheel_fractions(linear_mps, angular_radps)
        forward = (left + right) / 2.0
        turn = (left - right) / 2.0
        return forward * self.full_scale_linear_mps, -turn * self.full_scale_angular_radps

    def wheel_command(self, linear_mps: float, angular_radps: float) -> dict:
        """把車速換成 Unity /wheel_speed 的 JSON 物件（未序列化）。

        Unity 端：left = (s0 + s2) / 2 / 500、right = (s1 + s3) / 2 / 500，
        SetRemoteDrive(forward = (left + right) / 2, turn = (left - right) / 2)；
        turn 為正時往右轉，所以 ROS 的逆時針（正 angular）要給負的 turn。
        超出滿速時左右輪等比例縮小，保持轉彎半徑。
        """
        left, right = self._wheel_fractions(linear_mps, angular_radps)
        left_raw = left * UNITY_WHEEL_FULL_SCALE
        right_raw = right * UNITY_WHEEL_FULL_SCALE
        return {
            "op": "publish",
            "topic": "/wheel_speed",
            "msg": {"data": [left_raw, right_raw, left_raw, right_raw]},
        }

    def parse_scan(self, msg: dict) -> UnityScan:
        """把 /student/lidar/scan 的 msg 換成 ROS 慣例。

        Unity 第 i 條射線的偏航角是 angleStartDegrees + i * angleStepDegrees（順時針為正），
        換成 ROS 是逆時針為正，所以陣列要反轉順序，讓角度遞增。
        hits 為 false 的射線沒打到東西，依 REP 117 填 +inf。
        只讀 odom 開頭的欄位；掃描器位置欄位是 Unity 真值，依決策 D12 不得進入控制迴路，這裡不讀。
        """
        ranges = [float(r) for r in msg["ranges"]]
        hits = [bool(h) for h in msg.get("hits", [True] * len(ranges))]
        count = len(ranges)
        if count == 0 or len(hits) != count:
            raise ValueError(f"LiDAR 訊息長度不一致：ranges={count}、hits={len(hits)}")
        start_deg = float(msg["angleStartDegrees"])
        step_deg = float(msg["angleStepDegrees"])
        if step_deg <= 0.0:
            raise ValueError(f"angleStepDegrees 要 > 0，收到 {step_deg}")

        # Unity 射線 i 的 ROS 角度 = -(start + i*step)。依 ROS 角度遞增重排：
        # 第 k 個輸出的 ROS 角度 = -(start + (count-1)*step) + k*step，對應 Unity 的 i = count-1-k。
        ordered = []
        for k in range(count):
            i = count - 1 - k
            ordered.append(ranges[i] if hits[i] else math.inf)
        angle_min = math.radians(-(start_deg + (count - 1) * step_deg))

        odom_pose = None
        if msg.get("odomAvailable"):
            odom_pose = self._base_pose_from_laser(
                float(msg["odomX"]), float(msg["odomZ"]),
                float(msg["odomForwardX"]), float(msg["odomForwardZ"]))

        return UnityScan(
            angle_min_rad=angle_min,
            angle_increment_rad=math.radians(step_deg),
            range_min_m=float(msg["minRange"]),
            range_max_m=float(msg["maxRange"]),
            ranges_m=ordered,
            odom_pose=odom_pose,
            imu=self._parse_imu(msg),
        )

    @staticmethod
    def _parse_imu(msg: dict) -> UnityImu | None:
        """S15：讀 StudentLidarBridge.cs 的 imu 欄位（Unity 車體座標、rad/s、m/s²）。"""
        if not msg.get("imuAvailable"):
            return None
        window = float(msg["imuWindowSeconds"])
        if not (window > 0.0 and math.isfinite(window)):
            raise ValueError(f"imuWindowSeconds 要 > 0，收到 {window}")
        gyro = [float(msg[k]) for k in ("imuGyroX", "imuGyroY", "imuGyroZ")]
        accel = [float(msg[k]) for k in ("imuAccelX", "imuAccelY", "imuAccelZ")]
        if not all(math.isfinite(v) for v in gyro + accel):
            raise ValueError(f"IMU 欄位有非有限值：gyro={gyro}、accel={accel}")
        return UnityImu(
            angular_velocity_radps=_unity_angular_to_ros(*gyro),
            linear_acceleration_mps2=_unity_vector_to_ros(*accel),
            window_s=window,
        )

    def _base_pose_from_laser(self, x_u: float, z_u: float,
                              forward_x_u: float, forward_z_u: float) -> tuple[float, float, float]:
        if forward_x_u == 0.0 and forward_z_u == 0.0:
            raise ValueError("odom 的前方向量長度為 0")
        laser_x = z_u
        laser_y = -x_u
        yaw = math.atan2(-forward_x_u, forward_z_u)
        base_x = laser_x - self.laser_x_m * math.cos(yaw)
        base_y = laser_y - self.laser_x_m * math.sin(yaw)
        return (base_x, base_y, _wrap_pi(yaw))

    def parse_depth(self, msg: dict) -> np.ndarray | None:
        """把 /student/camera/image 的深度欄位換成 uint16 深度影像（mm，0＝無效，第 0 列在上）。

        Unity 端（StudentCameraBridge.cs，S16）在同一則訊息裡加：
        depthFormat＝"png16"、depthWidth、depthHeight、depthData（16-bit 灰階 PNG 的 base64）。
        值是沿光軸的距離（z，不是射線長度），單位 mm，沒打到東西是 0。
        沒有 depthFormat 時回傳 None（Unity 還沒套用 S16 的 unity_patch）。
        """
        fmt = msg.get("depthFormat")
        if not fmt:
            return None
        if fmt != "png16":
            raise ValueError(f"不支援的 depthFormat：{fmt}")
        width, height = int(msg["depthWidth"]), int(msg["depthHeight"])
        raw = np.frombuffer(base64.b64decode(msg["depthData"]), dtype=np.uint8)
        if raw.size == 0:
            raise ValueError("深度 PNG 是空的")
        try:
            image = cv2.imdecode(raw, cv2.IMREAD_UNCHANGED)
        except cv2.error as error:  # 例外不能逃出 _poll，否則整個橋接節點結束
            raise ValueError(f"深度 PNG 無法解碼：{error}") from error
        if image is None:
            raise ValueError("深度 PNG 無法解碼")
        if image.dtype != np.uint16 or image.ndim != 2:
            raise ValueError(f"深度 PNG 要是 16-bit 單通道，收到 {image.dtype}、shape {image.shape}")
        if image.shape != (height, width):
            raise ValueError(f"深度影像大小 {image.shape[1]}x{image.shape[0]} 與欄位 {width}x{height} 不符")
        return image


class DepthNoiseModel:
    """模擬實車深度相機的雜訊與有效範圍（S16），套在 Unity 的理想深度上。

    - 雜訊：高斯，標準差 noise_coeff_per_m * z²（z 單位 m；立體視覺誤差隨距離平方成長）。
    - z < min_m 或 z > max_m 的像素（加雜訊之後判斷）回傳 0，與實車驅動程式相同；原本是 0 的維持 0。
    數值寫在 config/unity_bridge_sim.yaml；來源見該檔註解。
    """

    def __init__(self, min_m: float, max_m: float, noise_coeff_per_m: float,
                 seed: int | None = None) -> None:
        if not (0.0 <= min_m < max_m):
            raise ValueError(f"深度範圍要 0 ≤ min_m < max_m，收到 {min_m}、{max_m}")
        if max_m * 1000.0 > np.iinfo(np.uint16).max:
            raise ValueError(f"max_m {max_m} 超出 uint16 mm 可表示的範圍")
        if noise_coeff_per_m < 0.0:
            raise ValueError(f"noise_coeff_per_m 不可為負，收到 {noise_coeff_per_m}")
        self.min_m = min_m
        self.max_m = max_m
        self.noise_coeff_per_m = noise_coeff_per_m
        self._rng = np.random.default_rng(seed)

    def apply(self, depth_mm: np.ndarray) -> np.ndarray:
        if depth_mm.dtype != np.uint16:
            raise ValueError(f"depth_mm 要是 uint16，收到 {depth_mm.dtype}")
        z = depth_mm.astype(np.float64) / 1000.0
        valid = depth_mm > 0
        if self.noise_coeff_per_m > 0.0:
            z = z + self._rng.standard_normal(z.shape) * (self.noise_coeff_per_m * z * z)
        valid &= (z >= self.min_m) & (z <= self.max_m)
        out = np.zeros(depth_mm.shape, dtype=np.uint16)
        out[valid] = np.rint(z[valid] * 1000.0).astype(np.uint16)
        return out


class ImuNoiseModel:
    """S15：在 Unity 的理想 IMU 值上加白雜訊與固定零偏，接近 CMP10A。

    零偏在建構時每軸抽一次（常態分布，標準差 *_bias_std），之後固定；
    每筆量測再加獨立的白雜訊（標準差 *_noise_std）。數值寫在 config/unity_bridge_sim.yaml。
    seed 給整數時結果可重現（單元測試用）。
    """

    def __init__(self, gyro_noise_std_radps: float, gyro_bias_std_radps: float,
                 accel_noise_std_mps2: float, accel_bias_std_mps2: float,
                 seed: int | None = None) -> None:
        for name, value in (("gyro_noise_std_radps", gyro_noise_std_radps),
                            ("gyro_bias_std_radps", gyro_bias_std_radps),
                            ("accel_noise_std_mps2", accel_noise_std_mps2),
                            ("accel_bias_std_mps2", accel_bias_std_mps2)):
            if not (value >= 0.0 and math.isfinite(value)):
                raise ValueError(f"{name} 要是 ≥ 0 的有限值，收到 {value}")
        self._rng = random.Random(seed)
        self.gyro_noise_std_radps = gyro_noise_std_radps
        self.accel_noise_std_mps2 = accel_noise_std_mps2
        self.gyro_bias_radps = tuple(self._rng.gauss(0.0, gyro_bias_std_radps) for _ in range(3))
        self.accel_bias_mps2 = tuple(self._rng.gauss(0.0, accel_bias_std_mps2) for _ in range(3))

    def apply(self, imu: UnityImu) -> UnityImu:
        gyro = tuple(v + b + self._rng.gauss(0.0, self.gyro_noise_std_radps)
                     for v, b in zip(imu.angular_velocity_radps, self.gyro_bias_radps))
        accel = tuple(v + b + self._rng.gauss(0.0, self.accel_noise_std_mps2)
                      for v, b in zip(imu.linear_acceleration_mps2, self.accel_bias_mps2))
        return UnityImu(angular_velocity_radps=gyro, linear_acceleration_mps2=accel,
                        window_s=imu.window_s)


class CommandedOdometry:
    """S15：sim_odom:=commanded 的開迴路 odom，只依送出的車速累加位姿。

    模擬實車上游 /base_controller/odom（沒有編碼器回授，決策 D03）：車被門擋住或打滑時仍照指令累加。
    位姿 (x, y, yaw) 在 odom 座標系，SI 單位；起點為 (0, 0, 0)。
    """

    def __init__(self) -> None:
        self.pose: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.linear_mps = 0.0
        self.angular_radps = 0.0

    def set_command(self, linear_mps: float, angular_radps: float) -> None:
        if not (math.isfinite(linear_mps) and math.isfinite(angular_radps)):
            raise ValueError(f"速度要是有限值，收到 {linear_mps}、{angular_radps}")
        self.linear_mps = linear_mps
        self.angular_radps = angular_radps

    def step(self, dt_s: float) -> tuple[float, float, float]:
        """以目前指令前進 dt_s 秒（等速圓弧的精確積分），回傳新位姿。"""
        if not (dt_s >= 0.0 and math.isfinite(dt_s)):
            raise ValueError(f"dt_s 要是 ≥ 0 的有限值，收到 {dt_s}")
        x, y, yaw = self.pose
        v, w = self.linear_mps, self.angular_radps
        dyaw = w * dt_s
        if abs(dyaw) < 1e-9:
            x += v * dt_s * math.cos(yaw)
            y += v * dt_s * math.sin(yaw)
            self.pose = (x, y, yaw)
            return self.pose
        radius = v / w
        x += radius * (math.sin(yaw + dyaw) - math.sin(yaw))
        y -= radius * (math.cos(yaw + dyaw) - math.cos(yaw))
        self.pose = (x, y, _wrap_pi(yaw + dyaw))
        return self.pose


class ImuHeadingOdometry:
    """sim_odom:=imu_heading（決策 D18）：位置用 Unity 物理里程，航向累加 IMU 轉角。

    Unity 里程的航向是指令轉角累加，轉身被牆推開時看不到；IMU 轉角（角速度 × Unity 時間窗）看得到，
    而且不經 ROS 時鐘。Unity 里程的位置是根物件位置（世界座標速度積分，方向本來就對），base_link 離根物件
    約 0.35 m，Unity 用它自己的指令航向轉這段偏移；這裡改用 IMU 航向轉。位姿 (x, y, yaw)，odom 座標系，SI。
    """

    def __init__(self, root_to_base_m: tuple[float, float], distance_scale: float = 1.0) -> None:
        if not (math.isfinite(distance_scale) and distance_scale > 0.0):
            raise ValueError(f"distance_scale 要是正的有限值，收到 {distance_scale}")
        self.root_to_base_m = root_to_base_m  # 車體座標（x 前、y 左）
        # S18：Unity 根物件每次的位移乘上這個比例再累加（1.0＝不加誤差）；模擬輪子打滑或輪徑誤差。
        self.distance_scale = distance_scale
        self.pose: tuple[float, float, float] | None = None
        self._unity_root: tuple[float, float] | None = None  # 上次 Unity 根物件位置（odom 座標）
        self._root: tuple[float, float] | None = None        # 累加後的根物件位置（含比例誤差）
        self._heading_error_rad = 0.0                         # S18：累加的 IMU 雜訊轉角

    def reset(self) -> None:
        self.pose = None
        self._unity_root = None
        self._root = None
        self._heading_error_rad = 0.0

    def _root_from_base(self, x: float, y: float, yaw: float) -> tuple[float, float]:
        forward, left = self.root_to_base_m
        c, s = math.cos(yaw), math.sin(yaw)
        return (x - (c * forward - s * left), y - (s * forward + c * left))

    def step(self, unity_pose: tuple[float, float, float], turned_rad: float,
             turn_noise_rad: float = 0.0) -> tuple[float, float, float]:
        """unity_pose 是這次掃描的 Unity 里程位姿，turned_rad 是上次掃描到現在的 IMU 轉角（無雜訊）。

        Unity 的 base_link 位置＝根物件位置＋以 Unity 指令航向轉的偏移；先還原根物件位置，
        位移乘上 distance_scale、再轉過累加的雜訊轉角後累加，最後用 IMU 航向把偏移轉回 base_link。
        S18：turn_noise_rad 是這段 IMU 雜訊與零偏造成的轉角，累加進航向，並讓之後的位移跟著偏轉，
        航向誤差才會像實車一樣隨距離變成橫向位置誤差。
        """
        x, y, unity_yaw = unity_pose
        unity_root = self._root_from_base(x, y, unity_yaw)
        if self.pose is None:
            self.pose = unity_pose
            self._unity_root = self._root = unity_root
            return self.pose
        yaw = _wrap_pi(self.pose[2] + turned_rad + turn_noise_rad)
        dx, dy = unity_root[0] - self._unity_root[0], unity_root[1] - self._unity_root[1]
        self._unity_root = unity_root
        ec, es = math.cos(self._heading_error_rad), math.sin(self._heading_error_rad)
        k = self.distance_scale
        self._root = (self._root[0] + k * (ec * dx - es * dy), self._root[1] + k * (es * dx + ec * dy))
        self._heading_error_rad += turn_noise_rad
        forward, left = self.root_to_base_m
        c, s = math.cos(yaw), math.sin(yaw)
        self.pose = (self._root[0] + c * forward - s * left, self._root[1] + s * forward + c * left, yaw)
        return self.pose


class CmdVelGate:
    """S18：照實車底盤控制器處理 cmd_vel。

    - accept()：每個軸夾到 ±上限（數值讀 configs/safety.yaml，決策 D14），非有限值當成 0；記下收到的時間。
    - expired()：距離上次 accept() 超過 timeout_s 時回傳 True（每次逾時只回一次），呼叫端送零速。
    時間用呼叫端給的秒數（單調時鐘），方便測試。
    """

    def __init__(self, max_linear_mps: float, max_angular_radps: float, timeout_s: float) -> None:
        for name, value in (("max_linear_mps", max_linear_mps), ("max_angular_radps", max_angular_radps),
                            ("timeout_s", timeout_s)):
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f"{name} 要是正的有限值，收到 {value}")
        self.max_linear_mps = float(max_linear_mps)
        self.max_angular_radps = float(max_angular_radps)
        self.timeout_s = float(timeout_s)
        self._last_s: float | None = None

    @classmethod
    def from_safety_yaml(cls, path: str, timeout_s: float) -> "CmdVelGate":
        """上限讀速度上限的單一來源 configs/safety.yaml（D14）的 max_v_mps、max_w_radps。"""
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        if not isinstance(data, dict) or "max_v_mps" not in data or "max_w_radps" not in data:
            raise ValueError(f"{path} 缺少 max_v_mps 或 max_w_radps")
        return cls(float(data["max_v_mps"]), float(data["max_w_radps"]), timeout_s)

    @staticmethod
    def _clamp(value: float, limit: float) -> float:
        if not math.isfinite(value):
            return 0.0
        return min(max(value, -limit), limit)

    def accept(self, linear_mps: float, angular_radps: float, now_s: float) -> tuple[float, float]:
        self._last_s = now_s
        if not (math.isfinite(linear_mps) and math.isfinite(angular_radps)):
            return (0.0, 0.0)  # 任一軸壞掉就兩軸都停，不只停壞掉的那一軸
        return (self._clamp(linear_mps, self.max_linear_mps),
                self._clamp(angular_radps, self.max_angular_radps))

    def expired(self, now_s: float) -> bool:
        if self._last_s is None or now_s - self._last_s <= self.timeout_s:
            return False
        self._last_s = None  # 同一次逾時只停一次車；下一個指令進來才重新計時
        return True


class ScanNoiseModel:
    """S18：/scan 只保留 angle_min_rad–angle_max_rad 的射線（與實車上游相同），距離加高斯雜訊。

    - 角度範圍待 E01 確認；預設 ±π＝全部保留。
    - 雜訊標準差 range_noise_std_m（固定值，與距離無關）；+inf（沒打到）不加雜訊。
      加完低於 range_min 的夾到 range_min（不讓近處障礙消失），高於 range_max 的改成 +inf（REP 117）。
    """

    def __init__(self, angle_min_rad: float = -math.pi, angle_max_rad: float = math.pi,
                 range_noise_std_m: float = 0.0, seed: int | None = None) -> None:
        if not (math.isfinite(angle_min_rad) and math.isfinite(angle_max_rad) and angle_min_rad < angle_max_rad):
            raise ValueError(f"角度範圍不合理：{angle_min_rad}–{angle_max_rad}")
        if not (math.isfinite(range_noise_std_m) and range_noise_std_m >= 0.0):
            raise ValueError(f"range_noise_std_m 不可為負，收到 {range_noise_std_m}")
        self.angle_min_rad = angle_min_rad
        self.angle_max_rad = angle_max_rad
        self.range_noise_std_m = range_noise_std_m
        self._rng = random.Random(seed)

    def apply(self, scan: UnityScan) -> UnityScan:
        eps = 1e-9  # 浮點誤差：剛好落在邊界的射線要保留
        keep = [k for k in range(len(scan.ranges_m))
                if self.angle_min_rad - eps <= scan.angle_min_rad + k * scan.angle_increment_rad
                <= self.angle_max_rad + eps]
        if not keep:
            raise ValueError(f"角度範圍 {self.angle_min_rad}–{self.angle_max_rad} 內沒有射線")
        ranges = []
        for k in keep:
            r = scan.ranges_m[k]
            if math.isfinite(r) and self.range_noise_std_m > 0.0:
                r += self._rng.gauss(0.0, self.range_noise_std_m)
                if r > scan.range_max_m:
                    r = math.inf
                elif r < scan.range_min_m:
                    r = scan.range_min_m
            ranges.append(r)
        return replace(scan, angle_min_rad=scan.angle_min_rad + keep[0] * scan.angle_increment_rad,
                       ranges_m=ranges)


class ArmSimMapping:
    """實車關節角（rad，ROS 慣例）↔ Unity 手臂偏移（度）的換算表。

    設定檔 configs/arm_sim_mapping.yaml，每個關節：
        unity_offset_deg = sign * (degrees(position_rad) - real_zero_deg)
    real_zero_deg 是 Unity 偏移 0 時對應的實車角度，sign 是 +1 或 -1。
    """

    def __init__(self, joints: list[dict]) -> None:
        if len(joints) != len(UNITY_ARM_AXES):
            raise ValueError(f"要剛好 {len(UNITY_ARM_AXES)} 個關節，收到 {len(joints)} 個")
        axes = sorted(j.get("unity_axis") for j in joints)
        if axes != sorted(UNITY_ARM_AXES):
            raise ValueError(f"unity_axis 要剛好是 {UNITY_ARM_AXES} 各一次，收到 {axes}")
        for joint in joints:
            name = joint.get("name")
            if not name:
                raise ValueError("每個關節都要有 name")
            zero = joint.get("real_zero_deg")
            sign = joint.get("sign")
            if zero is None or sign is None:
                raise ValueError(f"關節 {name} 的 real_zero_deg 或 sign 尚未實測（S01 在 Unity 量測後填入）")
            if sign not in (1, -1):
                raise ValueError(f"關節 {name} 的 sign 要是 1 或 -1，收到 {sign}")
        self._joints = [dict(j) for j in joints]
        self.joint_names = [j["name"] for j in joints]
        self.gripper_joint = next(j["name"] for j in joints if j["unity_axis"] == "gripper")

    @classmethod
    def from_yaml(cls, path: str) -> "ArmSimMapping":
        data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        if not isinstance(data, dict) or "joints" not in data:
            raise ValueError(f"{path} 缺少 joints")
        return cls(data["joints"])

    def to_unity(self, positions_rad: list[float]) -> dict[str, float]:
        """依 joint_names 的順序給實車關節角，回傳 Unity 的 axis1、axis2、gripper 偏移（度）。

        超出 Unity ±150° 的偏移直接拒絕（ValueError），不在這裡默默夾限；
        實車角度的夾限由 ArmLimits 負責（決策 D14）。
        """
        if len(positions_rad) != len(self._joints):
            raise ValueError(f"要 {len(self._joints)} 個關節角，收到 {len(positions_rad)} 個")
        offsets = {}
        for joint, position in zip(self._joints, positions_rad):
            offset = joint["sign"] * (math.degrees(position) - joint["real_zero_deg"])
            if abs(offset) > UNITY_ARM_OFFSET_LIMIT_DEG:
                raise ValueError(f"關節 {joint['name']} 換算成 Unity 偏移 {offset:.1f}° "
                                 f"超出 ±{UNITY_ARM_OFFSET_LIMIT_DEG:.0f}°")
            offsets[joint["unity_axis"]] = offset
        return offsets

    def from_unity_result(self, result: dict, sent_offsets_deg: dict[str, float]) -> list[float]:
        """把 /student/arm/control_result 的 msg 換回實車關節角（rad，joint_names 順序）。

        Unity 回傳的是關節的絕對角度：targetDegrees 是 Unity 設下的目標，
        afterDegrees 是觀察結束時的角度。偏移的基準 = target - 送出的偏移，
        所以實際到達的偏移 = after - (target - sent)。
        限制：若 Unity 端另外夾限了目標角，基準會算錯；S06 實測時確認。
        """
        after = result["afterDegrees"]
        target = result["targetDegrees"]
        if len(after) < 3 or len(target) < 3:
            raise ValueError("control_result 的關節數不足 3")
        positions = []
        for joint in self._joints:
            axis = joint["unity_axis"]
            index = _UNITY_RESULT_INDEX[axis]
            reached = float(after[index]) - (float(target[index]) - sent_offsets_deg[axis])
            positions.append(math.radians(joint["real_zero_deg"] + reached / joint["sign"]))
        return positions
