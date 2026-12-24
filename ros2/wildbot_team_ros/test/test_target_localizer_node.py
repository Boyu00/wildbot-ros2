"""TargetLocalizerNode 的 ROS 測試（S12）：要 rclpy、vision_msgs、tf2、message_filters。

用假的 camera_info、深度與靜態 TF 驗證：反投影＋TF 的位置、id 沿用、深度無效的框不輸出、
非目標類別只進 /team/detections_3d、查不到 map TF 時不發 target_points。
這不是 S12 的驗收（Unity 中 10 個點誤差 ≤ 0.05 m）；驗收要等 S16 深度與相機外參。

執行（repo 根目錄，已 source ROS）：
    PYTHONPATH=$PWD:$PWD/ros2/wildbot_team_ros python3 -m pytest ros2/wildbot_team_ros/test -v
"""
import sys
import time
from pathlib import Path

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster
from vision_msgs.msg import Detection2D, Detection2DArray, Detection3DArray, ObjectHypothesisWithPose
from geometry_msgs.msg import PoseArray

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO), str(REPO / "ros2" / "wildbot_team_ros")]
from wildbot_team_ros import target_localizer_node as tln  # noqa: E402

W, H = 64, 48
OPTICAL = "camera_color_optical_frame"
DEPTH_OPTICAL = "camera_depth_optical_frame"
FIELD_CONFIG = REPO / "ros2" / "wildbot_team_ros" / "config" / "target_localizer_field.yaml"


def _tf(parent, child, xyz, quat_xyzw):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    (t.transform.rotation.x, t.transform.rotation.y,
     t.transform.rotation.z, t.transform.rotation.w) = quat_xyzw
    return t


def _det(id_, label, cx, cy, size=10.0):
    d = Detection2D()
    d.id = id_
    d.bbox.center.position.x, d.bbox.center.position.y = cx, cy
    d.bbox.size_x = d.bbox.size_y = size
    hyp = ObjectHypothesisWithPose()
    hyp.hypothesis.class_id, hyp.hypothesis.score = label, 0.9
    d.results.append(hyp)
    return d


def _depth_16uc1(mm: np.ndarray, stamp, frame=OPTICAL) -> Image:
    img = Image()
    img.header.stamp, img.header.frame_id = stamp, frame
    img.height, img.width = mm.shape
    img.encoding, img.is_bigendian = "16UC1", 0
    img.step = mm.shape[1] * 2
    img.data = mm.astype("<u2").tobytes()
    return img


def _spin_until(executor, condition, tick, timeout_s=5.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end and not condition():
        tick()
        executor.spin_once(timeout_sec=0.05)
    return condition()


def test_depth_to_m_encodings_and_row_padding():
    img = Image()
    img.height, img.width, img.encoding, img.is_bigendian = 2, 3, "32FC1", 0
    img.step = 4 * 4                                   # 每列多 1 格 padding
    rows = np.array([[1.0, 2.0, 3.0, 99.0], [4.0, 5.0, 6.0, 99.0]], "<f4")
    img.data = rows.tobytes()
    np.testing.assert_allclose(tln._depth_to_m(img), [[1, 2, 3], [4, 5, 6]])
    img.encoding = "16UC1"
    img.step = 3 * 2
    img.data = np.array([[1000, 1500, 0], [0, 0, 2000]], "<u2").tobytes()
    np.testing.assert_allclose(tln._depth_to_m(img), [[1.0, 1.5, 0], [0, 0, 2.0]])
    img.encoding = "rgb8"
    with pytest.raises(ValueError):
        tln._depth_to_m(img)


_CASE_ARGS = {
    "map": None,
    # 沒有 map TF：改查一個沒人發布的 frame（前一個案例的靜態 TF 可能還留在網路上）
    "no_map_tf": ["--ros-args", "-p", "map_frame:=map_never_published"],
    # 點離 base_link 2.1 m < 2.5 m：當成夾爪範圍內，不進 target_points（detections_3d 照發）
    "ignored_near": ["--ros-args", "-p", "ignore_within_m:=2.5"],
    # 目標框 10 px、深度 2 m、fy 100 → 實際高 0.2 m，不在 0.5–1.0 m：目標兩個 topic 都不發，red_bar 照發
    "height_rejected": ["--ros-args", "-p", "min_object_height_m:=0.5", "-p", "max_object_height_m:=1.0"],
    # 負對照：範圍包含 0.2 m 時照常輸出
    "height_ok": ["--ros-args", "-p", "min_object_height_m:=0.1", "-p", "max_object_height_m:=0.3"],
    # 彩色 camera_info 的焦距是 0（實車 2026-12-13）：改用備用內參，結果與 map 相同
    "fallback": ["--ros-args", "-p", "fallback_fx:=100.0", "-p", "fallback_fy:=100.0",
                 "-p", "fallback_cx:=32.0", "-p", "fallback_cy:=24.0"],
    # 深度在另一個 frame、軟體對齊：深度影像四邊各多 4 px（與彩色大小不同，沒對齊就會被大小檢查擋掉），
    # 焦距相同、主點跟著移 4 px，TF 是單位轉換；對齊後與彩色同大小，結果與 map 相同
    "registered": ["--ros-args", "-p", "depth_camera_info_topic:=/camera/depth/camera_info",
                   "-p", "register_stride:=1"],
}


@pytest.mark.parametrize("case", list(_CASE_ARGS))
def test_localizes_into_base_and_map(case):
    with_map_tf = case != "no_map_tf"
    rclpy.init(args=_CASE_ARGS[case])
    node = helper = None
    try:
        node = tln.TargetLocalizerNode()
        helper = rclpy.create_node("localizer_test_helper")
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(helper)

        # 相機在 base_link 前 0.1 m、高 0.3 m、朝正前方；光學座標 z 前、x 右、y 下
        tfs = [_tf("base_link", OPTICAL, (0.1, 0.0, 0.3), (-0.5, 0.5, -0.5, 0.5)),
               _tf(OPTICAL, DEPTH_OPTICAL, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))]
        if with_map_tf:
            tfs.append(_tf("map", "base_link", (1.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)))
        static = StaticTransformBroadcaster(helper)
        static.sendTransform(tfs)

        info = CameraInfo()
        info.width, info.height = W, H
        info.k = [100.0, 0.0, 32.0, 0.0, 100.0, 24.0, 0.0, 0.0, 1.0]
        depth_info = CameraInfo()
        depth_info.width, depth_info.height = W + 8, H + 8
        depth_info.k = [100.0, 0.0, 36.0, 0.0, 100.0, 28.0, 0.0, 0.0, 1.0]
        if case == "fallback":
            info.k = [0.0] * 8 + [1.0]
        info_pub = helper.create_publisher(CameraInfo, "/camera/color/camera_info", qos_profile_sensor_data)
        depth_info_pub = helper.create_publisher(CameraInfo, "/camera/depth/camera_info", qos_profile_sensor_data)
        depth_pub = helper.create_publisher(Image, "/camera/depth/image_raw", qos_profile_sensor_data)
        det_pub = helper.create_publisher(Detection2DArray, "/team/detections", 10)
        got3d: list[Detection3DArray] = []
        got_points: list[PoseArray] = []
        helper.create_subscription(Detection3DArray, "/team/detections_3d", got3d.append, 10)
        helper.create_subscription(PoseArray, "/team/target_points", got_points.append, 10)

        mm = np.full((H, W), 2000, np.uint16)   # 2 m
        mm[:, :12] = 0                          # 左邊沒有深度
        depth_mm = np.pad(mm, 4, mode="edge") if case == "registered" else mm

        def tick():
            stamp = helper.get_clock().now().to_msg()
            info.header.stamp = depth_info.header.stamp = stamp
            info_pub.publish(info)
            depth_info_pub.publish(depth_info)
            dets = Detection2DArray()
            dets.header.stamp, dets.header.frame_id = stamp, OPTICAL
            dets.detections = [_det("0", "purple_panda_figure", 32.0, 24.0),   # 影像中心
                               _det("1", "red_bar", 52.0, 24.0),               # 右邊 0.4 m
                               _det("2", "purple_panda_figure", 5.0, 24.0)]    # 深度無效
            det_pub.publish(dets)
            depth_pub.publish(_depth_16uc1(depth_mm, stamp, DEPTH_OPTICAL if case == "registered" else OPTICAL))

        assert _spin_until(executor, lambda: any(m.detections for m in got3d), tick)
        out = next(m for m in got3d if m.detections)
        assert out.header.frame_id == "base_link"
        by_id = {d.id: d for d in out.detections}
        if case == "height_rejected":
            assert set(by_id) == {"1"}                                  # 目標 "0" 高度不對；"1" 是 red_bar 不檢查
            _spin_until(executor, lambda: False, tick, timeout_s=1.0)
            assert got_points == []
            return
        assert set(by_id) == {"0", "1"}                                 # "2" 深度無效，不輸出
        p0 = by_id["0"].bbox.center.position
        assert (p0.x, p0.y, p0.z) == pytest.approx((2.1, 0.0, 0.3), abs=1e-6)
        p1 = by_id["1"].bbox.center.position                            # u=52 → 光學 x=0.4 → base y=-0.4
        assert (p1.x, p1.y, p1.z) == pytest.approx((2.1, -0.4, 0.3), abs=1e-6)
        assert by_id["1"].results[0].hypothesis.class_id == "red_bar"

        if case in ("map", "height_ok", "fallback", "registered"):   # 也是 ignored_near 的負對照：ignore_within_m 預設 0 時會發
            assert _spin_until(executor, lambda: bool(got_points), tick)
            assert got_points[0].header.frame_id == "map"
            poses = got_points[0].poses
            assert len(poses) == 1                                      # red_bar 不是目標類別
            assert (poses[0].position.x, poses[0].position.y) == pytest.approx((3.1, 0.0), abs=1e-6)
        else:
            _spin_until(executor, lambda: False, tick, timeout_s=1.0)
            assert got_points == []                                     # 沒有 map TF、或在夾爪範圍內：不發
    finally:
        for n in (node, helper):
            if n is not None:
                n.destroy_node()
        rclpy.shutdown()


def test_callback_after_shutdown_does_not_publish():
    # Ctrl+C 時同步器的 callback 還在跑：context 關閉後才 publish，不可丟 RCLError（負對照：關閉前會發布）
    rclpy.init()
    node = tln.TargetLocalizerNode()
    helper = rclpy.create_node("localizer_shutdown_helper")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)
    got3d: list[Detection3DArray] = []
    helper.create_subscription(Detection3DArray, "/team/detections_3d", got3d.append, 10)
    info = CameraInfo()
    info.width, info.height = W, H
    info.k = [100.0, 0.0, 32.0, 0.0, 100.0, 24.0, 0.0, 0.0, 1.0]
    node._on_camera_info(info)

    def call():
        stamp = helper.get_clock().now().to_msg()
        dets = Detection2DArray()
        dets.header.stamp, dets.header.frame_id = stamp, OPTICAL
        node._on_detections(dets, _depth_16uc1(np.full((H, W), 2000, np.uint16), stamp))

    assert _spin_until(executor, lambda: bool(got3d), call)
    rclpy.shutdown()
    call()   # 不丟例外


def test_skips_depth_with_different_size():
    # 深度沒對齊彩色（寬高與 camera_info 不同）：整組略過，什麼都不發（負對照：同大小會發）
    rclpy.init()
    try:
        node = tln.TargetLocalizerNode()
        helper = rclpy.create_node("localizer_size_helper")
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(helper)
        got3d: list[Detection3DArray] = []
        helper.create_subscription(Detection3DArray, "/team/detections_3d", got3d.append, 10)
        info = CameraInfo()
        info.width, info.height = W, H
        info.k = [100.0, 0.0, 32.0, 0.0, 100.0, 24.0, 0.0, 0.0, 1.0]
        node._on_camera_info(info)

        def call(shape):
            stamp = helper.get_clock().now().to_msg()
            dets = Detection2DArray()
            dets.header.stamp, dets.header.frame_id = stamp, OPTICAL
            node._on_detections(dets, _depth_16uc1(np.full(shape, 2000, np.uint16), stamp))

        _spin_until(executor, lambda: False, lambda: call((H + 2, W)), timeout_s=0.5)
        _spin_until(executor, lambda: False, lambda: call((H, W + 2)), timeout_s=0.5)
        assert got3d == []
        assert _spin_until(executor, lambda: bool(got3d), lambda: call((H, W)))
    finally:
        rclpy.shutdown()


def test_field_config_loads_and_uses_fallback():
    # 實車設定檔的參數型別要對（例如 889.0 不是 889），否則節點啟動時丟例外；camera_info 焦距是 0 時用備用內參
    rclpy.init(args=["--ros-args", "--params-file", str(FIELD_CONFIG)])
    try:
        node = tln.TargetLocalizerNode()
        info = CameraInfo()
        info.width, info.height = 1280, 720
        info.k = [0.0] * 8 + [1.0]
        node._on_camera_info(info)
        assert node._camera is not None and node._camera.fx == pytest.approx(889.0, abs=1.0)
        assert node._image_size == (720, 1280)   # 高度過濾要用到，不可為 0
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_rejects_non_depth_mode():
    rclpy.init(args=["--ros-args", "-p", "mode:=height"])
    try:
        with pytest.raises(RuntimeError, match="depth"):
            tln.TargetLocalizerNode()
    finally:
        rclpy.shutdown()
