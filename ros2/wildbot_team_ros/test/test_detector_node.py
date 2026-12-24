"""DetectorNode 的 ROS 測試（V04）：要 rclpy、vision_msgs、opencv；不需要 ultralytics 與真權重。

YoloDetector 換成假的，只驗證 ROS 這一層：影像 header 沿用、id、類別別名傳給偵測器、
/team/detector_mode 切換、除錯影像、雜湊不符時拒絕啟動。真權重推論見 tests/integration_detector.py。

執行（repo 根目錄，已 source ROS）：
    PYTHONPATH=$PWD:$PWD/ros2/wildbot_team_ros python3 -m pytest ros2/wildbot_team_ros/test -v
"""
import sys
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO), str(REPO / "ros2" / "wildbot_team_ros")]
from common.types import Detection  # noqa: E402
from wildbot_team_ros import detector_node  # noqa: E402


class FakeDetector:
    created = []

    def __init__(self, weights_path, labels, min_confidence, aliases=None):
        self.labels, self.aliases = list(labels), dict(aliases or {})
        FakeDetector.created.append(self)

    def detect(self, image_bgr):
        assert image_bgr.ndim == 3 and image_bgr.shape[2] == 3
        return [Detection(self.labels[0], 0.9, (10.0, 20.0, 30.0, 60.0), None)]


@pytest.fixture()
def weights_dir(monkeypatch):
    monkeypatch.setattr(detector_node, "YoloDetector", FakeDetector)
    FakeDetector.created = []
    with tempfile.TemporaryDirectory() as d:
        (Path(d) / "course_best.pt").write_bytes(b"fake")
        yield d


def _start(weights_dir, *extra):
    rclpy.init(args=["--ros-args", "-p", f"weights_dir:={weights_dir}",
                     "-p", "label_aliases:=['black_bear:purple_panda_figure']", *extra])


def _jpeg_msg(stamp_s: int) -> CompressedImage:
    msg = CompressedImage()
    msg.header.stamp.sec = stamp_s
    msg.header.frame_id = "camera_color_optical_frame"
    msg.format = "jpeg"
    msg.data = cv2.imencode(".jpg", np.zeros((48, 64, 3), np.uint8))[1].tobytes()
    return msg


def _spin_until(executor, condition, timeout_s=5.0):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end and not condition():
        executor.spin_once(timeout_sec=0.05)
    return condition()


def test_parse_aliases():
    assert detector_node._parse_aliases(["black_bear : purple_panda_figure"]) == {
        "black_bear": "purple_panda_figure"}
    with pytest.raises(RuntimeError):
        detector_node._parse_aliases(["black_bear"])


def test_publishes_with_image_header_and_switches_mode(weights_dir):
    _start(weights_dir)
    try:
        node = detector_node.DetectorNode()
        helper = rclpy.create_node("detector_test_helper")
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(helper)
        got: list[Detection2DArray] = []
        debug: list[CompressedImage] = []
        helper.create_subscription(Detection2DArray, "/team/detections", got.append, 10)
        helper.create_subscription(CompressedImage, "/team/detections_image", debug.append,
                                   detector_node._IMAGE_QOS)
        image_pub = helper.create_publisher(CompressedImage, "/camera/color/image_raw/compressed",
                                            detector_node._IMAGE_QOS)
        mode_pub = helper.create_publisher(String, "/team/detector_mode", 10)

        # 兩個模式都在啟動時建立；別名只傳給有那個來源類別的模式
        targets, door = FakeDetector.created
        assert targets.aliases == {"black_bear": "purple_panda_figure"}
        assert door.labels == ["red_bar"] and door.aliases == {}

        assert _spin_until(executor, lambda: (image_pub.publish(_jpeg_msg(7)), bool(got))[1])
        first = got[0]
        assert first.header.stamp.sec == 7
        assert first.header.frame_id == "camera_color_optical_frame"
        det = first.detections[0]
        assert det.id == "0"
        assert det.results[0].hypothesis.class_id == "purple_panda_figure"
        assert (det.bbox.center.position.x, det.bbox.center.position.y) == (20.0, 40.0)
        assert (det.bbox.size_x, det.bbox.size_y) == (20.0, 40.0)
        assert _spin_until(executor, lambda: bool(debug))   # 有訂閱者才發除錯影像
        assert debug[0].header.stamp.sec == 7

        mode_pub.publish(String(data="nonsense"))            # 未知模式：維持原模式
        mode_pub.publish(String(data="door"))
        got.clear()
        assert _spin_until(executor, lambda: (image_pub.publish(_jpeg_msg(8)), any(
            m.header.stamp.sec == 8 and m.detections
            and m.detections[0].results[0].hypothesis.class_id == "red_bar" for m in got))[1])
    finally:
        rclpy.shutdown()


def test_image_arriving_after_shutdown_is_ignored(weights_dir):
    # Ctrl+C 時推論還在跑：context 關閉後 callback 才 publish，不可丟 RCLError（負對照：關閉前會發布）
    _start(weights_dir)
    node = detector_node.DetectorNode()
    helper = rclpy.create_node("detector_shutdown_helper")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(helper)
    got: list[Detection2DArray] = []
    helper.create_subscription(Detection2DArray, "/team/detections", got.append, 10)
    node._on_image(_jpeg_msg(3))
    assert _spin_until(executor, lambda: bool(got))
    rclpy.shutdown()
    node._on_image(_jpeg_msg(4))   # 不丟例外


def test_sha256_mismatch_refuses_to_start(weights_dir):
    # 含字母的雜湊：全是數字的字串在命令列會被當成整數
    _start(weights_dir, "-p", "targets_sha256:=" + "ab" * 32)
    try:
        with pytest.raises(RuntimeError, match="SHA-256"):
            detector_node.DetectorNode()
        assert FakeDetector.created == []
    finally:
        rclpy.shutdown()
