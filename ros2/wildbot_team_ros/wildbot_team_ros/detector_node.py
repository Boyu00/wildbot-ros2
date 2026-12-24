"""DetectorNode（A，V04）：壓縮彩色影像 → YOLO → /team/detections（vision_msgs/Detection2DArray）。

- 訂閱 image_topic（CompressedImage，模擬由 UnityBridgeNode、實車由上游相機發布），cv2 解碼成 BGR。
- /team/detector_mode（std_msgs/String：targets／door）切換模式，一次只跑一個模式。
  兩個模式的模型都在啟動時載入：權重缺少或雜湊不符時節點直接失敗，而不是切換時才發現。
- door_detector：door 模式用 yolo（實車，door_weights 的 door_labels）或 color（模擬金色門把，
  ColorDetector 用 door_hsv_lower／door_hsv_upper／door_roi_xyxy／door_min_area_px，類別是 door_labels 唯一的一個）。
- 輸出的 header 沿用影像的時間與 frame（TargetLocalizerNode 要用影像時間對深度與查 TF）；
  Detection2D.id 是同一張影像內的編號（"0"、"1"…），TargetLocalizerNode 的 Detection3D 沿用。
- 有人訂閱 /team/detections_image 時才畫除錯影像。
- 影像佇列深度 1：CPU 推論比影像慢時只處理最新的一張，不累積延遲。

權重：weights_dir 參數，空字串時用環境變數 WILDBOT_WEIGHTS_DIR。*_sha256 有填時先比對雜湊再載入
（.pt 是 pickle，只載入 weights/README.md 記錄過的檔案）。
"""
from __future__ import annotations

import hashlib
import os
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from common.detection import ColorDetector, YoloDetector
from common.types import Detection

_MODES = ("targets", "door")
_DOOR_DETECTORS = ("yolo", "color")
_IMAGE_QOS = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)


class DetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("detector_node")
        p = self._declare_parameters()
        weights_dir = Path(p["weights_dir"] or os.environ.get("WILDBOT_WEIGHTS_DIR", ""))
        if not str(weights_dir) or not weights_dir.is_dir():
            raise RuntimeError(f"找不到權重資料夾 {weights_dir!s}：設定 weights_dir 參數或環境變數 WILDBOT_WEIGHTS_DIR")
        aliases = _parse_aliases(p["label_aliases"])
        if p["door_detector"] not in _DOOR_DETECTORS:
            raise RuntimeError(f"door_detector 必須是 {_DOOR_DETECTORS}，收到 {p['door_detector']!r}")
        self._detectors: dict[str, YoloDetector | ColorDetector] = {}
        for mode in _MODES:
            if mode == "door" and p["door_detector"] == "color":
                self._detectors[mode] = _color_detector(p)
                d = self._detectors[mode]
                self.get_logger().info(f"door：顏色偵測 {d.label}，HSV {d.hsv_lower}–{d.hsv_upper}，"
                                       f"ROI {d.roi_xyxy}，最小面積 {d.min_area_px} px")
                continue
            path = weights_dir / p[f"{mode}_weights"]
            _check_sha256(path, p[f"{mode}_sha256"])
            labels = list(p[f"{mode}_labels"])
            mode_aliases = {src: dst for src, dst in aliases.items() if src in labels}
            # 解析度與補光只用在 targets：門把沒有驗證過這兩項
            extra = ({"imgsz": p["targets_imgsz"], "shadow_level": p["targets_shadow_level"]}
                     if mode == "targets" else {})
            self._detectors[mode] = YoloDetector(str(path), labels, p["min_confidence"], mode_aliases, **extra)
            self.get_logger().info(f"{mode}：{path.name}，類別 {labels}，別名 {mode_aliases}")
        if p["initial_mode"] not in _MODES:
            raise RuntimeError(f"initial_mode 必須是 {_MODES}，收到 {p['initial_mode']!r}")
        self._mode = p["initial_mode"]

        self._det_pub = self.create_publisher(Detection2DArray, "/team/detections", 10)
        self._debug_pub = self.create_publisher(CompressedImage, "/team/detections_image", _IMAGE_QOS)
        self.create_subscription(CompressedImage, p["image_topic"], self._on_image, _IMAGE_QOS)
        self.create_subscription(String, "/team/detector_mode", self._on_mode, 10)
        self.get_logger().info(f"訂閱 {p['image_topic']}，模式 {self._mode}")

    def _declare_parameters(self) -> dict:
        defaults = {
            "image_topic": "/camera/color/image_raw/compressed",
            "weights_dir": "",
            "targets_weights": "course_best.pt",
            "targets_labels": ["purple_panda_figure", "black_bear"],
            "targets_sha256": "",
            "targets_imgsz": 640,          # 推論解析度（長邊）
            "targets_shadow_level": 0.0,   # 暗處補光的目標灰階；0＝不做（common.detection.lift_shadows）
            "door_weights": "course_best.pt",
            "door_labels": ["red_bar"],
            "door_sha256": "",
            "min_confidence": 0.25,
            "initial_mode": "targets",
            "door_detector": "yolo",
            "door_hsv_lower": [0, 0, 0],
            "door_hsv_upper": [0, 0, 0],
            "door_roi_xyxy": [0, 0, 0, 0],
            "door_min_area_px": 0,
        }
        p = {name: self.declare_parameter(name, value).value for name, value in defaults.items()}
        # 字串陣列可以是空的，要明確宣告型別；"black_bear:purple_panda_figure" 表示前者改名為後者
        self.declare_parameter("label_aliases", Parameter.Type.STRING_ARRAY)
        try:
            p["label_aliases"] = list(self.get_parameter("label_aliases").value or [])
        except ParameterUninitializedException:
            p["label_aliases"] = []
        return p

    def _on_mode(self, msg: String) -> None:
        mode = msg.data.strip()
        if mode not in _MODES:
            self.get_logger().warning(f"未知的 detector_mode {mode!r}，維持 {self._mode}")
            return
        if mode != self._mode:
            self.get_logger().info(f"detector_mode：{self._mode} → {mode}")
            self._mode = mode

    def _on_image(self, msg: CompressedImage) -> None:
        image = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)  # BGR
        if image is None:
            self.get_logger().warning(f"影像解碼失敗（format={msg.format!r}），略過", throttle_duration_sec=5.0)
            return
        detections = self._detectors[self._mode].detect(image)
        if not self.context.ok():
            return   # 推論途中按了 Ctrl+C：context 已關閉，publish 會丟 RCLError
        self._det_pub.publish(_to_msg(msg.header, detections))
        if self._debug_pub.get_subscription_count() > 0:
            self._debug_pub.publish(_debug_image(msg.header, image, detections))


def _color_detector(p: dict) -> ColorDetector:
    labels = list(p["door_labels"])
    if len(labels) != 1:
        raise RuntimeError(f"door_detector=color 時 door_labels 只能有一個類別，收到 {labels}")
    # 預設 ROI、最小面積是 0，不合法：沒在設定檔填時 ColorDetector 丟 ValueError，節點直接失敗；
    # HSV 預設全 0 本身合法（只認純黑），要另外擋
    if list(p["door_hsv_lower"]) == [0, 0, 0] and list(p["door_hsv_upper"]) == [0, 0, 0]:
        raise RuntimeError("door_detector=color 時要設定 door_hsv_lower／door_hsv_upper")
    return ColorDetector(labels[0], tuple(p["door_hsv_lower"]), tuple(p["door_hsv_upper"]),
                         tuple(p["door_roi_xyxy"]), int(p["door_min_area_px"]))


def _parse_aliases(items: list[str]) -> dict[str, str]:
    aliases = {}
    for item in items:
        src, sep, dst = item.partition(":")
        if not sep or not src.strip() or not dst.strip():
            raise RuntimeError(f"label_aliases 的格式是「原類別:新類別」，收到 {item!r}")
        aliases[src.strip()] = dst.strip()
    return aliases


def _check_sha256(path: Path, expected: str) -> None:
    if not expected:
        return
    if not path.is_file():
        raise RuntimeError(f"找不到權重檔 {path}")
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != expected.lower():
        raise RuntimeError(f"{path.name} 的 SHA-256 與設定不符（{digest}），不載入來源不明的權重")


def _to_msg(header, detections: list[Detection]) -> Detection2DArray:
    out = Detection2DArray()
    out.header = header
    for i, d in enumerate(detections):
        x1, y1, x2, y2 = d.box_xyxy
        det = Detection2D()
        det.header = header
        det.id = str(i)
        det.bbox.center.position.x = (x1 + x2) / 2.0
        det.bbox.center.position.y = (y1 + y2) / 2.0
        det.bbox.size_x = x2 - x1
        det.bbox.size_y = y2 - y1
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = d.label
        hyp.hypothesis.score = d.confidence
        det.results.append(hyp)
        out.detections.append(det)
    return out


def _debug_image(header, image: np.ndarray, detections: list[Detection]) -> CompressedImage:
    canvas = image.copy()
    for i, d in enumerate(detections):
        x1, y1, x2, y2 = (int(round(v)) for v in d.box_xyxy)
        cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(canvas, f"{i} {d.label} {d.confidence:.2f}", (x1, max(12, y1 - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
    msg = CompressedImage()
    msg.header = header
    msg.format = "jpeg"
    msg.data = cv2.imencode(".jpg", canvas)[1].tobytes()
    return msg


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = DetectorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
        # 關閉途中 callback 才丟的錯（例如 publish 時 context 剛好失效）：已經在結束，不印 traceback
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
