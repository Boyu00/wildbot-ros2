"""DetectorNode、TargetLocalizerNode 的模擬與實車設定檔一致性（V04、V05）。不需要 ROS。

bringup.launch.py 依 robot 載入 config/detector_{sim,field}.yaml 與 target_localizer_{sim,field}.yaml。
"""
import re
import unittest
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
CONFIG = REPO / "ros2" / "wildbot_team_ros" / "config"


def _params(name: str, node: str) -> dict:
    return yaml.safe_load((CONFIG / name).read_text(encoding="utf-8"))[node]["ros__parameters"]


def _readme_hashes() -> dict[str, str]:
    """weights/README.md 表格：檔名 → SHA-256。"""
    rows = {}
    for line in (REPO / "weights" / "README.md").read_text(encoding="utf-8").splitlines():
        m = re.match(r"\|\s*`([^`]+)`\s*\|.*`([0-9a-f]{64})`", line)
        if m:
            rows[m.group(1)] = m.group(2)
    return rows


def _produced(detector_params: dict) -> set[str]:
    """偵測節點 targets 模式輸出的類別（套用 label_aliases 之後）。"""
    aliases = dict(a.split(":", 1) for a in detector_params.get("label_aliases", []))
    return {aliases.get(lb, lb) for lb in detector_params["targets_labels"]}


class PerceptionConfigTest(unittest.TestCase):
    def test_weights_and_hashes_match_readme(self):
        hashes = _readme_hashes()
        for suffix in ("sim", "field"):
            p = _params(f"detector_{suffix}.yaml", "detector_node")
            modes = ("targets",) if p.get("door_detector", "yolo") == "color" else ("targets", "door")
            for mode in modes:
                with self.subTest(suffix=suffix, mode=mode):
                    name = p[f"{mode}_weights"]
                    self.assertIn(name, hashes, "權重要先記進 weights/README.md")
                    self.assertEqual(p[f"{mode}_sha256"], hashes[name])

    def test_localizer_labels_are_produced_by_detector(self):
        for suffix in ("sim", "field"):
            loc = _params(f"target_localizer_{suffix}.yaml", "target_localizer_node")
            produced = _produced(_params(f"detector_{suffix}.yaml", "detector_node"))
            with self.subTest(suffix=suffix):
                self.assertTrue(set(loc["target_labels"]) <= produced,
                                f"定位節點要的 {loc['target_labels']} 偵測節點不會輸出（輸出 {sorted(produced)}）")

    def test_negative_control_mismatched_pair_is_caught(self):
        # 負對照：實車定位節點（coke_can）配上模擬偵測設定，上面的檢查要能抓到
        loc = _params("target_localizer_field.yaml", "target_localizer_node")
        self.assertFalse(set(loc["target_labels"]) <= _produced(_params("detector_sim.yaml", "detector_node")))

    def test_field_targets_coke_can(self):
        det = _params("detector_field.yaml", "detector_node")
        self.assertEqual(det["targets_labels"], ["coke_can"])
        self.assertEqual(det["targets_weights"], "coke_can.pt")
        self.assertEqual(_params("target_localizer_field.yaml", "target_localizer_node")["target_labels"], ["coke_can"])

    def test_door_detector_per_robot(self):
        # 模擬金色門把用顏色偵測（S09），實車用 YOLO；設定的門檻要能建出 ColorDetector
        from common.detection import ColorDetector
        sim = _params("detector_sim.yaml", "detector_node")
        field = _params("detector_field.yaml", "detector_node")
        self.assertEqual(sim["door_detector"], "color")
        self.assertEqual(field.get("door_detector", "yolo"), "yolo")
        self.assertNotIn("door_weights", sim, "顏色偵測不用權重，留著會讓人以為模擬門把用 YOLO")
        d = ColorDetector(sim["door_labels"][0], tuple(sim["door_hsv_lower"]), tuple(sim["door_hsv_upper"]),
                          tuple(sim["door_roi_xyxy"]), sim["door_min_area_px"])
        self.assertEqual(d.label, "red_bar")

    def test_door_label_matches_mission(self):
        mission = _params("mission.yaml", "mission_node")
        for suffix in ("sim", "field"):
            raw = mission[f"door_params_{suffix}"]
            if not raw:
                continue
            with self.subTest(suffix=suffix):
                handle = yaml.safe_load(raw)["handle_label"]
                self.assertEqual(_params(f"detector_{suffix}.yaml", "detector_node")["door_labels"], [handle])


if __name__ == "__main__":
    unittest.main()
