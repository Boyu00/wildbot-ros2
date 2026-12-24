"""tools/check_landmarks.py（S19 驗收比對）。不需要 ROS。"""
import copy
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
from check_landmarks import compare  # noqa: E402

GOLD = {"home": {"x": 1.5, "y": 1.65, "yaw_deg": 180.0},
        "bridge_ramp_a": {"x": 0.45, "y": -1.0}, "bridge_ramp_b": {"x": 0.45, "y": 1.0},
        "door_front": {"x": -1.55, "y": -0.2}}
GOOD = {"home": {"x": 1.52, "y": 1.64, "yaw_deg": 178.0},
        "bridge_end_a": {"x": 0.47, "y": -1.5, "yaw_deg": 90.0},
        "bridge_end_b": {"x": 0.43, "y": 1.5, "yaw_deg": 90.0},
        "door_front": {"x": -1.50, "y": -0.25, "yaw_deg": 180.0},
        "sources": {"home": "auto", "bridge_end_a": "auto", "bridge_end_b": "auto", "door_front": "auto"}}


def tweak(**changes):
    doc = copy.deepcopy(GOOD)
    for dotted, value in changes.items():
        label, key = dotted.split("__")
        if key == "source":
            doc["sources"][label] = value
        elif value is None:
            del doc[label]
        else:
            doc[label][key] = value
    return doc


class CompareTest(unittest.TestCase):
    def test_good_passes(self):
        self.assertEqual(compare(GOOD, GOLD), [])

    def test_home_position_and_heading(self):
        self.assertTrue(compare(tweak(home__x=1.65), GOLD))
        self.assertTrue(compare(tweak(home__yaw_deg=170.0), GOLD))

    def test_bridge_lateral_error(self):
        self.assertTrue(compare(tweak(bridge_end_a__x=0.60), GOLD))
        self.assertEqual(compare(tweak(bridge_end_a__x=0.54), GOLD), [])

    def test_bridge_end_must_be_outside_the_ramp_by_0_2_to_0_8(self):
        self.assertTrue(compare(tweak(bridge_end_a__y=-1.1), GOLD))     # 只在坡道外 0.1
        self.assertTrue(compare(tweak(bridge_end_a__y=-0.5), GOLD))     # 在橋上
        self.assertTrue(compare(tweak(bridge_end_a__y=-1.9), GOLD))     # 外推 0.9
        self.assertEqual(compare(tweak(bridge_end_a__y=-1.3), GOLD), [])

    def test_door(self):
        self.assertTrue(compare(tweak(door_front__x=-1.30), GOLD))

    def test_missing_label_fails(self):
        self.assertTrue(compare(tweak(door_front__x=None), GOLD))

    def test_manual_source_is_not_an_auto_result(self):
        errors = compare(tweak(door_front__source="manual"), GOLD)
        self.assertTrue(any("auto" in e for e in errors))

    def test_errors_report_actual_numbers(self):
        errors = compare(tweak(home__x=1.65), GOLD)
        self.assertIn("0.15", errors[0])


if __name__ == "__main__":
    unittest.main()
