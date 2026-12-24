"""Nav2 參數疊加檔（S22 項目 3）。不需要 ROS。"""
import copy
import sys
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros._nav2_setup import merge_overlay, overridden_keys  # noqa: E402

CONFIG = ROOT / "ros2" / "wildbot_team_ros" / "config"
BASE = {"amcl": {"ros__parameters": {"alpha1": 0.2, "alpha2": 0.2, "max_velocity": [0.3, 0.0, 1.5]}}}


def load(name):
    return yaml.safe_load((CONFIG / name).read_text(encoding="utf-8"))


class MergeOverlayTest(unittest.TestCase):
    def test_overrides_named_values_and_keeps_the_rest_without_touching_base(self):
        before = copy.deepcopy(BASE)
        merged = merge_overlay(BASE, {"amcl": {"ros__parameters": {"alpha1": 0.4, "max_velocity": [0.1, 0.0, 0.5]}}})
        self.assertEqual(merged["amcl"]["ros__parameters"],
                         {"alpha1": 0.4, "alpha2": 0.2, "max_velocity": [0.1, 0.0, 0.5]})
        self.assertEqual(BASE, before)

    def test_misspelled_key_raises_and_names_the_full_path(self):
        with self.assertRaisesRegex(KeyError, "amcl.ros__parameters.alpah1"):
            merge_overlay(BASE, {"amcl": {"ros__parameters": {"alpah1": 0.4}}})

    def test_replacing_a_whole_section_with_a_value_raises(self):
        with self.assertRaises(KeyError):
            merge_overlay(BASE, {"amcl": {"ros__parameters": 1}})

    def test_empty_overlay_file_raises(self):
        with self.assertRaises(KeyError):
            merge_overlay(BASE, None)

    def test_keys_the_launch_file_rewrites_are_reported(self):
        overlay = {"controller_server": {"ros__parameters": {"FollowPath": {
            "rotate_to_heading_angular_vel": 0.2, "desired_linear_vel": 0.1}}},
            "planner_server": {"ros__parameters": {"NavFn": {"tolerance": 0.3}}}}
        rewrites = ["rotate_to_heading_angular_vel", "planner_server.ros__parameters.NavFn.tolerance"]
        self.assertEqual(overridden_keys(overlay, rewrites),
                         ["controller_server.ros__parameters.FollowPath.rotate_to_heading_angular_vel",
                          "planner_server.ros__parameters.NavFn.tolerance"])


class ShippedOverlayTest(unittest.TestCase):
    def merged(self, name):
        return merge_overlay(load("nav2_params.yaml"), load(name))

    def test_odom_noisy_doubles_amcl_motion_noise(self):
        amcl = self.merged("overlay_odom_noisy.yaml")["amcl"]["ros__parameters"]
        self.assertEqual([amcl[f"alpha{i}"] for i in range(1, 6)], [0.4, 0.4, 0.4, 0.4, 0.2])

    def test_recovery_turns_on_amcl_recovery(self):
        amcl = self.merged("overlay_recovery.yaml")["amcl"]["ros__parameters"]
        self.assertEqual((amcl["recovery_alpha_fast"], amcl["recovery_alpha_slow"]), (0.1, 0.001))

    def test_slow_halves_driving_speed_but_keeps_turns_above_the_deadband(self):
        merged = self.merged("overlay_slow.yaml")
        follow = merged["controller_server"]["ros__parameters"]["FollowPath"]
        smoother = merged["velocity_smoother"]["ros__parameters"]
        behavior = merged["behavior_server"]["ros__parameters"]
        self.assertEqual(follow["desired_linear_vel"], 0.125)
        self.assertEqual(smoother["max_velocity"], [0.15, 0.0, 0.75])
        self.assertEqual(smoother["min_velocity"], [-0.15, 0.0, -0.75])
        self.assertEqual(behavior["max_rotational_vel"], 0.6)
        self.assertEqual(behavior["min_rotational_vel"], 0.5)


if __name__ == "__main__":
    unittest.main()
