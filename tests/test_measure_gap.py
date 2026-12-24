"""tools/measure_gap.py（S22）：量實車與模擬落差的換算函式。只測換算，不需要 ROS。"""
import math
import random
import signal
import sys
import unittest
from types import SimpleNamespace
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
from measure_gap import (Car, deadband, gyro_bias, latency, relative_pose,  # noqa: E402
                         scan_motion, stop_on_signals, straight_stats)


def room(x, y, yaw, n=180):
    """車在 (x, y, yaw) 看到的 4 m × 3 m 房間（中間有一根柱子讓前後左右不對稱）掃描點，車體座標。"""
    walls = [((-2, -1.5), (2, -1.5)), ((2, -1.5), (2, 1.5)), ((2, 1.5), (-2, 1.5)), ((-2, 1.5), (-2, -1.5)),
             ((0.8, 0.4), (1.1, 0.4)), ((0.8, 0.4), (0.8, 0.8))]
    points = []
    for i in range(n):
        a = yaw + 2 * math.pi * i / n
        d = np.array([math.cos(a), math.sin(a)])
        best = math.inf
        for p, q in walls:
            p, e = np.array(p, float), np.array(q, float) - p
            det = d[0] * -e[1] + d[1] * e[0]
            if abs(det) < 1e-9:
                continue
            r = p - (x, y)
            t = (r[0] * -e[1] + r[1] * e[0]) / det
            u = (d[0] * r[1] - d[1] * r[0]) / det
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        if math.isfinite(best):
            points.append((best * math.cos(a - yaw), best * math.sin(a - yaw)))
    return np.array(points)


class GyroBiasTest(unittest.TestCase):
    def test_mean_and_spread_of_a_still_gyro(self):
        rng = random.Random(0)
        mean, std = gyro_bias([(i * 0.1, 0.02 + rng.gauss(0, 0.005)) for i in range(600)])
        self.assertAlmostEqual(mean, 0.02, delta=0.001)
        self.assertAlmostEqual(std, 0.005, delta=0.001)

    def test_too_little_data_is_an_error_not_zero(self):
        for samples in ([], [(0.0, 0.0)] * 99):
            with self.assertRaises(ValueError):
                gyro_bias(samples)


class DeadbandTest(unittest.TestCase):
    def test_smallest_moving_command_and_turn_ratio(self):
        steps = [(c / 10, 0.0 if c < 4 else c / 10 * 0.5) for c in range(1, 11)]
        minimum, ratio = deadband(steps)
        self.assertAlmostEqual(minimum, 0.4)
        self.assertAlmostEqual(ratio, 0.5)

    def test_one_noisy_blip_below_the_deadband_is_not_movement(self):
        steps = [(0.1, 0.0), (0.2, 0.09), (0.3, 0.0), (0.4, 0.2), (0.5, 0.25)]
        self.assertAlmostEqual(deadband(steps)[0], 0.4)

    def test_never_moving_reports_none(self):
        self.assertEqual(deadband([(0.5, 0.001), (1.0, -0.002)]), (None, 0.0))

    def test_no_data_is_an_error(self):
        with self.assertRaises(ValueError):
            deadband([])


class LatencyTest(unittest.TestCase):
    CMD = [(t / 20, 0.0 if t < 20 else 1.0) for t in range(80)]       # 1.0 s 時起步

    def test_delay_from_command_step_to_response(self):
        resp = [(t / 10, 0.0 if t < 16 else 0.8) for t in range(40)]  # 1.6 s 有反應
        self.assertAlmostEqual(latency(self.CMD, resp), 0.6)

    def test_bias_before_the_step_is_not_a_response(self):
        resp = [(t / 10, 0.03 if t < 14 else 0.8) for t in range(40)]
        self.assertAlmostEqual(latency(self.CMD, resp), 0.4)

    def test_no_response_or_no_command_is_an_error(self):
        with self.assertRaises(ValueError):
            latency(self.CMD, [(t / 10, 0.0) for t in range(40)])
        with self.assertRaises(ValueError):
            latency([(0.0, 0.0)], [(0.0, 1.0)])


class ScanTest(unittest.TestCase):
    def test_scan_matching_recovers_the_motion(self):
        dx, dy, dyaw = scan_motion(room(0, 0, 0), room(0.3, -0.05, 0.15), (0.2, 0.0, 0.1))
        self.assertAlmostEqual(dx, 0.3, delta=0.01)
        self.assertAlmostEqual(dy, -0.05, delta=0.01)
        self.assertAlmostEqual(dyaw, 0.15, delta=0.01)

    def test_too_few_points_is_an_error(self):
        with self.assertRaises(ValueError):
            scan_motion(room(0, 0, 0)[:10], room(0, 0, 0), (0.0, 0.0, 0.0))

    def test_relative_pose_is_in_the_first_pose_frame(self):
        dx, dy, dyaw = relative_pose((1.0, 1.0, math.pi / 2), (1.0, 2.0, math.pi))
        self.assertAlmostEqual(dx, 1.0)
        self.assertAlmostEqual(dy, 0.0)
        self.assertAlmostEqual(dyaw, math.pi / 2)

    def test_straight_run_speed_ratio_and_yaw_drift(self):
        ratio, drift = straight_stats(0.2, 4.0, (0.6, 0.02, 0.4))
        self.assertAlmostEqual(ratio, math.hypot(0.6, 0.02) / 0.8)
        self.assertAlmostEqual(drift, 0.1)


class StopSignalTest(unittest.TestCase):
    def test_interrupt_kill_and_hangup_all_reach_the_stop_path(self):
        names = [n for n in ("SIGINT", "SIGTERM", "SIGHUP") if hasattr(signal, n)]
        before = {n: signal.getsignal(getattr(signal, n)) for n in names}
        try:
            signal.signal(signal.SIGINT, signal.SIG_IGN)   # 背景啟動時的狀態
            stop_on_signals()
            for name in names:
                with self.assertRaises(KeyboardInterrupt, msg=name):
                    signal.raise_signal(getattr(signal, name))
        finally:
            for name, handler in before.items():
                signal.signal(getattr(signal, name), handler)

    def test_second_interrupt_does_not_cut_the_stop_short(self):
        names = [n for n in ("SIGINT", "SIGTERM", "SIGHUP") if hasattr(signal, n)]
        before = {n: signal.getsignal(getattr(signal, n)) for n in names}
        sent = []

        def send(v, w):
            sent.append((v, w))
            signal.raise_signal(signal.SIGINT)          # 停車中又按一次 Ctrl+C

        car = SimpleNamespace(send=send, node=SimpleNamespace(destroy_node=lambda: None),
                              rclpy=SimpleNamespace(shutdown=lambda: None))
        try:
            stop_on_signals()
            Car.close(car)
        finally:
            for name, handler in before.items():
                signal.signal(getattr(signal, name), handler)
        self.assertEqual(sent, [(0.0, 0.0)] * 10)


if __name__ == "__main__":
    unittest.main()
