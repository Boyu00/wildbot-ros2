"""S18：tools/s18_scan_noise.py 的統計部分（不需要 ROS；讀 bag 的部分要在容器內對實際 bag 跑）。"""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
import s18_scan_noise as sn  # noqa: E402


def _room(n=450, dist=1.5):
    return np.full(n, dist)


class BeamNoiseTest(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(0)

    def _scans(self, base, sigma, t=300):
        return base + self.rng.normal(0.0, sigma, size=(t, base.size))

    def test_recovers_known_sigma(self):
        rep = sn.summarize(self._scans(_room(), 0.01), np.arange(300) / 10.0, 0.05, 20.0)
        b = next(b for b in rep.bins if b.lo_m == 1.0)
        self.assertEqual(b.beams, 450)
        self.assertAlmostEqual(b.median_std_m, 0.01, delta=0.001)
        self.assertAlmostEqual(rep.rate_hz, 10.0, places=6)

    def test_distinguishes_10mm_from_20mm(self):
        # 負對照：雜訊加倍時要量得出來，不是固定回傳某個值。
        base = np.r_[np.full(225, 1.5), np.full(225, 3.0)]
        sigma = np.r_[np.full(225, 0.01), np.full(225, 0.02)]
        ranges = base + self.rng.normal(0.0, 1.0, size=(300, 450)) * sigma
        rep = sn.summarize(ranges, np.arange(300) / 10.0, 0.05, 20.0)
        near = next(b for b in rep.bins if b.lo_m == 1.0)
        far = next(b for b in rep.bins if b.lo_m == 2.0)
        self.assertAlmostEqual(near.median_std_m, 0.01, delta=0.0015)
        self.assertAlmostEqual(far.median_std_m, 0.02, delta=0.003)

    def test_outliers_do_not_inflate_std(self):
        ranges = self._scans(_room(), 0.01)
        ranges[::50, :] += 1.0     # 2% 的掃描整筆跳 1 m
        rep = sn.summarize(ranges, np.arange(300) / 10.0, 0.05, 20.0)
        b = next(b for b in rep.bins if b.lo_m == 1.0)
        self.assertLess(b.median_std_m, 0.013)

    def test_edge_beams_excluded(self):
        base = _room()
        base[200:] = 3.0           # 牆角：第 199、200 條在交界
        _, _, use, edge = sn.beam_noise(self._scans(base, 0.005), 0.05, 20.0)
        self.assertTrue(edge[199] and edge[200])
        self.assertFalse(use[199] or use[200])
        self.assertTrue(use[100] and use[300])

    def test_dropouts_counted_and_mostly_invalid_beams_skipped(self):
        ranges = self._scans(_room(), 0.01)
        ranges[:, 10] = math.inf           # 整段沒打到
        ranges[: 60, 20] = math.nan        # 20% 掉點，低於 min_valid_ratio 0.9
        ranges[0, 30] = 0.01               # 低於 range_min 也算無效
        rep = sn.summarize(ranges, np.arange(300) / 10.0, 0.05, 20.0)
        self.assertEqual(rep.always_invalid_beams, 1)
        self.assertAlmostEqual(rep.dropout_ratio, (300 + 60 + 1) / (300 * 450))
        _, _, use, _ = sn.beam_noise(ranges, 0.05, 20.0)
        self.assertFalse(use[10] or use[20])

    def test_rejects_single_scan(self):
        with self.assertRaises(ValueError):
            sn.beam_noise(np.ones((1, 10)), 0.05, 20.0)


class StaticWindowsTest(unittest.TestCase):
    def test_finds_still_segments_only(self):
        t = np.arange(0, 20, 0.1)
        v = np.where((t >= 5) & (t < 9), 0.2, 0.0)       # 5–9 s 在走
        w = np.where(t >= 15, 0.5, 0.0)                    # 15 s 起在轉
        wins = sn.static_windows(t, v, w)
        self.assertEqual(len(wins), 2)
        self.assertAlmostEqual(wins[0][0], 0.0)
        self.assertAlmostEqual(wins[0][1], 5.0, places=6)
        self.assertAlmostEqual(wins[1][0], 9.0, places=6)
        self.assertAlmostEqual(wins[1][1], 15.0, places=6)

    def test_short_still_segment_dropped(self):
        t = np.arange(0, 10, 0.1)
        v = np.where((t >= 4) & (t < 6), 0.0, 0.2)        # 只停 2 s
        self.assertEqual(sn.static_windows(t, v, np.zeros_like(t)), [])


if __name__ == "__main__":
    unittest.main()
