"""沿軌跡倒退與巡邏脫困的「看不清車尾」判斷（_sense.rear_blind；D34，N01 第八趟）。

第七、八趟與 teleop 三個 bag 的車尾 NaN 全是前後都有效的單條（MS200 隨機掉點），嚴格判斷時 54–56% 的 scan 都被當成
看不清，第八趟四次沿軌跡倒退全部因此改用備案。負對照：連續兩條以上的 NaN、≤ range_min、射線不夠仍算看不清。
需要 ROS（_sense 匯入 rclpy、tf2_ros），缺了就明確失敗。
"""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2" / "wildbot_team_ros"))
from wildbot_team_ros._sense import rear_blind  # noqa: E402

INC = math.radians(0.8)
ANGLES = np.arange(450) * INC - math.pi          # 全圈，0 號在車尾 −180°
RMIN = 0.05


def scan(value=1.0):
    return np.full(len(ANGLES), value, dtype=float)


def rear_index(deg):
    return int(np.argmin(np.abs(np.angle(np.exp(1j * (ANGLES - math.radians(deg)))))))


class RearBlindTest(unittest.TestCase):
    def test_clear_rear_is_seen(self):
        self.assertFalse(rear_blind(scan(), ANGLES, RMIN, INC))

    def test_isolated_nan_is_tolerated(self):
        r = scan()
        for deg in (-175.6, 152.9, 180.0):           # 第八趟失敗當下的角度，含跨 ±180° 接縫
            r[rear_index(deg)] = np.nan
        self.assertFalse(rear_blind(r, ANGLES, RMIN, INC))

    def test_isolated_nan_next_to_no_hit_is_tolerated(self):
        r = scan(np.inf)                               # +inf＝沒打到（REP 117），算看得到
        r[rear_index(170.0)] = np.nan
        self.assertFalse(rear_blind(r, ANGLES, RMIN, INC))

    def test_two_adjacent_nans_are_blind(self):
        r = scan()
        i = rear_index(170.0)
        r[i] = r[i + 1] = np.nan
        self.assertTrue(rear_blind(r, ANGLES, RMIN, INC))

    def test_nan_next_to_too_close_is_blind(self):
        r = scan()
        i = rear_index(170.0)
        r[i] = np.nan
        r[i + 1] = 0.03
        self.assertTrue(rear_blind(r, ANGLES, RMIN, INC))

    def test_too_close_is_blind(self):
        r = scan()
        r[rear_index(-160.0)] = 0.04
        self.assertTrue(rear_blind(r, ANGLES, RMIN, INC))

    def test_nan_outside_rear_is_ignored(self):
        r = scan()
        r[rear_index(0.0)] = r[rear_index(0.0) + 1] = np.nan
        self.assertFalse(rear_blind(r, ANGLES, RMIN, INC))

    def test_too_few_rays_is_blind(self):
        sparse = ANGLES[::3]
        self.assertTrue(rear_blind(np.ones(len(sparse)), sparse, RMIN, INC))


if __name__ == "__main__":
    unittest.main()
