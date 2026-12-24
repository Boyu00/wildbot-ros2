"""tools/filter_isolated_obstacles.py：建圖最後的 _nav 去掉孤立的單格深度障礙（N01）。

真資料對照（tests/data/maps 的實車地圖）：teleop1 手動清掉前的 _nav 要正好去掉組員 A 清的 (1.61, 0.25)；
第八趟的 2×2 橋階梯（近照確認是真的）不能去掉；(3.77, 0.33) 近照是平地，要去掉。
"""
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from filter_isolated_obstacles import cell_xy, isolated_groups, occupied, read_map  # noqa: E402

TOOL = ROOT / "tools" / "filter_isolated_obstacles.py"
DATA = ROOT / "tests" / "data" / "maps"


def removed_xy(laser_yaml, nav_yaml, max_cells=1, gap_cells=2):
    lm, li, _ = read_map(laser_yaml)
    nm, ni, _ = read_map(nav_yaml)
    groups = isolated_groups(occupied(lm, li), occupied(nm, ni), max_cells, gap_cells)
    return sorted(tuple(round(v, 2) for v in cell_xy(nm, ni.shape, r, c)) for g in groups for r, c in g)


class IsolatedGroupsTest(unittest.TestCase):
    def setUp(self):
        self.laser = np.zeros((20, 20), dtype=bool)
        self.laser[0, :] = True                     # 牆
        self.nav = self.laser.copy()

    def found(self, max_cells=1, gap=2):
        return sorted(tuple(map(tuple, g)) for g in isolated_groups(self.laser, self.nav, max_cells, gap))

    def test_single_cell_in_the_open_is_removed(self):
        self.nav[10, 10] = True
        self.assertEqual(self.found(), [((10, 10),)])

    def test_two_by_two_block_is_kept(self):          # 第八趟的橋階梯就是 2×2
        self.nav[10:12, 10:12] = True
        self.assertEqual(self.found(), [])

    def test_diagonal_pair_is_one_group_and_kept(self):
        self.nav[10, 10] = self.nav[11, 11] = True
        self.assertEqual(self.found(), [])

    def test_single_cell_next_to_wall_is_kept(self):  # 牆的延伸（低矮踢腳），不是孤立
        self.nav[2, 5] = True
        self.assertEqual(self.found(), [])

    def test_single_cell_beyond_wall_gap_is_removed(self):
        self.nav[3, 5] = True
        self.assertEqual(self.found(gap=2), [((3, 5),)])

    def test_laser_cells_are_never_candidates(self):
        self.assertEqual(self.found(max_cells=100), [])

    def test_max_cells_includes_bigger_groups(self):
        self.nav[10:12, 10:12] = True
        self.assertEqual(len(self.found(max_cells=4)), 1)

    def test_shape_mismatch_raises(self):
        with self.assertRaises(ValueError):
            isolated_groups(self.laser, self.nav[:10], 1, 2)


class RealMapsTest(unittest.TestCase):
    def test_teleop1_original_removes_exactly_the_hand_cleared_cell(self):
        d = DATA
        with tempfile.TemporaryDirectory() as tmp:
            nav = Path(tmp) / "nav.yaml"
            meta = yaml.safe_load((d / "field_1221_teleop1_nav.yaml").read_text(encoding="utf-8"))
            meta["image"] = str(d / "field_1221_teleop1_nav.orig.pgm")
            nav.write_text(yaml.safe_dump(meta), encoding="utf-8")
            self.assertEqual(removed_xy(d / "field_1221_teleop1.yaml", nav), [(1.61, 0.25)])

    def test_teleop1_cleaned_has_nothing_left(self):
        d = DATA
        self.assertEqual(removed_xy(d / "field_1221_teleop1.yaml", d / "field_1221_teleop1_nav.yaml"), [])

    def test_run8_keeps_bridge_stairs_and_removes_floor_cell(self):
        d = DATA
        removed = removed_xy(d / "field_1221_run8.yaml", d / "field_1221_run8_nav.yaml")
        self.assertEqual(removed, [(3.77, 0.33)])

    def test_run7_has_no_isolated_cells(self):
        d = DATA
        self.assertEqual(removed_xy(d / "field_1221_run7.yaml", d / "field_1221_run7_nav.yaml"), [])


class CommandLineTest(unittest.TestCase):
    def test_rewrites_nav_and_keeps_raw(self):
        d = DATA
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            for f in ("field_1221_run8.yaml", "field_1221_run8.pgm", "field_1221_run8_nav.yaml", "field_1221_run8_nav.pgm"):
                shutil.copy(d / f, tmp / f)
            cmd = [sys.executable, str(TOOL), "--map", str(tmp / "field_1221_run8.yaml"),
                   "--nav-map", str(tmp / "field_1221_run8_nav.yaml")]
            subprocess.run(cmd, check=True, capture_output=True)
            before = np.array(Image.open(d / "field_1221_run8_nav.pgm"))
            after = np.array(Image.open(tmp / "field_1221_run8_nav.pgm"))
            raw = np.array(Image.open(tmp / "field_1221_run8_nav_raw.pgm"))
            self.assertTrue((raw == before).all())
            self.assertEqual(int((after != before).sum()), 1)
            self.assertEqual(removed_xy(tmp / "field_1221_run8.yaml", tmp / "field_1221_run8_nav_raw.yaml"), [(3.77, 0.33)])
            again = subprocess.run(cmd, capture_output=True, text=True)
            self.assertEqual(again.returncode, 0)            # 濾過的圖再跑：已沒有孤立格，不動
            self.assertIn("0 群", again.stdout)


if __name__ == "__main__":
    unittest.main()
