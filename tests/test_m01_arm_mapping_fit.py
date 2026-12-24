"""tools/m01_arm_mapping_fit.py 的測試（M01）。不需要 ROS。"""
import contextlib
import io
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "tools"))
from m01_arm_mapping_fit import fit_joint, main  # noqa: E402


class FitJointTest(unittest.TestCase):
    def test_recovers_positive_sign_and_zero(self):
        # unity = +1 * (real - 168)：模擬目前的夾爪暫定值
        fit = fit_joint([(168.0, 0.0), (228.0, 60.0), (200.0, 32.0)])
        self.assertEqual(fit["sign"], 1)
        self.assertAlmostEqual(fit["real_zero_deg"], 168.0)
        self.assertAlmostEqual(fit["slope"], 1.0)
        for r in fit["residuals_deg"]:
            self.assertAlmostEqual(r, 0.0)

    def test_recovers_negative_sign(self):
        # unity = -1 * (real - 120)
        fit = fit_joint([(60.0, 60.0), (120.0, 0.0), (180.0, -60.0)])
        self.assertEqual(fit["sign"], -1)
        self.assertAlmostEqual(fit["real_zero_deg"], 120.0)

    def test_result_round_trips_through_arm_sim_mapping_formula(self):
        # 擬合結果代回 arm_sim_mapping.yaml 的換算式（unity_codec.ArmSimMapping），要得到原本的 Unity 角度
        pairs = [(40.0, -80.0), (100.0, -20.0), (150.0, 30.0)]
        fit = fit_joint(pairs)
        for real, unity in pairs:
            self.assertAlmostEqual(fit["sign"] * (real - fit["real_zero_deg"]), unity)

    def test_noisy_photo_matching_shows_residuals(self):
        fit = fit_joint([(60.0, 62.0), (120.0, 118.0), (180.0, 181.0)])
        self.assertEqual(fit["sign"], 1)
        self.assertLess(max(abs(r) for r in fit["residuals_deg"]), 3.0)

    def test_not_one_to_one_is_visible_in_slope(self):
        # 負對照：Unity 轉 2 倍時斜率要明顯不是 1，殘差也變大（工具會 exit 1）
        fit = fit_joint([(0.0, 0.0), (30.0, 60.0), (60.0, 120.0)])
        self.assertAlmostEqual(fit["slope"], 2.0)
        self.assertGreater(max(abs(r) for r in fit["residuals_deg"]), 5.0)

    def test_needs_two_points_and_span(self):
        with self.assertRaises(ValueError):
            fit_joint([(100.0, 0.0)])
        with self.assertRaises(ValueError):
            fit_joint([(100.0, 0.0), (110.0, 10.0)])



class MainExitCodeTest(unittest.TestCase):
    def _run(self, text: str) -> int:
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "pairs.yaml"
            path.write_text(text, encoding="utf-8")
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                return main([str(path)])

    GOOD = ("arm_1_joint: [[60, 60], [100, 100]]\n"
            "arm_2_joint: [[40, 140], [80, 100]]\n"
            "gripper_joint: [[168, 0], [228, 60]]\n")

    def test_one_to_one_passes(self):
        self.assertEqual(self._run(self.GOOD), 0)

    def test_slope_08_with_small_residual_fails(self):
        # 負對照：2 個點、斜率 0.8 時殘差只有 ±4°（< 5°），以前會 exit 0
        text = self.GOOD.replace("[[60, 60], [100, 100]]", "[[60, 60], [100, 92]]")
        self.assertEqual(self._run(text), 1)

    def test_missing_joint_fails(self):
        text = "\n".join(line for line in self.GOOD.splitlines() if not line.startswith("gripper_joint"))
        self.assertEqual(self._run(text), 2)


if __name__ == "__main__":
    unittest.main()
