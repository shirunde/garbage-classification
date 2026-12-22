import unittest
from pathlib import Path

import numpy as np

from control.calibration import CalibrationError
from control.measured_mat import MeasuredMat, audit_residuals
from scripts.check_measured_mat import compare_sample


class MeasuredMatTests(unittest.TestCase):
    def setUp(self):
        self.mat = MeasuredMat(Path(__file__).resolve().parents[1] / "config/qst-mat.json")

    def test_survey_cross_and_far_edge(self):
        for point, expected in [((275, 254), (0, 260)), ((39, 55), (-80, 340)),
                                ((517, 67), (80, 340))]:
            np.testing.assert_allclose(self.mat.ground(point, (0, 0)), expected, atol=.5)

    def test_shift_and_cube_contact(self):
        a = self.mat.estimate([215, 90, 335, 254], (0, 0))
        b = self.mat.estimate([207, 100, 327, 264], (-8, 10))
        np.testing.assert_allclose(a["xy_mm"], [0, 275], atol=.5)
        self.assertEqual(a["xy_mm"], b["xy_mm"])

    def test_estimated_near_block_flagged(self):
        result = self.mat.estimate([205, 288, 342, 461], (-3.61, 7.5))
        self.assertTrue(result["near_side_extrapolated"])
        self.assertAlmostEqual(result["xy_mm"][1], 215, delta=1)

    def test_invalid_and_overhanging(self):
        for box in ([1, 80, 4, 135], [10, 10, 80, 480], [100, 100, 90, 180],
                    [130, 40, 215, float("nan")], [200, 20, 330, 80]):
            with self.assertRaises(CalibrationError):
                self.mat.estimate(box, (0, 0))

    def test_border_registration(self):
        gray = np.full((480, 640), 255, dtype=np.uint8)
        gray[55:58, 75:123] = gray[62:65, 402:475] = 0
        gray[165:220, 544:549] = gray[325:375, 573:577] = 0
        np.testing.assert_allclose(self.mat.register(gray), [0, 0])
        gray[55:58, :] = 255
        with self.assertRaises(CalibrationError):
            self.mat.register(gray)

    def test_mismatched_photo(self):
        with self.assertRaises(CalibrationError):
            compare_sample({"box_px": [100, 100, 200, 200]}, ((175, 154), [], []))

    def test_leave_one_out(self):
        samples = [dict(xy_mm=[0, y], raw_ik_deg=[90, 30, 30, 40, 90],
                        taught_deg=[91, y/10, 40, 37, 269]) for y in range(240, 290, 10)]
        self.assertEqual(audit_residuals(samples)["leave_one_out_max_deg_j1_to_j4"], [0]*4)
        samples[2]["taught_deg"][1] += 8
        self.assertEqual(audit_residuals(samples)["leave_one_out_max_deg_j1_to_j4"][1], 8)
