"""Physics and mutation tests for the Full spring preload control."""

import importlib.util
import math
from pathlib import Path
import unittest

F=Path(__file__).with_name("audit_full_spring_preload.py")
spec=importlib.util.spec_from_file_location("audit_full_spring_preload",F)
audit=importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


class FullSpringPreloadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p=audit.load_parameters()
        cls.l=audit.load_front_length()
        cls.ratio=audit.load_front_ratio()
        cls.report=audit.compare(cls.p,cls.l,cls.ratio)

    def test_pinned_knc_motion_ratio_matches_center_difference(self):
        self.assertTrue(0.50 < self.ratio < 0.54)
        self.assertAlmostEqual(self.ratio,0.519528326433554,places=9)

    def test_full_nominal_force_uses_knc_ratio_not_reduced_model_ratio(self):
        expected=(self.p["mass"]-2*(self.p["muF"]+self.p["muR"]))*self.p["g"]*self.p["b"] / (
            2*(self.p["a"]+self.p["b"])*self.ratio)
        self.assertAlmostEqual(self.report["front_spring_preload_N"],expected)
        self.assertGreater(expected,1000)

    def test_fixed_rest_length_changes_preload_for_each_perturbation(self):
        expected=self.report["front_spring_preload_N"]
        for item in self.report["cases"]:
            self.assertAlmostEqual(item["fixed_length_static_force_N"],
                                   item["spring_scale"]*expected,places=9)
        self.assertGreater(self.report["cases"][2]["fixed_length_preload_error_N"],260)
        self.assertLess(self.report["cases"][0]["fixed_length_preload_error_N"],-260)

    def test_matched_preload_is_invariant_under_stiffness_changes(self):
        expected=self.report["front_spring_preload_N"]
        for item in self.report["cases"]:
            self.assertAlmostEqual(item["preload_matched_static_force_N"],expected,places=9)
            self.assertLess(abs(item["preload_matched_error_N"]),1e-9)

    def test_nominal_scale_is_unchanged(self):
        nominal=self.report["cases"][1]
        self.assertAlmostEqual(nominal["preload_matched_natural_length_m"],
                               nominal["fixed_natural_length_m"],places=14)
        self.assertAlmostEqual(nominal["fixed_length_preload_error_N"],0,places=9)

    def test_matched_natural_length_changes_inverse_to_scale(self):
        base=self.report["nominal_natural_extension_m"]
        for item in self.report["cases"]:
            self.assertAlmostEqual(item["preload_matched_natural_length_m"]-self.l,
                                   base/item["spring_scale"],places=14)

    def test_negative_control_wrong_motion_ratio_changes_calibration(self):
        wrong=audit.compare(self.p,self.l,0.78)
        self.assertGreater(abs(wrong["front_spring_preload_N"]-
                               self.report["front_spring_preload_N"]),300)

    def test_zero_negative_nan_scale_rejected(self):
        for x in (0,-1,float("nan"),float("inf")):
            with self.assertRaises(ValueError):
                audit.compare(self.p,self.l,self.ratio,(x,))


if __name__=="__main__":
    unittest.main()
