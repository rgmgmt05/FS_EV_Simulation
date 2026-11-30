"""Independent static-load physics oracle unit and negative controls."""

import importlib.util
import math
from pathlib import Path
import unittest

FILE=Path(__file__).with_name("audit_full_static_loads.py")
spec=importlib.util.spec_from_file_location("audit_full_static_loads",FILE)
audit=importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


class LoadDistributionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p=audit.read_parameters()

    def test_all_four_contacts_balance_weight_roll_and_pitch(self):
        result=audit.equilibrium(self.p)
        self.assertAlmostEqual(result["vertical_force_residual_N"],0,places=9)
        for value in result["cg_moment_residual_Nm"]:
            self.assertAlmostEqual(value,0,places=9)
        self.assertEqual(set(result["result_normal_N"]),set(audit.CORNERS))
        self.assertGreater(min(result["result_normal_N"].values()),0)

    def test_arbitrary_yaw_keeps_static_equilibrium(self):
        for yaw in (-1.1,-0.3,0,0.6,2.7):
            result=audit.equilibrium(self.p,yaw=yaw)
            self.assertLess(abs(result["vertical_force_residual_N"]),1e-9)
            self.assertLess(max(map(abs,result["cg_moment_residual_Nm"])),1e-9)

    def test_independent_front_rear_normal_and_penetration(self):
        r=audit.equilibrium(self.p)
        sprung=self.p["mass"]-2*(self.p["muF"]+self.p["muR"])
        front=self.p["muF"]*self.p["g"]+sprung*self.p["g"]*self.p["b"]/(2*(self.p["a"]+self.p["b"]))
        rear=self.p["muR"]*self.p["g"]+sprung*self.p["g"]*self.p["a"]/(2*(self.p["a"]+self.p["b"]))
        self.assertAlmostEqual(r["initial_normal_N"]["FL"],front)
        self.assertAlmostEqual(r["initial_normal_N"]["FR"],front)
        self.assertAlmostEqual(r["initial_normal_N"]["RL"],rear)
        self.assertAlmostEqual(r["initial_penetration_m"]["RR"],rear/self.p["tireK"])

    def test_heave_has_restoring_vertical_force(self):
        change=0.001
        result=audit.equilibrium(self.p,heave=change)
        self.assertAlmostEqual(result["vertical_force_residual_N"],
                               -4*self.p["tireK"]*change,places=9)

    def test_single_corner_road_bump_changes_only_that_support(self):
        baseline=audit.equilibrium(self.p)["result_normal_N"]
        for idx,corner in enumerate(audit.CORNERS):
            bumps=[0.0]*4
            bumps[idx]=0.002
            new=audit.equilibrium(self.p,ground_bumps=bumps)["result_normal_N"]
            for tag in audit.CORNERS:
                increment=self.p["tireK"]*0.002 if tag==corner else 0.0
                self.assertAlmostEqual(new[tag]-baseline[tag],increment,places=9)

    def test_missing_corner_breaks_force_and_moment_balance(self):
        nominal=audit.equilibrium(self.p)
        lifted=audit.equilibrium(self.p,missing=("FL",))
        self.assertEqual(lifted["result_normal_N"]["FL"],0)
        self.assertAlmostEqual(lifted["vertical_force_residual_N"],
                               -nominal["initial_normal_N"]["FL"],places=9)
        self.assertGreater(max(map(abs,lifted["cg_moment_residual_Nm"])),10)

    def test_bad_road_input_is_rejected(self):
        with self.assertRaises(ValueError):
            audit.equilibrium(self.p,ground_bumps=[0,0,float("nan"),0])
        with self.assertRaises(ValueError):
            audit.equilibrium(self.p,missing=("TIRE_X",))


if __name__=="__main__":
    unittest.main()
