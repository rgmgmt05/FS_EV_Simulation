"""Offline unit and negative-control tests for initial B1 rotational compatibility."""

import csv
import importlib.util
from pathlib import Path
import unittest

SRC = Path(__file__).with_name("audit_b1_startup_energy.py")
spec = importlib.util.spec_from_file_location("audit_b1_startup_energy", SRC)
audit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)

PARAM = {"radius": 0.231, "gearRatio": 1.55, "chainRatio": 3.4,
         "motorJ": 0.013, "diffJ": 0.045, "sideJ": 0.028,
         "wheelJ": 0.47, "shaftK": 1400, "shaftC": 3.5}
LABELS = ("Rotor", "GearOut", "Carrier", "RL_Sun", "RR_Sun", "RL_Wheel", "RR_Wheel")


def sample(correct):
    vehicle = 18.0
    wheel = vehicle/PARAM["radius"]
    ideal = (wheel*PARAM["gearRatio"]*PARAM["chainRatio"], wheel*PARAM["chainRatio"],
             wheel, wheel, wheel, wheel, wheel)
    archived = (26.689025125961518, 17.21872588771711, 5.064331143446209,
                5.064331143446209, 5.064331143446209, wheel, wheel)
    values = ideal if correct else archived
    return {"Case":"Braking", "Vehicle_mps":str(vehicle), "RL_Twist_rad":"0",
            "RR_Twist_rad":"0", **{f"{key}_rad_s":str(x) for key,x in zip(LABELS,values)}}


class InitializationAuditTests(unittest.TestCase):
    def test_known_archived_braking_fails_and_internal_ratios_pass(self):
        result = audit.audit_row(sample(False), PARAM)
        self.assertEqual(result["status"], "FAIL")
        self.assertAlmostEqual(result["measured_rad_s"]["RL_Wheel"], 77.92207792207792)
        self.assertGreater(result["rotor_kinetic_shortfall_J"], 1090)
        self.assertGreater(result["initial_shaft_damper_dissipation_W"], 37000)
        self.assertLess(max(map(abs,result["internal_ratio_residuals_rad_s"].values())), 1e-9)

    def test_consistent_start_passes_and_has_no_shaft_damping(self):
        result = audit.audit_row(sample(True), PARAM)
        self.assertEqual(result["status"], "PASS")
        self.assertAlmostEqual(result["initial_shaft_damper_dissipation_W"], 0)
        self.assertAlmostEqual(result["rotor_kinetic_shortfall_J"], 0)

    def test_mutated_motor_speed_detected(self):
        row = sample(True)
        row["Rotor_rad_s"] = str(float(row["Rotor_rad_s"])+0.1)
        self.assertEqual(audit.audit_row(row,PARAM)["status"], "FAIL")

    def test_nonfinite_measured_speed_rejected(self):
        row=sample(True)
        row["Carrier_rad_s"] = "nan"
        with self.assertRaises(ValueError):
            audit.audit_row(row, PARAM)

    def test_positive_and_passive_parameters_required(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/"params.csv"
            with path.open("w",newline="") as stream:
                writer=csv.writer(stream)
                writer.writerow(["name","value"])
                for k,v in {**PARAM,"shaftC":-3.5}.items():writer.writerow([k,v])
            with self.assertRaises(ValueError):
                audit.read_parameters(path)

    def test_expected_mismatch_vanishes_for_zero_speed(self):
        row=sample(True)
        row["Vehicle_mps"]="0"
        for k in LABELS:row[k+"_rad_s"]="0"
        self.assertEqual(audit.audit_row(row,PARAM)["status"],"PASS")

    def test_physical_archive_is_loaded_and_known_cases_fail(self):
        parameters=audit.read_parameters(audit.PARAMETERS)
        report=audit.audit_table(audit.INITIAL_STATES,parameters)
        names={row["case"] for row in report["rows"]}
        self.assertEqual(names, {"Braking", "Refine_A_Braking",
                                 "Refine_B_Braking", "Refine_C_Braking", "Coast"})
        self.assertEqual(report["overall"],"FAIL")
        self.assertTrue(all(row["status"]=="FAIL" for row in report["rows"]))
        braking=next(row for row in report["rows"] if row["case"]=="Braking")
        self.assertAlmostEqual(braking["measured_rad_s"]["Rotor"], 26.689025125961518)
        self.assertGreater(braking["initial_shaft_damper_dissipation_W"], 37000)

    def test_ratio_mismatch_fails_even_within_speed_tolerance(self):
        row=sample(True)
        row["GearOut_rad_s"]=str(float(row["GearOut_rad_s"])+0.02)
        result=audit.audit_row(row,PARAM)
        self.assertLess(result["max_abs_error_rad_s"],result["pass_tolerance_rad_s"])
        self.assertGreater(result["max_internal_ratio_residual_rad_s"],
                           result["internal_ratio_tolerance_rad_s"])
        self.assertEqual(result["status"],"FAIL")


if __name__=="__main__":
    unittest.main()
