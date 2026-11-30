"""Negative controls for host-evidence-only B1 startup mode comparison."""

import csv
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

FILE = Path(__file__).with_name("compare_b1_start_modes.py")
spec = importlib.util.spec_from_file_location("compare_b1_start_modes", FILE)
audit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


class ModeComparisonTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def make_case(self, mode, outcome="PASS", warn="", error=0.0, omit_warnings=False):
        case = self.root / (mode + "-" + str(len(list(self.root.iterdir()))))
        case.mkdir()
        (case/"evidence.json").write_text(json.dumps({
            "suite": "b1-startup", "driveline_start": mode,
            "status": outcome, "revision": "tested-fixture",
        }),encoding="utf-8")
        if outcome != "PASS":
            return case
        directory = case/"checkout"/"results"/"native-coupling"/"b1-startup"
        directory.mkdir(parents=True)
        with (directory/"initial-states.csv").open("w",newline="",encoding="utf-8") as output:
            writer=csv.DictWriter(output,fieldnames=("Quantity","Unit","Expected","Measured","AbsoluteError","Tolerance"))
            writer.writeheader()
            for name in audit.EXPECTED_QUANTITIES:
                writer.writerow({"Quantity":name,"Unit":"rad/s", "Expected":0, "Measured":0,
                                 "AbsoluteError":error if name=="Rotor" else 0, "Tolerance":0.05})
        if not omit_warnings:
            (directory/"initialization-warnings.txt").write_text(warn,encoding="utf-8")
        return case

    def test_two_verified_modes_can_be_compared(self):
        rest=self.make_case("rest")
        choice=self.make_case("locked-rotor")
        report=audit.compare([rest,choice])
        self.assertTrue(report["ready_to_choose_initialization"])
        self.assertEqual(set(report["missing_modes"]),{"stock","unlocked-left-sun"})
        self.assertTrue(all(item["status"]=="PASS" for item in report["cases"]))

    def test_low_memory_case_does_not_count_as_simulation(self):
        blocked=self.make_case("stock","HOST_MEMORY_LOW")
        report=audit.compare([self.make_case("rest"),blocked])
        self.assertFalse(report["ready_to_choose_initialization"])
        self.assertEqual(report["cases"][1]["status"],"BLOCKED")

    def test_initialization_warning_rejects_nominal_numeric_targets(self):
        case=self.make_case("stock",warn="High priority target relaxed\n")
        item=audit.inspect_case(case)
        self.assertEqual(item["status"],"FAIL")
        self.assertEqual(item["initialization_warnings"],1)

    def test_target_tolerance_violation_is_rejected(self):
        item=audit.inspect_case(self.make_case("unlocked-left-sun",error=0.1))
        self.assertEqual(item["status"],"FAIL")
        self.assertAlmostEqual(item["max_normalized_target_error"],2)

    def test_missing_warn_log_is_incomplete_not_pass(self):
        item=audit.inspect_case(self.make_case("rest",omit_warnings=True))
        self.assertEqual(item["status"],"BLOCKED")

    def test_failing_rerun_cannot_be_hidden_by_old_pass(self):
        rest=self.make_case("rest")
        good=self.make_case("locked-rotor")
        failure=self.make_case("locked-rotor",warn="Invalid start")
        report=audit.compare([rest,good,failure])
        self.assertFalse(report["ready_to_choose_initialization"])
        self.assertNotIn("locked-rotor",report["modes_passing_all_submitted_cases"])


if __name__=="__main__":
    unittest.main()
