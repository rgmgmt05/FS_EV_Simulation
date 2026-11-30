"""Unified Gate B registrations, evidence and memory-safety regression checks.

Pure Python; verifies actual merged source and keeps mathematical/numerical
execution from being mislabeled as a completed Simscape Full runtime.
"""
import ast
from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parents[1]
RUNNER=ROOT/"tools/gate_b.py"
MATLAB=ROOT/"fs_gate_b.m"
WORKFLOW=ROOT/".github/workflows/full-vehicle-integrated.yml"


def constant(name):
    module=ast.parse(RUNNER.read_text(encoding="utf-8"))
    for node in module.body:
        if isinstance(node,ast.Assign):
            if any(isinstance(t,ast.Name) and t.id==name for t in node.targets):
                return ast.literal_eval(node.value)
    raise AssertionError("Missing or nonliteral: "+name)


class FullGateIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.runner=RUNNER.read_text(encoding="utf-8")
        cls.matlab=MATLAB.read_text(encoding="utf-8")
        cls.workflow=WORKFLOW.read_text(encoding="utf-8")

    def test_one_unique_inventory_registers_all_source_fixtures(self):
        suites=constant("SUITES")
        self.assertEqual(len(suites),len(set(suites)))
        expected={"b1-startup","b2-startup","b2-native-assembly","b2-geometry",
                  "b2-full-compile","full-wrench-bookkeeping","full-tire-contact",
                  "full-contact-body-balance","full-spring-causality"}
        self.assertTrue(expected.issubset(set(suites)),expected-set(suites))

    def test_entry_dispatch_invokes_all_three_real_matlab_physics_fixtures(self):
        for suite,fn in (
            ("full-wrench-bookkeeping","verify_full_wrench_bookkeeping"),
            ("full-tire-contact","verify_full_tire_contact"),
            ("full-contact-body-balance","verify_full_contact_body_balance"),
        ):
            self.assertIn('elseif suite=="'+suite+'"',self.runner)
            self.assertIn(fn+"(folder);",self.runner)
            self.assertTrue((ROOT/"tools"/(fn+".m")).exists())

    def test_full_spring_stays_under_full_memory_admission_policy(self):
        full=constant("FULL_MODEL_SUITES")
        self.assertIn("full-spring-causality",full)
        self.assertIn("full-smoke",full)
        self.assertIn("b2-full-compile",full)
        self.assertIn("FULL_MODEL_START_BYTES = 6144 * MIB",self.runner)
        self.assertIn("if suite in FULL_MODEL_SUITES:",self.runner)
        self.assertIn("return max(FULL_MODEL_START_BYTES, reserve + memory)",self.runner)

    def test_no_accidental_loss_of_protected_supervisor_semantics(self):
        self.assertIn("import gate_b_windows",self.runner)
        self.assertIn("def minimum_start_memory(",self.runner)
        self.assertIn('"HOST_MEMORY_LOW"',self.runner)
        self.assertIn('"BUSY"',self.runner)
        self.assertIn('"MEMORY_LIMIT"',self.runner)

    def test_wrench_export_and_three_spring_runs_coexist_in_matlab(self):
        self.assertIn("fsd.exportFullWrenchHistory(raw,",self.matlab)
        self.assertIn('elseif suite=="full-spring-causality"',self.matlab)
        for scale in ("SpringScale=1,PreserveSpringPreload=1",
                      "SpringScale=0.75,PreserveSpringPreload=1",
                      "SpringScale=1.25,PreserveSpringPreload=1"):
            self.assertIn(scale,self.matlab)
        self.assertIn("fsd.checkSpringCausality(normal,soft,stiff,",self.matlab)

    def test_default_spring_mode_does_not_change_legacy_builds(self):
        code=(ROOT/"fs_build_detailed.m").read_text(encoding="utf-8")
        self.assertIn("assignin(ws,'PreserveSpringPreload',0)",code)
        self.assertIn("assignin(ws,'SpringScale',1)",code)

    def test_one_ci_pipeline_runs_python_octave_and_preserves_evidence(self):
        self.assertIn("test_full_core_octave",self.workflow)
        self.assertIn("actions/upload-artifact@v4",self.workflow)
        self.assertIn("test_audit_b1_startup_energy.py",self.workflow)
        self.assertIn("test_audit_full_wrench_power.py",self.workflow)
        self.assertIn("test_full_spring_source_contract.py",self.workflow)
        self.assertIn("  push:\n    branches: [main]", self.workflow)
        self.assertIn("  pull_request:\n    branches: [main]", self.workflow)
        self.assertIn("git archive HEAD", self.workflow)
        self.assertNotIn("git fetch", self.workflow)


if __name__=="__main__":
    unittest.main()
