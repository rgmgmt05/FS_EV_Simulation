"""Host-independent regression checks for the sequential R2025b Full ladder."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import gate_b
import gate_b_ladder as ladder


class GuardedCompilationLadderTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.sha = "a" * 40

    def test_fixed_16_stage_order_never_runs_full_before_corner_compilation(self):
        names = [s.name for s in ladder.STAGES]
        self.assertEqual(len(names), len(set(names)))
        self.assertEqual(len(names), 16)
        self.assertEqual(names[:2], ["M0-startup", "M0-physical-ports"])
        self.assertLess(names.index("M1-native-four"), names.index("M1-diagram-chassis"))
        self.assertLess(names.index("M1-diagram-four"), names.index("M1-full-compile"))
        self.assertEqual(names[-1], "M1-full-short-smoke")

    def test_commands_use_existing_guard_and_immutable_sha(self):
        stage = ladder.STAGES[-2]
        cmd = ladder.command(stage, self.sha)
        self.assertEqual(cmd[0], sys.executable)
        self.assertEqual(Path(cmd[2]), ladder.GATE)
        self.assertIn("--ref", cmd)
        self.assertEqual(cmd[cmd.index("--ref") + 1], self.sha)
        self.assertEqual(cmd[cmd.index("--memory-mib") + 1], "4096")
        self.assertEqual(cmd[cmd.index("--reserve-mib") + 1], "3072")
        self.assertNotIn("--prepare-only", cmd)
        self.assertNotIn("--detach", cmd)

    def test_geometry_is_admitted_like_full_under_six_gib_budget(self):
        for suite in ("b2-native-assembly", "b2-geometry",
                      "b2-full-compile", "full-smoke"):
            self.assertIn(suite, gate_b.FULL_MODEL_SUITES)
            self.assertEqual(gate_b.minimum_start_memory(
                suite, 4096 * gate_b.MIB, 3072 * gate_b.MIB), 7168 * gate_b.MIB)
        self.assertEqual(gate_b.minimum_start_memory(
            "b2-startup", 4096 * gate_b.MIB, 3072 * gate_b.MIB), 3072 * gate_b.MIB)

    def test_changing_job_cap_or_reserve_below_safety_limits_fails(self):
        stage = ladder.STAGES[2]
        with self.assertRaises(ValueError):
            ladder.command(stage, self.sha, memory_mib=4097)
        with self.assertRaises(ValueError):
            ladder.command(stage, self.sha, reserve_mib=1024)

    def test_matlab_marker_and_revision_are_required_for_native_pass(self):
        stage = ladder.STAGES[0]
        evidence = {"revision": self.sha, "suite": stage.suite,
                    "status": "PASS", "matlab_marker": ["PASS", "R2025b"]}
        self.assertTrue(ladder.valid_evidence(evidence, stage, self.sha))
        self.assertFalse(ladder.valid_evidence({**evidence, "matlab_marker": []}, stage, self.sha))
        self.assertFalse(ladder.valid_evidence({**evidence, "revision": "b"*40}, stage, self.sha))
        self.assertFalse(ladder.valid_evidence({**evidence, "status": "OFFLINE_PASS"}, stage, self.sha))
        self.assertFalse(ladder.valid_evidence({**evidence, "suite": "b2-ports"}, stage, self.sha))

    def test_geometry_scope_must_match_verified_evidence(self):
        stage = ladder.STAGES[2]
        evidence = {"revision": self.sha, "suite": stage.suite,
                    "geometry_scope": "chassis", "status": "PASS",
                    "matlab_marker": ["PASS"]}
        self.assertTrue(ladder.valid_evidence(evidence, stage, self.sha))
        evidence["geometry_scope"] = "four"
        self.assertFalse(ladder.valid_evidence(evidence, stage, self.sha))

    def fake_stage(self, stage, sha, session, number, memory_mib, reserve_mib,
                   success=True):
        case = self.folder / (stage.name + "-case")
        case.mkdir(exist_ok=True)
        observed = {"revision": sha, "suite": stage.suite,
                    "geometry_scope": stage.geometry_scope,
                    "status": "PASS" if success else "HOST_MEMORY_LOW",
                    "matlab_marker": ["PASS"] if success else []}
        evidence = case / "evidence.json"
        evidence.write_text(json.dumps(observed), encoding="utf-8")
        return {"name": stage.name, "suite": stage.suite,
                "geometry_scope": stage.geometry_scope,
                "status": "PASS" if success else "STOP",
                "host_status": observed["status"],
                "reason": "" if success else "Host reserve denied",
                "evidence_path": str(evidence), "returncode": 0 if success else 3}

    def test_stops_at_first_failed_host_gate_before_starting_next(self):
        calls = []
        def invocation(*args):
            calls.append(args[0].name)
            return self.fake_stage(*args, success=len(calls) == 1)
        result = ladder.execute(self.sha, self.folder / "one",
                                stages=ladder.STAGES[:3], invocation=invocation)
        self.assertEqual(result["status"], "STOP")
        self.assertEqual(len(result["steps"]), 2)
        self.assertEqual(calls, ["M0-startup", "M0-physical-ports"])
        self.assertEqual(result["steps"][-1]["host_status"], "HOST_MEMORY_LOW")

    def test_resume_reuses_only_sha_verified_artifacts(self):
        session = self.folder / "resume"
        calls = []
        def first(*args):
            calls.append(args[0].name)
            return self.fake_stage(*args, success=len(calls)==1)
        ladder.execute(self.sha, session, stages=ladder.STAGES[:3], invocation=first)
        second_calls = []
        def next_run(*args):
            second_calls.append(args[0].name)
            return self.fake_stage(*args, success=True)
        result = ladder.execute(self.sha, session, stages=ladder.STAGES[:3],
                                invocation=next_run, resume=True)
        self.assertEqual(result["status"], "PASS_NATIVE_LADDER")
        self.assertEqual(second_calls, ["M0-physical-ports", "M1-native-chassis"])
        self.assertEqual(len(result["steps"]), 3)
        with self.assertRaises(ValueError):
            ladder.execute("b"*40, session, stages=ladder.STAGES[:1],
                           invocation=next_run, resume=True)

    def test_lost_prior_evidence_must_be_rerun(self):
        session = self.folder / "lost"
        ladder.execute(self.sha, session, stages=ladder.STAGES[:1],
                       invocation=lambda *a:self.fake_stage(*a, success=True))
        (self.folder/"M0-startup-case"/"evidence.json").unlink()
        count=[]
        def invoke(*args):
            count.append(1)
            return self.fake_stage(*args, success=True)
        ladder.execute(self.sha, session, stages=ladder.STAGES[:1],
                       invocation=invoke, resume=True)
        self.assertEqual(len(count),1)

    def test_read_only_plan_runs_without_windows_or_matlab(self):
        call = subprocess.run([sys.executable, "-B",
                               str(ladder.ROOT/"tools/gate_b_ladder.py")],
                              cwd=ladder.ROOT, capture_output=True, text=True)
        self.assertEqual(call.returncode, 0, call.stderr)
        plan = json.loads(call.stdout)
        self.assertEqual(plan["mode"],"PLAN_ONLY_NO_MATLAB")
        self.assertEqual(len(plan["stages"]),len(ladder.STAGES))


if __name__ == "__main__":
    unittest.main()
