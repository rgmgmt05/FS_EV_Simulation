"""Exercise the Gate B supervisor with real Windows jobs and Python stand-ins."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

import gate_b

if sys.platform == "win32":
    import gate_b_windows as windows


@unittest.skipUnless(sys.platform == "win32", "requires Windows Job Objects")
class TestGateBWatchdog(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.case = Path(temp.name)
        self.progress = {}

    def test_progress_reader_retries_transient_sharing_error(self):
        progress = Mock()
        progress.read_text.side_effect = [PermissionError("sharing violation"), '{"status":"RUNNING"}']
        self.assertEqual(gate_b.read_json(progress), {"status": "RUNNING"})
        self.assertEqual(progress.read_text.call_count, 2)

    def run_child(self, code, timeout=10, memory=256, reserve=0):
        def report(status, **fields):
            self.progress.update(status=status, **fields)

        return windows.run(
            [sys.executable, "-B", "-c", code], self.case, self.case,
            timeout, memory * windows.MIB, reserve, report,
        )

    def assert_exited(self, *pids):
        for pid in pids:
            deadline = time.monotonic() + 5
            while windows.process_identity(pid) and time.monotonic() < deadline:
                time.sleep(0.05)
            self.assertIsNone(windows.process_identity(pid), f"PID {pid} still alive")

    def test_child_exit_and_separate_streams(self):
        status = self.run_child(
            "import sys; print('stdout', flush=True); print('stderr', file=sys.stderr, flush=True)"
        )
        self.assertEqual(status, ("EXITED", 0))
        self.assertTrue(self.progress["tree_exit_confirmed"])
        self.assertEqual((self.case / "launcher.log").read_text().strip(), "stdout")
        self.assertEqual((self.case / "stderr.log").read_text().strip(), "stderr")

    def test_wall_timeout_kills_entire_tree(self):
        status = self.run_child(
            "import os, subprocess, sys, time; "
            "child=subprocess.Popen([sys.executable,'-B','-c','import time; time.sleep(60)']); "
            "print(os.getpid(), child.pid, flush=True); time.sleep(60)",
            timeout=2,
        )
        self.assertEqual(status, ("TIMEOUT", None))
        self.assertTrue(self.progress["tree_exit_confirmed"])
        self.assert_exited(*map(int, (self.case / "launcher.log").read_text().split()))

    def test_memory_limit_and_host_reserve(self):
        status = self.run_child(
            "import time\nchunks=[]\nfor i in range(20):\n"
            " try: chunks.append(bytearray(8*1024**2))\n"
            " except MemoryError: pass\n time.sleep(0.2)\ntime.sleep(60)",
            memory=64,
        )
        self.assertEqual(status, ("MEMORY_LIMIT", None))
        self.assertGreaterEqual(self.progress["peak_job_memory_bytes"], self.progress["memory_trigger_bytes"])
        self.assert_exited(self.progress["matlab_pid"])
        status = self.run_child("raise RuntimeError('must not start')", reserve=2**63)
        self.assertEqual(status, ("HOST_MEMORY_LOW", None))

    def test_job_rejects_allocation_beyond_cap(self):
        status = self.run_child(
            "import sys, time\ntry: data=bytearray(96*1024**2)\n"
            "except MemoryError: print('DENIED', flush=True)\n"
            "else: print('ALLOCATED', flush=True)\ntime.sleep(1.2)",
            memory=64,
        )
        self.assertIn(status[0], ("EXITED", "MEMORY_LIMIT"))
        self.assertEqual((self.case / "launcher.log").read_text().strip(), "DENIED")

    def test_duplicate_worker_is_rejected(self):
        ready = self.case / "ready.txt"
        code = (
            "import sys,time; from pathlib import Path; "
            "sys.path.insert(0,sys.argv[1]); import gate_b_windows as g\n"
            "with g.single_run() as ok:\n"
            " assert ok\n Path(sys.argv[2]).touch()\n time.sleep(60)"
        )
        worker = subprocess.Popen(
            [sys.executable, "-B", "-c", code, str(Path(__file__).resolve().parent), str(ready)],
            creationflags=subprocess.CREATE_NO_WINDOW,
        )
        try:
            self.wait_for(ready.is_file)
            self.assertEqual(self.run_child("raise RuntimeError('must not start')"), ("BUSY", None))
            self.assertIsNotNone(windows.process_identity(worker.pid))
            self.assertFalse((self.case / "launcher.log").exists())
        finally:
            worker.terminate()
            worker.wait(timeout=5)

    def wait_for(self, condition):
        deadline = time.monotonic() + 10
        while not condition() and time.monotonic() < deadline:
            time.sleep(0.05)
        self.assertTrue(condition())

    def make_worker_case(self, code, timeout=15):
        (self.case / "checkout" / "results").mkdir(parents=True)
        gate_b.write_json(self.case / "evidence.json", {"suite": "stand-in", "revision": "test"})
        gate_b.write_json(self.case / gate_b.REQUEST, {
            "command": [sys.executable, "-B", "-c", code],
            "timeout_seconds": timeout, "memory_bytes": 256 * windows.MIB, "reserve_bytes": 0,
        })

    def read_progress(self):
        path = self.case / gate_b.PROGRESS
        return gate_b.read_json(path) if path.is_file() else {}

    def test_low_host_memory_refuses_startup_without_preparing_snapshot(self):
        argv = ["gate_b.py", "--suite", "b2-startup", "--timeout-sec", "45",
                "--reserve-mib", "3072", "--detach"]
        with patch.object(sys, "argv", argv), \
                patch.object(windows, "available_memory", return_value=1024 * windows.MIB), \
                patch.object(gate_b.gate_a, "new_case", return_value=(self.case, {})), \
                patch.object(gate_b.gate_a, "prepare") as prepare, \
                patch.object(gate_b, "start_detached") as worker:
            self.assertEqual(gate_b.main(), gate_b.EXIT_CODES["HOST_MEMORY_LOW"])
        prepare.assert_not_called()
        worker.assert_not_called()
        evidence = gate_b.read_json(self.case / "evidence.json")
        self.assertFalse(evidence["matlab_launched"])
        self.assertEqual(evidence["stage"], "before_snapshot")
        self.assertEqual(evidence["minimum_start_bytes"], 3072 * windows.MIB)

    def test_full_model_admission_budgets_for_peak_and_reserve(self):
        self.make_worker_case("raise RuntimeError('must not start')")
        gate_b.write_json(self.case / "evidence.json", {"suite": "b2-full-compile", "revision": "test"})
        request = gate_b.read_json(self.case / gate_b.REQUEST)
        request.update(memory_bytes=1024 * windows.MIB, reserve_bytes=2048 * windows.MIB)
        gate_b.write_json(self.case / gate_b.REQUEST, request)
        with patch.object(windows, "available_memory", return_value=4096 * windows.MIB), \
                patch.object(windows, "start_suspended") as start:
            self.assertEqual(gate_b.supervise(self.case), gate_b.EXIT_CODES["HOST_MEMORY_LOW"])
            start.assert_not_called()
        evidence = gate_b.read_json(self.case / "evidence.json")
        self.assertEqual(evidence["watchdog"]["minimum_start_bytes"], 6144 * windows.MIB)
        self.assertNotIn("matlab_pid", evidence["watchdog"])

    def start_through_short_lived_parent(self):
        code = (
            "import sys; from pathlib import Path; sys.path.insert(0,sys.argv[1]); "
            "import gate_b; print(gate_b.start_detached(Path(sys.argv[2])))"
        )
        return int(subprocess.check_output(
            [sys.executable, "-B", "-c", code, str(Path(__file__).resolve().parent), str(self.case)],
            text=True, timeout=10,
        ))

    def test_detached_status_survives_spawning_parent(self):
        self.make_worker_case(
            "import time; from pathlib import Path; time.sleep(1.5); "
            f"Path('results/{gate_b.MARKER}').write_text('PASS\\nPython stand-in\\n', encoding='utf-8')"
        )
        worker_pid = self.start_through_short_lived_parent()
        self.wait_for(lambda: self.read_progress().get("status") == "RUNNING")
        self.assertIsNotNone(windows.process_identity(worker_pid))
        self.wait_for(lambda: self.read_progress().get("status") == "PASS")
        self.assert_exited(worker_pid)
        progress = self.read_progress()
        self.assertTrue(progress["tree_exit_confirmed"])
        evidence = gate_b.read_json(self.case / "evidence.json")
        self.assertIn("resource-samples.jsonl", evidence["launcher_sha256"])
        samples = (self.case / "resource-samples.jsonl").read_text(encoding="utf-8").splitlines()
        self.assertGreaterEqual(len(samples), 2)
        self.assertTrue(all("host_available_bytes" in json.loads(sample) for sample in samples))

    def test_supervisor_exit_closes_job_and_status_reports_interruption(self):
        self.make_worker_case(
            "import os, subprocess, sys, time; from pathlib import Path; "
            "child=subprocess.Popen([sys.executable,'-B','-c','import time; time.sleep(60)']); "
            "Path('pids.txt').write_text(f'{os.getpid()} {child.pid}'); time.sleep(60)"
        )
        worker = subprocess.Popen(
            [sys.executable, "-B", str(Path(gate_b.__file__)), "--worker", str(self.case)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            creationflags=subprocess.CREATE_NO_WINDOW,
        )
        try:
            pids = self.case / "checkout" / "pids.txt"
            self.wait_for(pids.is_file)
            owned = [int(pid) for pid in pids.read_text().split()]
            self.assertEqual(len(owned), 2)
        finally:
            worker.terminate()
            worker.wait(timeout=5)
        self.assert_exited(*owned)
        result = subprocess.check_output(
            [sys.executable, "-B", str(Path(gate_b.__file__)), "--status", str(self.case)],
            text=True, timeout=5,
        )
        self.assertEqual(json.loads(result)["status"], "INTERRUPTED")


if __name__ == "__main__":
    unittest.main()
