"""Regression: isolated shallow/single-branch Git Gate B runner provenance.

The candidate revision MUST be real; missing local main is permitted and
recorded as an explicit unavailable baseline. Does not run MATLAB.
"""

from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import gate_a


class SingleBranchCloneTests(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)/"isolated"
        self.root.mkdir()
        self.git("init","-b","integrate")
        self.git("config","user.email","test@example.invalid")
        self.git("config","user.name","CI Test")
        (self.root/"README.md").write_text("isolated branch\n",encoding="utf-8")
        self.git("add","README.md")
        self.git("commit","-m","pinned source")
        self.commit_sha=self.git("rev-parse","HEAD")
        self.assertFalse((self.root/".git"/"refs"/"heads"/"main").exists())

    def git(self,*args):
        result=subprocess.run(["git",*args],cwd=self.root,text=True,
                              capture_output=True,check=True)
        return result.stdout.strip()

    def test_missing_local_main_is_recorded_without_crash(self):
        with patch.object(gate_a,"ROOT",self.root):
            case,evidence=gate_a.new_case("HEAD","gate-b")
        self.assertEqual(evidence["revision"],self.commit_sha)
        self.assertIsNone(evidence["baseline_main"])
        self.assertEqual(evidence["baseline_main_ref"],"UNAVAILABLE_LOCAL_REF")
        self.assertTrue(case.is_dir())

    def test_full_snapshot_prepares_from_single_branch(self):
        with patch.object(gate_a,"ROOT",self.root):
            case,snapshot,evidence=gate_a.prepare("HEAD",gate="gate-b",
                                                   entry_file="gate_b_entry.m",
                                                   entry="disp('dummy');")
        self.assertIsNone(evidence["baseline_main"])
        self.assertEqual(evidence["revision"],self.commit_sha)
        self.assertEqual((snapshot/"README.md").read_text(encoding="utf-8"),
                         "isolated branch\n")
        self.assertTrue((snapshot/"gate_b_entry.m").is_file())
        self.assertTrue((case/"source.zip").is_file())

    def test_real_local_main_is_pinned_and_identified(self):
        self.git("branch","main",self.commit_sha)
        with patch.object(gate_a,"ROOT",self.root):
            _,evidence=gate_a.new_case("HEAD","gate-b")
        self.assertEqual(evidence["baseline_main"],self.commit_sha)
        self.assertEqual(evidence["baseline_main_ref"],"refs/heads/main")

    def test_remote_tracking_main_is_pinned_when_local_main_missing(self):
        self.git("update-ref","refs/remotes/origin/main",self.commit_sha)
        with patch.object(gate_a,"ROOT",self.root):
            _,evidence=gate_a.new_case("HEAD","gate-b")
        self.assertEqual(evidence["baseline_main"],self.commit_sha)
        self.assertEqual(evidence["baseline_main_ref"],"refs/remotes/origin/main")

    def test_invalid_candidate_ref_still_fails_closed(self):
        with patch.object(gate_a,"ROOT",self.root):
            with self.assertRaises(subprocess.CalledProcessError):
                gate_a.new_case("nonexistent_revision","gate-b")


if __name__=="__main__":
    unittest.main()
