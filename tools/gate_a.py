"""Run the validation suite from an isolated Git snapshot."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from datetime import datetime, timezone
import zipfile

ROOT = Path(__file__).resolve().parents[1]
RESULTS = "results"
RUNTIME_MARKER = "gate-a-matlab-status.txt"

MATLAB_ENTRY = """% Run the validation suite from this snapshot.
gateRoot = fileparts(mfilename('fullpath'));
cd(gateRoot);
gateResults = fullfile(gateRoot,'results');
gateMarker = fullfile(gateResults,'gate-a-matlab-status.txt');
writelines(["STARTED";string(version)],gateMarker);
try
    assert(strcmp(version('-release'),'2025b'),'This gate requires MATLAB R2025b.');
    assert(fs_test_metrics(),'Independent synthetic event metric assertions failed.');
    fs_environment();
    report = fs_validation_suite();
    assert(all(report.summary.Status=="PASS"),'A validation suite did not pass.');
    writelines(["PASS";string(version)],gateMarker);
catch gateException
    writelines(["FAIL";string(version);string(getReport(gateException,'extended', ...
        'hyperlinks','off'))],gateMarker);
    rethrow(gateException);
end
"""


def git_output(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True).strip()


def optional_git_reference(*refs):
    """Record only a local, verifiable Git ref; never fetch or infer a SHA.

    A single-branch shallow checkout may legitimately lack main.
    Missing provenance should remain explicit without blocking a guarded
    startup or creating a fictitious baseline revision.
    """
    for ref in refs:
        outcome = subprocess.run(
            ["git", "rev-parse", "--verify", "--quiet", f"{ref}^{{commit}}"],
            cwd=ROOT, text=True, capture_output=True, check=False,
        )
        sha = outcome.stdout.strip()
        if outcome.returncode == 0 and len(sha) == 40 and all(
            char in "0123456789abcdef" for char in sha.lower()
        ):
            return sha, ref
    return None, "UNAVAILABLE_LOCAL_REF"


def hashes(folder, patterns):
    paths = sorted({path for pattern in patterns for path in folder.glob(pattern)})
    result = {}
    for path in paths:
        if path.is_file():
            digest = hashlib.sha256()
            with path.open("rb") as artifact:
                for chunk in iter(lambda: artifact.read(1024**2), b""):
                    digest.update(chunk)
            result[path.relative_to(folder).as_posix()] = digest.hexdigest()
    return result


def new_case(ref, gate):
    sha = git_output("rev-parse", "--verify", f"{ref}^{{commit}}")
    parent = ROOT / RESULTS / f"session-{gate}"
    parent.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    case = parent / f"{stamp}-{sha[:12]}"
    case.mkdir()
    baseline_sha, baseline_ref = optional_git_reference(
        "refs/heads/main", "refs/remotes/origin/main"
    )
    evidence = {
        "revision": sha,
        "baseline_main": baseline_sha,
        "baseline_main_ref": baseline_ref,
        "utc": stamp,
    }
    return case, evidence


def prepare(ref, gate="gate-a", entry_file="gate_a_entry.m", entry=MATLAB_ENTRY):
    case, evidence = new_case(ref, gate)
    archive = case / "source.zip"
    subprocess.run(
        ["git", "archive", "--format=zip", "-o", str(archive), evidence["revision"],
         "--", ".", ":(exclude)results"],
        cwd=ROOT, check=True,
    )
    snapshot = case / "checkout"
    with zipfile.ZipFile(archive) as source:
        source.extractall(snapshot)
    (snapshot / RESULTS).mkdir()
    (snapshot / entry_file).write_text(entry, encoding="utf-8")
    evidence.update(status="PREPARED", input_sha256=hashes(snapshot, ["config/*.csv", "models/*.slx"]))
    return case, snapshot, evidence


def delivery_case(gate):
    """Allocate a case using the checked package revision instead of a Git tree."""
    manifest = json.loads((ROOT / "DELIVERY_MANIFEST.json").read_text(encoding="utf-8"))
    revision = manifest["revision"]
    if len(revision) != 40 or any(char not in "0123456789abcdef" for char in revision):
        raise ValueError("The delivery manifest has an invalid revision")
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    case = ROOT / RESULTS / f"session-{gate}" / f"{stamp}-{revision[:12]}"
    case.mkdir(parents=True)
    evidence = {"revision": revision, "utc": stamp, "input": "delivery_manifest"}
    return case, evidence, manifest["files"]


def prepare_delivery(gate, entry_file, entry):
    from package_delivery import digest

    case, evidence, files = delivery_case(gate)
    snapshot = case / "checkout"
    snapshot.mkdir()
    for name, expected in files.items():
        source = ROOT / name
        target = snapshot / name
        if (not source.resolve().is_relative_to(ROOT) or not target.resolve().is_relative_to(snapshot)
                or not source.is_file() or source.is_symlink()):
            raise ValueError(f"Invalid delivery manifest path: {name}")
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, target)
        if digest(target) != expected:
            raise ValueError(f"SHA-256 mismatch in delivered input: {name}")
    (snapshot / RESULTS).mkdir()
    (snapshot / entry_file).write_text(entry, encoding="utf-8")
    evidence.update(status="PREPARED", input_sha256=hashes(snapshot, ["config/*.csv", "models/*.slx"]))
    return case, snapshot, evidence


def save_evidence(case, evidence):
    (case / "evidence.json").write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")


def launch_matlab(executable, case, snapshot, entry_file="gate_a_entry.m"):
    matlab_file = shutil.which(executable)
    if matlab_file is None:
        matlab_file = executable
    entry = (snapshot / entry_file).as_posix().replace("'", "''")
    command = [matlab_file]
    if os.name == "nt":
        command.append("-wait")
    command.extend(["-batch", f"run('{entry}')"])
    with (case / "launcher.log").open("w", encoding="utf-8", newline="\n") as log:
        try:
            with subprocess.Popen(command, cwd=snapshot, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, text=True, errors="replace") as proc:
                for line in proc.stdout:
                    print(line, end="", flush=True)
                    log.write(line)
                    log.flush()
                return proc.wait()
        except OSError as exc:
            print(str(exc), file=sys.stderr)
            log.write(str(exc) + "\n")
            return None


def collect(evidence, snapshot, exit_code, marker_name=RUNTIME_MARKER, *, output_patterns=None):
    folder = snapshot / RESULTS
    marker = folder / marker_name
    runtime = marker.read_text(encoding="utf-8-sig").splitlines() if marker.is_file() else []
    evidence["launcher_exit_code"] = exit_code
    evidence["matlab_marker"] = runtime[:2]
    if output_patterns is None:
        output_patterns = [
            "models/*.slx", "results/*.csv", "results/*.md", "results/*.mat",
            "results/*.png", "results/*.txt", "results/*.log",
        ]
    evidence["output_sha256"] = hashes(snapshot, output_patterns)
    if not runtime:
        evidence["status"] = "BLOCKED"
        evidence["reason"] = "MATLAB never wrote a runtime marker. See launcher.log."
    elif exit_code == 0 and runtime[0] == "PASS":
        evidence["status"] = "PASS"
    else:
        evidence["status"] = "FAIL"
        evidence["reason"] = "MATLAB started. Review the runtime marker and suite reports."


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ref", default='HEAD', help="Git revision to validate")
    parser.add_argument("--matlab", default="matlab", help="MATLAB executable")
    parser.add_argument("--prepare-only", action="store_true", help="Create the isolated MATLAB snapshot")
    args = parser.parse_args()
    case, snapshot, evidence = prepare(args.ref)
    save_evidence(case, evidence)
    print(f"Evidence folder: {case}", flush=True)
    print(f"MATLAB entry point: {snapshot / 'gate_a_entry.m'}", flush=True)
    if args.prepare_only:
        return 0
    collect(evidence, snapshot, launch_matlab(args.matlab, case, snapshot))
    save_evidence(case, evidence)
    print(f"{evidence['status']}: {evidence.get('reason', 'Validation suite completed.')}", flush=True)
    return {"PASS": 0, "FAIL": 1, "BLOCKED": 2}[evidence["status"]]


if __name__ == "__main__":
    sys.exit(main())
