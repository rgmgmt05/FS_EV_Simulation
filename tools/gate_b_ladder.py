"""Fail-closed, single-command M0/M1 MATLAB compilation diagnostic ladder.

PLAN MODE (any OS):
    python -B tools/gate_b_ladder.py

EXECUTION (Windows with a licensed R2025b; explicitly opt in):
    python -B tools/gate_b_ladder.py --execute --ref HEAD

The ladder reuses the existing Windows Job Object runner for EVERY stage,
waits for the real MATLAB result, and stops on first FAIL/BLOCKED. No
parallel MATLAB processes, cap changes or manipulation of unrelated processes.
A green Octave/Python test never qualifies a native MATLAB stage as PASS.
"""

import argparse
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
GATE = ROOT / "tools" / "gate_b.py"
OUTPUT_ROOT = ROOT / "results" / "session-gate-b-ladder"


@dataclass(frozen=True)
class Stage:
    name: str
    suite: str
    geometry_scope: str = ""
    timeout_sec: int = 900


STAGES = (
    Stage("M0-startup", "b2-startup", timeout_sec=45),
    Stage("M0-physical-ports", "b2-ports", timeout_sec=180),
    Stage("M1-native-chassis", "b2-native-assembly", "chassis", 450),
    Stage("M1-native-front-left", "b2-native-assembly", "front-left", 450),
    Stage("M1-native-rear-left", "b2-native-assembly", "rear-left", 450),
    Stage("M1-native-front-pair", "b2-native-assembly", "front-pair", 450),
    Stage("M1-native-rear-pair", "b2-native-assembly", "rear-pair", 450),
    Stage("M1-native-four", "b2-native-assembly", "four", 900),
    Stage("M1-diagram-chassis", "b2-geometry", "chassis", 450),
    Stage("M1-diagram-front-left", "b2-geometry", "front-left", 450),
    Stage("M1-diagram-rear-left", "b2-geometry", "rear-left", 450),
    Stage("M1-diagram-front-pair", "b2-geometry", "front-pair", 450),
    Stage("M1-diagram-rear-pair", "b2-geometry", "rear-pair", 450),
    Stage("M1-diagram-four", "b2-geometry", "four", 900),
    Stage("M1-full-compile", "b2-full-compile", timeout_sec=900),
    Stage("M1-full-short-smoke", "full-smoke", timeout_sec=900),
)


def command(stage, sha, memory_mib=4096, reserve_mib=3072):
    if memory_mib < 64 or memory_mib > 4096 or reserve_mib < 2048:
        raise ValueError("Never exceed the existing 4 GiB job cap or 2 GiB host reserve floor")
    args = [sys.executable, "-B", str(GATE), "--suite", stage.suite,
            "--ref", sha, "--timeout-sec", str(stage.timeout_sec),
            "--memory-mib", str(memory_mib), "--reserve-mib", str(reserve_mib)]
    if stage.geometry_scope:
        args += ["--geometry-scope", stage.geometry_scope]
    return args


def pinned_sha(ref):
    return subprocess.check_output(
        ["git", "rev-parse", "--verify", ref + "^{commit}"],
        cwd=ROOT, text=True).strip()


def persist(path, record):
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    temp.replace(path)


def valid_evidence(evidence, stage, sha):
    if evidence.get("revision") != sha or evidence.get("suite") != stage.suite:
        return False
    if stage.geometry_scope and evidence.get("geometry_scope") != stage.geometry_scope:
        return False
    # Actual MATLAB success is determined by the watchdog's archived marker,
    # not by a previous CI result or the existence of an SLX alone.
    marker = evidence.get("matlab_marker")
    return (evidence.get("status") == "PASS"
            and isinstance(marker, list) and len(marker) >= 1
            and marker[0] == "PASS")


def latest_case_from_log(log):
    matches = re.findall(r"^Evidence folder:\s*(.+?)\s*$", log, flags=re.MULTILINE)
    return Path(matches[-1]) if matches else None


def execute_stage(stage, sha, session, number, memory_mib, reserve_mib):
    cmd = command(stage, sha, memory_mib, reserve_mib)
    logfile = session / f"{number:02d}-{stage.name}.log"
    print("RUN", stage.name, flush=True)
    with logfile.open("w", encoding="utf-8") as stream:
        result = subprocess.run(cmd, cwd=ROOT, text=True, stdout=stream,
                                stderr=subprocess.STDOUT, check=False)
    output = logfile.read_text(encoding="utf-8", errors="replace")
    case = latest_case_from_log(output)
    observed = {}
    if case is not None:
        evidence_file = case / "evidence.json"
        if evidence_file.is_file():
            try:
                observed = json.loads(evidence_file.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                pass
    passed = result.returncode == 0 and valid_evidence(observed, stage, sha)
    return {
        "name": stage.name, "suite": stage.suite,
        "geometry_scope": stage.geometry_scope,
        "status": "PASS" if passed else "STOP",
        "host_status": observed.get("status", "MISSING_EVIDENCE"),
        "reason": observed.get("reason", "") if not passed else "",
        "returncode": result.returncode,
        "evidence_path": str(case / "evidence.json") if case else None,
        "log_path": str(logfile),
    }


def inspect_previous(step, stage, sha):
    if step.get("name") != stage.name or step.get("suite") != stage.suite:
        return False
    p = step.get("evidence_path")
    if not p:
        return False
    try:
        evidence = json.loads(Path(p).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return False
    return valid_evidence(evidence, stage, sha) and step.get("status") == "PASS"


def execute(sha, session, stages=STAGES, *, memory_mib=4096, reserve_mib=3072,
            invocation=execute_stage, resume=False):
    summary_path = session / "summary.json"
    if resume:
        if not summary_path.exists():
            raise ValueError("No saved summary to resume")
        summary = json.loads(summary_path.read_text(encoding="utf-8"))
        if summary.get("revision") != sha or summary.get("scope") != "NATIVE_R2025B_HOST_ONLY":
            raise ValueError("Resume must match the exact Git SHA and native ladder")
    else:
        if summary_path.exists():
            raise ValueError("Existing session: supply --resume")
        summary = {"scope": "NATIVE_R2025B_HOST_ONLY", "revision": sha,
                   "started_utc": datetime.now(timezone.utc).isoformat(),
                   "steps": [], "status": "IN_PROGRESS"}
        persist(summary_path, summary)

    for index, stage in enumerate(stages):
        previous = next((x for x in summary["steps"] if x["name"] == stage.name), None)
        if previous and inspect_previous(previous, stage, sha):
            print("REUSE_VERIFIED", stage.name, flush=True)
            continue
        row = invocation(stage, sha, session, index + 1, memory_mib, reserve_mib)
        summary["steps"] = [x for x in summary["steps"] if x["name"] != stage.name] + [row]
        summary["status"] = "IN_PROGRESS" if row["status"] == "PASS" else "STOP"
        summary["last_stage"] = stage.name
        persist(summary_path, summary)
        print(row["status"], stage.name, row["host_status"], flush=True)
        if row["status"] != "PASS":
            # Stop before starting any later stage. An admission failure
            # is not fixed by blind retries or interference with user apps.
            return summary
    summary["status"] = "PASS_NATIVE_LADDER"
    persist(summary_path, summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ref", default="HEAD")
    parser.add_argument("--execute", action="store_true",
                        help="Explicitly allow guarded Windows MATLAB execution")
    parser.add_argument("--resume", type=Path, metavar="SESSION",
                        help="Resume a recorded session with the same immutable SHA")
    parser.add_argument("--memory-mib", type=int, default=4096)
    parser.add_argument("--reserve-mib", type=int, default=3072)
    args = parser.parse_args()
    # For offline planning, avoid a dependency on a local Git checkout.
    if not args.execute:
        print(json.dumps({
            "mode": "PLAN_ONLY_NO_MATLAB",
            "ref_to_pin_when_executed": args.ref,
            "default_job_cap_mib": 4096,
            "default_host_reserve_mib": 3072,
            "stages": [{"name": s.name, "suite": s.suite,
                        "scope": s.geometry_scope, "timeout_sec": s.timeout_sec}
                       for s in STAGES],
        }, indent=2))
        return 0
    if os.name != "nt":
        parser.error("Native execution requires a Windows host with MATLAB R2025b")
    if not 64 <= args.memory_mib <= 4096 or args.reserve_mib < 2048:
        parser.error("Unsafe memory limit or reserve")
    sha = pinned_sha(args.ref)
    if args.resume:
        session = args.resume.resolve()
    else:
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        session = OUTPUT_ROOT / (stamp + "-" + sha[:12])
    result = execute(sha, session, memory_mib=args.memory_mib,
                     reserve_mib=args.reserve_mib, resume=bool(args.resume))
    print("SESSION", session, "STATUS", result["status"])
    return 0 if result["status"] == "PASS_NATIVE_LADDER" else 2


if __name__ == "__main__":
    raise SystemExit(main())
