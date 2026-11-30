"""Reproduce offline FS EV checks and preserve their individual output streams."""

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="New directory for the report and logs")
    parser.add_argument("--archive-python", type=Path, help="Optional interpreter with NumPy and SciPy")
    parser.add_argument("--gate-a-checkout", type=Path, help="Pinned Gate A archive for variant replay")
    parser.add_argument("--b1-checkout", type=Path, help="Pinned B1 archive for trace and variant replay")
    parser.add_argument("--full-model", type=Path, help="Generated Full SLX for the offline graph audit")
    parser.add_argument("--gate-a-manifest", type=Path)
    parser.add_argument("--b1-manifest", type=Path)
    parser.add_argument("--suspension-sweep", action="store_true", help="Replay the four-corner closure sweep")
    args = parser.parse_args()
    if args.gate_a_checkout and not args.b1_checkout:
        parser.error("--gate-a-checkout requires --b1-checkout")

    if args.b1_checkout and not args.b1_manifest:
        parser.error("--b1-checkout requires --b1-manifest")
    if args.gate_a_checkout and not args.gate_a_manifest:
        parser.error("--gate-a-checkout requires --gate-a-manifest")

    started = datetime.now(timezone.utc)
    case = args.output or ROOT / "results" / f"session-offline-{started:%Y%m%dT%H%M%S.%fZ}"
    case.mkdir(parents=True, exist_ok=False)
    environment = os.environ.copy()
    for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        environment[key] = "1"

    checks = [
        ("archived-full-structure", ("audit_gate_b2_slx.py", args.full_model.resolve()) if args.full_model else (),
         None if args.full_model else "Supply a generated Full SLX via --full-model"),
        ("watchdog-stand-ins", ("test_gate_b_windows.py", "-v"),
         None if sys.platform == "win32" else "Windows Job Objects required"),
        ("event-scoring-and-routes", ("test_score_events.py", "-v"), None),
        ("team-data-intake", ("test_validate_team_data.py", "-v"), None),
        ("suspension-closure", ("audit_suspension_sweep.py",),
         None if args.suspension_sweep else "Enable --suspension-sweep with NumPy and SciPy installed"),
        ("archived-b1-replay", ("audit_b1_traces.py", args.b1_checkout.resolve(), "--manifest", args.b1_manifest.resolve()) if args.b1_checkout else (),
         None if args.b1_checkout else "Supply --b1-checkout with NumPy and SciPy installed"),
        ("archived-variant-replay",
         ("audit_variant_traces.py", args.gate_a_checkout.resolve(), args.b1_checkout.resolve(),
          "--gate-a-manifest", args.gate_a_manifest.resolve(), "--b1-manifest", args.b1_manifest.resolve())
         if args.gate_a_checkout else (),
         None if args.gate_a_checkout else "Supply both archived checkouts with NumPy and SciPy installed"),
    ]
    results = {}
    archive_checks = {"suspension-closure", "archived-b1-replay", "archived-variant-replay"}
    archive_python = args.archive_python.resolve(strict=True) if args.archive_python else sys.executable
    for name, command, reason in checks:
        if reason:
            results[name] = {"status": "NOT_RUN", "reason": reason}
            continue
        script, *parameters = command
        interpreter = archive_python if name in archive_checks else sys.executable
        stdout = f"{name}.stdout.log"
        stderr = f"{name}.stderr.log"
        with (case / stdout).open("wb") as out, (case / stderr).open("wb") as err:
            result = subprocess.run([interpreter, "-B", ROOT / "tools" / script, *parameters],
                                    cwd=ROOT, env=environment, stdout=out, stderr=err, check=False)
        results[name] = {"status": "OFFLINE_PASS" if result.returncode == 0 else "FAIL",
                         "exit_code": result.returncode, "stdout": stdout, "stderr": stderr}

    failed = any(result["status"] == "FAIL" for result in results.values())
    report = {
        "status": "FAIL" if failed else "OFFLINE_PASS",
        "utc": started.isoformat(),
        "python": sys.version.split()[0],
        "matlab": "NOT_RUN",
        "checks": results,
    }
    (case / "summary.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    for name, result in results.items():
        print(f"{name:26} {result['status']}")
    print(case / "summary.json")
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
