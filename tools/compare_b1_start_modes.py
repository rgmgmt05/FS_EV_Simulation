"""Compare protected B1 startup fixtures without running or requiring MATLAB.

Each case is a gate_b.py session folder with evidence.json and checkout/results.
PASS demands a completed supervisor result, ten valid physical targets, and
an explicit empty initialization-warning log. Incomplete runs remain BLOCKED.
"""

import argparse
import csv
import json
import math
from pathlib import Path

MODES = ("rest", "stock", "locked-rotor", "unlocked-left-sun")
EXPECTED_QUANTITIES = (
    "Rotor", "GearOutput", "Carrier", "RL_Sun", "RR_Sun",
    "RL_Wheel", "RR_Wheel", "RL_Twist", "RR_Twist", "RotorEnergy",
)


def inspect_case(case):
    case = Path(case)
    evidence_file = case / "evidence.json"
    if not evidence_file.exists():
        raise ValueError(f"Missing Gate B evidence.json: {case}")
    evidence = json.loads(evidence_file.read_text(encoding="utf-8"))
    if evidence.get("suite") != "b1-startup":
        raise ValueError(f"Not a b1-startup case: {case}")
    mode = evidence.get("driveline_start")
    if mode not in MODES:
        raise ValueError(f"Unknown or missing B1 fixture mode: {mode}")
    status = evidence.get("status", "UNKNOWN")
    folder = case / "checkout" / "results" / "native-coupling" / "b1-startup"
    states = folder / "initial-states.csv"
    warning_file = folder / "initialization-warnings.txt"
    result = {
        "mode": mode, "case_dir": str(case),
        "revision": evidence.get("revision"),
        "host_outcome": status,
        "status": "BLOCKED", "max_normalized_target_error": None,
        "initialization_warnings": None,
        "detail": None,
    }
    # The supervisor/marker, not the existence of generated CSVs, is authoritative.
    if status != "PASS":
        result["detail"] = evidence.get("reason", f"MATLAB case outcome: {status}")
        return result
    if not states.is_file() or not warning_file.is_file():
        result["detail"] = "Missing target CSV or initialization warning log"
        return result
    warnings = warning_file.read_text(encoding="utf-8-sig").strip()
    result["initialization_warnings"] = len(warnings.splitlines()) if warnings else 0
    with states.open(encoding="utf-8-sig", newline="") as stream:
        data = list(csv.DictReader(stream))
    if len(data) != len(EXPECTED_QUANTITIES):
        result["detail"] = f"Expected {len(EXPECTED_QUANTITIES)} target rows; found {len(data)}"
        return result
    observed = {row["Quantity"] for row in data}
    if observed != set(EXPECTED_QUANTITIES):
        result["detail"] = "Target quantity names missing or duplicated"
        return result
    errors = []
    for row in data:
        value = float(row["AbsoluteError"])
        tolerance = float(row["Tolerance"])
        if not math.isfinite(value) or not math.isfinite(tolerance) or tolerance <= 0:
            result["detail"] = "Nonfinite or invalid error/tolerance"
            return result
        errors.append(value/tolerance)
    result["max_normalized_target_error"] = max(errors)
    if warnings:
        result["status"] = "FAIL"
        result["detail"] = "Initialization emitted warnings"
    elif max(errors) > 1:
        result["status"] = "FAIL"
        result["detail"] = "Initial physical targets outside tolerance"
    else:
        result["status"] = "PASS"
        result["detail"] = "No initialization warning and all ten targets within tolerance"
    return result


def compare(case_directories):
    values = [inspect_case(x) for x in case_directories]
    by_mode = {}
    for item in values:
        by_mode.setdefault(item["mode"], []).append(item)
    # A mode can have multiple host reruns. Report all, but never silently
    # select a favorable passing run that masks a later regression.
    missing = sorted(set(MODES) - set(by_mode))
    accepted = []
    for mode in MODES:
        candidates = by_mode.get(mode, [])
        if candidates and all(item["status"] == "PASS" for item in candidates):
            accepted.append(mode)
    result = {
        "scope": "HOST_EVIDENCE_REVIEW_NO_MATLAB_EXECUTION",
        "cases": values, "missing_modes": missing,
        "modes_passing_all_submitted_cases": accepted,
        "ready_to_choose_initialization": (
            "rest" in accepted and
            any(mode in accepted for mode in ("stock", "locked-rotor", "unlocked-left-sun"))
        ),
    }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases", nargs="+", type=Path, help="Gate B b1-startup session directories")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--require-ready", action="store_true",
                        help="Fail if no valid rest and nonzero-speed fixture pair")
    args = parser.parse_args()
    result = compare(args.cases)
    out = json.dumps(result, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.write_text(out, encoding="utf-8")
    print(out, end="")
    return 2 if args.require_ready and not result["ready_to_choose_initialization"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
