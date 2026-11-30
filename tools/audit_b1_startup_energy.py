"""Independent, offline t=0 rotational compatibility audit of archived native B1 runs.

This checks absolute initial speeds, whereas the historical B1 energy integral
subtracts the observed t=0 stored energy and can therefore pass a wrong start.
No MATLAB runtime or optional Python packages are required.
"""

import argparse
import csv
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PARAMETERS = ROOT / "config/parameters.csv"
INITIAL_STATES = ROOT / "tests/fixtures/synthetic/b1-initial-states.csv"
TOLERANCE_RAD_S = 0.05  # Matches the independent B1 startup fixture tolerance.


def read_parameters(path):
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        values = {row["name"]: float(row["value"]) for row in csv.DictReader(stream)}
    required = ("radius", "gearRatio", "chainRatio", "motorJ", "diffJ", "sideJ", "wheelJ", "shaftK", "shaftC")
    for name in required:
        if name not in values or not math.isfinite(values[name]):
            raise ValueError(f"Missing or nonfinite parameter: {name}")
    for name in ("radius", "gearRatio", "chainRatio", "motorJ", "diffJ", "sideJ", "wheelJ"):
        if values[name] <= 0:
            raise ValueError(f"Parameter must be positive: {name}")
    if values["shaftK"] < 0 or values["shaftC"] < 0:
        raise ValueError("Passive shaft coefficients must be nonnegative")
    return values


def audit_row(row, p, tol=TOLERANCE_RAD_S):
    speed = float(row["Vehicle_mps"])
    if not math.isfinite(speed):
        raise ValueError("Nonfinite initial vehicle speed")
    wheel = speed / p["radius"]
    labels = ("Rotor", "GearOut", "Carrier", "RL_Sun", "RR_Sun", "RL_Wheel", "RR_Wheel")
    expected = (wheel*p["gearRatio"]*p["chainRatio"], wheel*p["chainRatio"], wheel,
                wheel, wheel, wheel, wheel)
    observed = tuple(float(row[f"{label}_rad_s"]) for label in labels)
    if not all(math.isfinite(x) for x in observed):
        raise ValueError("Nonfinite measured shaft angular speed")
    differences = tuple(actual-target for actual, target in zip(observed, expected))
    inertia = (p["motorJ"], p["diffJ"], p["sideJ"], p["sideJ"], p["wheelJ"], p["wheelJ"])
    kinetic_idx = (0, 2, 3, 4, 5, 6)
    energy = lambda values: 0.5*sum(J*values[i]**2 for J, i in zip(inertia, kinetic_idx))
    expected_energy = energy(expected)
    measured_energy = energy(observed)
    rotor_target_j = 0.5*p["motorJ"]*expected[0]**2
    rotor_actual_j = 0.5*p["motorJ"]*observed[0]**2
    shaft_slips = (observed[3]-observed[5], observed[4]-observed[6])
    shaft_damping_w = p["shaftC"] * sum(s*s for s in shaft_slips)
    twist = (float(row["RL_Twist_rad"]), float(row["RR_Twist_rad"]))
    if not all(math.isfinite(x) for x in twist):
        raise ValueError("Nonfinite measured shaft twist")
    shaft_spring_j = 0.5*p["shaftK"] * sum(x*x for x in twist)
    constraint_errors = {
        "reduction_rad_s": observed[0]-p["gearRatio"]*observed[1],
        "chain_rad_s": observed[1]-p["chainRatio"]*observed[2],
        "differential_rad_s": observed[2]-(observed[3]+observed[4])/2,
    }
    max_ratio_residual = max(abs(value) for value in constraint_errors.values())
    ratio_tolerance = 1e-3  # Mirrors the independent native B1 ratio gate.
    speed_compatible = max(map(abs, differences)) <= tol
    ratio_compatible = max_ratio_residual <= ratio_tolerance
    return {
        "case": row["Case"], "vehicle_speed_mps": speed,
        "expected_rad_s": dict(zip(labels,expected)),
        "measured_rad_s": dict(zip(labels,observed)),
        "absolute_errors_rad_s": dict(zip(labels,map(abs,differences))),
        "max_abs_error_rad_s": max(map(abs,differences)),
        "pass_tolerance_rad_s": tol,
        "status": "PASS" if speed_compatible and ratio_compatible else "FAIL",
        "internal_ratio_residuals_rad_s": constraint_errors,
        "max_internal_ratio_residual_rad_s": max_ratio_residual,
        "internal_ratio_tolerance_rad_s": ratio_tolerance,
        "rotor_kinetic_target_J": rotor_target_j,
        "rotor_kinetic_measured_J": rotor_actual_j,
        "rotor_kinetic_shortfall_J": rotor_target_j-rotor_actual_j,
        "whole_driveline_kinetic_target_J": expected_energy,
        "whole_driveline_kinetic_measured_J": measured_energy,
        "measured_spring_stored_J": shaft_spring_j,
        "initial_shaft_slip_rad_s": {"RL": shaft_slips[0], "RR": shaft_slips[1]},
        "initial_shaft_damper_dissipation_W": shaft_damping_w,
    }


def audit_table(path, parameters, cases=None):
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    if cases is not None:
        rows = [row for row in rows if row["Case"] in cases]
        missing = set(cases) - {row["Case"] for row in rows}
        if missing:
            raise ValueError(f"Cases absent from archive: {sorted(missing)}")
    if not rows:
        raise ValueError("No archived startup rows found")
    results = [audit_row(row,parameters) for row in rows]
    return {
        "scope": "ARCHIVED_B1_T0_ONLY_NO_MATLAB_RUN",
        "overall": "PASS" if all(row["status"]=="PASS" for row in results) else "FAIL",
        "rows": results,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parameters", type=Path, default=PARAMETERS)
    parser.add_argument("--initial-states", type=Path, default=INITIAL_STATES)
    parser.add_argument("--case", action="append", dest="cases", help="Exact archived case; repeatable")
    parser.add_argument("--enforce", action="store_true", help="Exit nonzero when any case fails")
    parser.add_argument("--output", type=Path, help="Save JSON report at the specified path")
    args = parser.parse_args()
    report = audit_table(args.initial_states, read_parameters(args.parameters), args.cases)
    serialized = json.dumps(report, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.write_text(serialized, encoding="utf-8")
    print(serialized, end="")
    return 2 if args.enforce and report["overall"] != "PASS" else 0


if __name__ == "__main__":
    raise SystemExit(main())
