"""Reconstruct Gate B1 checks from the pinned MATLAB raw boundary measurements."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.io import loadmat


ROOT = Path(__file__).resolve().parents[1]
CASE_DIR = "results/native-coupling/driveline"
LIMITS = {
    "u_mps": 0.12, "yaw_radps": 0.07, "roll_rad": 0.015,
    **{f"Fz_{corner}_N": 90 for corner in ("FL", "FR", "RL", "RR")},
    **{f"omega_{corner}_radps": 2 for corner in ("FL", "FR", "RL", "RR")},
    "LSD_radps": 2, "SOC": 0.001, "TerminalEnergy_J": 120, "RotationalEnergy_J": 120,
}


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def checked_path(checkout, path, expected, report):
    filename = checkout / path
    with filename.open("rb") as source:
        digest = hashlib.file_digest(source, "sha256").hexdigest()
    require(digest == expected, f"SHA-256 mismatch for {path}")
    report[path] = digest
    return filename


def history(filename):
    saved = loadmat(filename, variable_names=["raw", "r"], simplify_cells=True)
    trace = saved["raw"] if "raw" in saved else saved["r"]
    expected = {
        "states": 34, "nativeOmega": 9, "nativeTorque": 11, "tires": 24,
        "brakeTorques": 4, "driveTorques": 4,
    }
    time = trace["time"]
    require(len(time) >= 2 and np.all(np.isfinite(time)) and np.all(np.diff(time) > 0),
            f"Invalid time grid in {filename.name}")
    for name, width in expected.items():
        data = trace[name]
        require(data.shape == (len(time), width) and np.all(np.isfinite(data)),
                f"Invalid {name} in {filename.name}")
    return trace


def stored_energy(omega, p):
    inertias = np.array([p[k] for k in ("motorJ", "diffJ", "sideJ", "sideJ", "wheelJ", "wheelJ")])
    speeds = omega[:, [0, 2, 3, 4, 5, 6]]
    return 0.5 * (np.sum(speeds**2 * inertias, axis=1) + p["shaftK"] * np.sum(omega[:, 7:9]**2, axis=1))


def port_impulse(trace):
    expected = trace["tires"][:, 14:16] - trace["brakeTorques"][:, 2:4]
    measured = trace["nativeTorque"][:, 9:11]
    time = trace["time"]
    error = cumulative_trapezoid(np.abs(measured - expected).sum(axis=1), time)[-1]
    scale = cumulative_trapezoid(np.abs(expected).sum(axis=1), time)[-1]
    return float(error), float(0.15 + 0.02 * scale)


def physical_audit(trace, p, native, lossless=False):
    time, omega, torque = (trace[key] for key in ("time", "nativeOmega", "nativeTorque"))
    power = torque * omega[:, [0, 0, 1, 2, 2, 3, 4, 5, 6, 5, 6]]
    shaft_slip = omega[:, 3:5] - omega[:, 5:7]
    damping = 0.0 if lossless else p["shaftC"]
    losses = {
        "gear": power[:, 1] - power[:, 2], "chain": power[:, 2] - power[:, 3],
        "lsd": power[:, 4] - power[:, 5] - power[:, 6],
        "shaft_damping": damping * np.sum(shaft_slip**2, axis=1),
    }
    incoming = power[:, 0] + power[:, 9:11].sum(axis=1)
    stored = stored_energy(omega, p)
    residual = cumulative_trapezoid(incoming - sum(losses.values()), time, initial=0) - (stored - stored[0])
    boundary = cumulative_trapezoid(np.abs(power[:, 0]) + np.abs(power[:, 9:11].sum(axis=1)), time)[-1]
    energy_limit = native["rotEnergyAbsolute"] + native["rotEnergyRelative"] * boundary
    wheel_impulse = cumulative_trapezoid(torque[:, 7:9] + torque[:, 9:11], time, axis=0, initial=0)
    momentum_change = p["wheelJ"] * (omega[:, 5:7] - omega[0, 5:7])
    momentum_error = np.max(np.abs(wheel_impulse - momentum_change), axis=0)
    momentum_limit = 0.15 + 0.005 * np.max(np.abs(wheel_impulse))
    ratio_error = np.max(np.abs(np.column_stack((
        omega[:, 0] - p["gearRatio"] * omega[:, 1],
        omega[:, 1] - p["chainRatio"] * omega[:, 2],
        omega[:, 2] - omega[:, 3:5].mean(axis=1),
    ))), axis=0)
    port_error, port_limit = port_impulse(trace)
    passive_work = {name: float(cumulative_trapezoid(loss, time)[-1]) for name, loss in losses.items()}
    if lossless:
        peak_loss = max(float(np.max(np.abs(loss))) for loss in losses.values())
        require(peak_loss < native["boundaryPowerTolerance"], "Lossless reference has measured loss")
    require(min(passive_work.values()) > -max(2, 0.001 * boundary), "A passive component supplied net work")
    require(np.max(np.abs(residual)) < energy_limit, "Rotating subsystem work did not close")
    require(max(momentum_error) < momentum_limit, "Rear wheel angular impulse did not close")
    require(max(ratio_error) < 1e-3, "Native speed constraints failed")
    require(port_error < port_limit, "Rear torque boundary failed")
    require(not np.any(trace["driveTorques"][:, :2]), "Front traction torque is nonzero")
    return {
        "samples": len(time), "duration_s": float(time[-1] - time[0]),
        "peak_energy_residual_J": float(np.max(np.abs(residual))), "energy_limit_J": float(energy_limit),
        "wheel_impulse_error_Nms_RL_RR": momentum_error.tolist(),
        "wheel_impulse_limit_Nms": float(momentum_limit), "ratio_errors_radps": ratio_error.tolist(),
        "boundary_error_Nms": port_error, "boundary_limit_Nms": port_limit,
        "passive_work_J": passive_work,
    }


def observations(raw, p):
    omega = raw["nativeOmega"]
    return raw["time"], np.column_stack((
        raw["states"][:, [6, 11, 3]], raw["tires"][:, 8:12], raw["states"][:, 20:24],
        omega[:, 3] - omega[:, 4], raw["states"][:, [24, 29]], stored_energy(omega, p),
    ))


def time_weighted_difference(first, second):
    t0, y0 = first
    t1, y1 = second
    grid = np.union1d(t0, t1)
    require(t0[0] == t1[0] and abs(t0[-1] - t1[-1]) < 1e-9, "History endpoints differ")
    grid = grid[(grid >= max(t0[0], t1[0])) & (grid <= min(t0[-1], t1[-1]))]
    delta = np.column_stack([
        np.interp(grid, t0, a) - np.interp(grid, t1, b) for a, b in zip(y0.T, y1.T)
    ])
    a, b = delta[:-1], delta[1:]
    # Exact integral of the square of the piecewise-linear interpolation difference.
    area = np.diff(grid) @ (a*a + a*b + b*b) / 3
    return np.sqrt(area / (grid[-1] - grid[0]))


def refinement(parts):
    coarse_mid = time_weighted_difference(parts[0], parts[1])
    mid_fine = time_weighted_difference(parts[1], parts[2])
    result = {}
    for (name, limit), first, second in zip(LIMITS.items(), coarse_mid, mid_fine):
        require(second < limit and second <= max(1.25 * first, 0.10 * limit),
                f"Refinement allowance failed on {name}")
        order = float(np.log2(first / second)) if min(first, second) > 1e-12 else None
        result[name] = {
            "coarse_middle_rms": float(first), "middle_fine_rms": float(second),
            "limit": limit, "observed_order": order,
        }
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path, help="Original pinned MATLAB B1 session checkout")
    parser.add_argument('--manifest', type=Path, required=True, help='Gate B evidence manifest')
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    hashes = {}

    def file(path, group):
        return checked_path(args.checkout, path, manifest[group][path], hashes)

    def parameters(path):
        with file(path, "input_sha256").open(encoding="utf-8-sig", newline="") as data:
            return {row["name"]: float(row["value"]) for row in csv.DictReader(data)}

    def read_case(name):
        return history(file(f"{CASE_DIR}/{name}.mat", "output_sha256"))

    p = parameters("config/parameters.csv")
    native = parameters("config/native-coupling.csv")
    raw = read_case("Braking")
    initial_wheel = raw["states"][0, 6] / p["radius"]
    measured = raw["nativeOmega"][0, :7]
    expected = initial_wheel * np.array([
        p["gearRatio"] * p["chainRatio"], p["chainRatio"], 1, 1, 1, 1, 1,
    ])
    braking_start = {
        "target_radps": expected.tolist(), "measured_radps": measured.tolist(),
        "rotor_target_J": float(0.5 * p["motorJ"] * expected[0]**2),
        "rotor_measured_J": float(0.5 * p["motorJ"] * measured[0]**2),
        "status": "FAIL" if np.max(np.abs(measured - expected)) > 0.05 else "PASS",
    }

    data = {
        "source_revision": manifest["revision"], "matlab_version": manifest["matlab_marker"][1],
        "scope": "offline checks of archived B1 traces",
        "braking_initialization": braking_start, "physical": {}, "refinement": {},
    }
    for name in ("Acceleration", "Braking", "Coast", "SplitMu", "StepSteer", "Lossless_Reference"):
        data["physical"][name] = physical_audit(read_case(name), p, native, name == "Lossless_Reference")
    disconnected_error, disconnected_limit = port_impulse(read_case("negative-control"))
    require(disconnected_error >= disconnected_limit, "Disconnected rear load passed the port test")
    data["disconnected_load_control"] = {
        "status": "REJECTED_AS_EXPECTED", "error_Nms": disconnected_error, "limit_Nms": disconnected_limit,
    }
    for name in ("Braking", "SplitMu", "StepSteer"):
        data["refinement"][name] = refinement([
            observations(read_case(f"Refine_{step}_{name}"), p) for step in "ABC"
        ])
    data["input_sha256"] = hashes
    print(json.dumps(data, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
