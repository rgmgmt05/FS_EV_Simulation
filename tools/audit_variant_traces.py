"""Compare exact Gate A and Gate B1 MATLAB archives without running the host model."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.io import loadmat

from audit_b1_traces import CASE_DIR, checked_path, history, time_weighted_difference
from score_events import acceleration


ROOT = Path(__file__).resolve().parents[1]
PROFILES = ("Baseline", "Detailed", "Comparison")
CASES = ("Acceleration", "Braking", "StepSteer", "Circle", "Skidpad", "Endurance", "SplitMu", "Bump")
STATE_CHANNELS = {
    "u_mps": 6, "yaw_radps": 11, "roll_rad": 3,
    "omega_FL_radps": 20, "omega_FR_radps": 21, "omega_RL_radps": 22, "omega_RR_radps": 23,
    "soc": 24, "terminal_energy_j": 29,
}
RMS_CHANNELS = (*STATE_CHANNELS, "lsd_slip_radps")


def extract(history, name):
    t = history["time"]
    x = history["states"]
    if x.shape != (len(t), 34) or not np.all(np.isfinite(t)) or not np.all(np.isfinite(x)) \
            or len(t) < 2 or not np.all(np.diff(t) > 0):
        raise ValueError(f"Invalid archived state history {name}")
    lsd = history["differential"][:, 2]
    if len(lsd) != len(t) or not np.all(np.isfinite(lsd)):
        raise ValueError(f"Invalid archived differential history {name}")
    light = np.column_stack((x[:, list(STATE_CHANNELS.values())], lsd))
    metrics = {
        "samples": len(t), "duration_s": float(t[-1] - t[0]),
        "peak_speed_mps": float(np.max(history["vehicle"][:, 0])),
        "peak_abs_yaw_radps": float(np.max(np.abs(x[:, 11]))),
        "peak_abs_roll_rad": float(np.max(np.abs(x[:, 3]))),
        "peak_abs_lsd_slip_radps": float(np.max(np.abs(lsd))),
        "terminal_energy_j": float(x[-1, 29] - x[0, 29]),
        "terminal_soc": float(x[-1, 24]),
    }
    if name == "Acceleration":
        channels = ("time_s", "x_m", "y_m", "speed_mps", "pack_power_w")
        signals = (t, x[:, 0], x[:, 1], history["vehicle"][:, 0], history["battery"][:, 3])
        trace = [dict(zip(channels, map(float, row))) for row in zip(*signals)]
        metrics.update(acceleration(trace, {}))
    return (t, light), metrics


def common_window(a, b):
    stop = min(a[0][-1], b[0][-1])
    if a[0][0] != b[0][0] or stop <= max(a[0][-1], b[0][-1]) - 0.02:
        raise ValueError("Archived scenario histories are not aligned")

    def trim(data):
        t, values = data
        if t[-1] == stop:
            return data
        keep = t < stop
        final = np.array([np.interp(stop, t, v) for v in values.T])
        return np.append(t[keep], stop), np.vstack((values[keep], final))

    return trim(a), trim(b)


def compare(gate_a_checkout, b1_checkout, gate_a_manifest, b1_manifest):
    gate_a = json.loads(gate_a_manifest.read_text(encoding="utf-8"))
    gate_b1 = json.loads(b1_manifest.read_text(encoding="utf-8"))
    hashes = {"gate_a": {}, "gate_b1": {}}
    definitions = checked_path(gate_a_checkout, "config/profiles.csv",
                               gate_a["input_sha256"]["config/profiles.csv"], hashes["gate_a"])
    with definitions.open(encoding="utf-8-sig", newline="") as stream:
        profiles = {row.pop("profile"): row for row in csv.DictReader(stream)}
    data = {}
    baseline = {}
    for profile in PROFILES:
        path = f"results/{profile}.mat"
        source = checked_path(gate_a_checkout, path, gate_a["output_sha256"][path], hashes["gate_a"])
        cases = loadmat(source, variable_names=["data"], simplify_cells=True)["data"]
        if set(cases) != set(CASES):
            raise ValueError(f"Unexpected scenario list for {profile}")
        rows = {}
        for case in CASES:
            ref, row = extract(cases[case], case)
            if profile == "Baseline":
                baseline[case] = ref
            difference = time_weighted_difference(*common_window(baseline[case], ref))
            row["rms_difference_from_reduced_baseline"] = dict(zip(RMS_CHANNELS, difference.tolist()))
            rows[case] = row
        data[profile] = rows
        del cases

    rows = {}
    for case in CASES:
        path = f"{CASE_DIR}/{case}.mat"
        source = checked_path(b1_checkout, path, gate_b1["output_sha256"][path], hashes["gate_b1"])
        ref, row = extract(history(source), case)
        delta = time_weighted_difference(*common_window(baseline[case], ref))
        row["rms_difference_from_reduced_baseline"] = dict(zip(RMS_CHANNELS, delta.tolist()))
        rows[case] = row
    data["NativeDrivelineB1"] = rows
    return {
        "scope": "archived synthetic-parameter simulations; excludes the coupled four-corner Full model",
        "gate_a_revision": gate_a["revision"], "gate_b1_revision": gate_b1["revision"],
        "matlab_version": gate_a["matlab_marker"][1], "reduced_profile_definitions": profiles,
        "compared_histories": sum(map(len, data.values())), "profiles": data, "input_sha256": hashes,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("gate_a_checkout", type=Path)
    parser.add_argument("b1_checkout", type=Path)
    parser.add_argument("--gate-a-manifest", type=Path, required=True)
    parser.add_argument("--b1-manifest", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(compare(args.gate_a_checkout, args.b1_checkout, args.gate_a_manifest,
                             args.b1_manifest), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
