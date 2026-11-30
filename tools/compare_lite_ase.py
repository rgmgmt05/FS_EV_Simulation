"""Compare two completed ASE runs against the same simulator timing gates."""

import argparse
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.io import loadmat

from score_events import read_trace, score, time_window


def verified_run(folder):
    trace_path = folder / "trace.csv"
    timing_path = folder / "timing.json"
    replay_path = folder / "replay.mat"
    trace, event = read_trace(trace_path), json.loads(timing_path.read_text())
    result = score(trace, event)
    recorded = json.loads((folder / "score.json").read_text())
    if result["status"] != "COMPLETE" or any(recorded[key] != value for key, value in result.items()):
        raise ValueError(f"Archived score did not reproduce: {folder}")
    for key, path in [("trace_sha256", trace_path), ("event_sha256", timing_path)]:
        if hashlib.sha256(path.read_bytes()).hexdigest() != recorded[key]:
            raise ValueError(f"Archived input hash differs: {path}")
        result[key] = recorded[key]
    replay = loadmat(replay_path, simplify_cells=True)
    run = replay["r"]
    if not np.allclose(run["time"], [row["time_s"] for row in trace], rtol=1e-11, atol=1e-11):
        raise ValueError(f"Replay sample times differ: {folder}")
    if not np.allclose(run["states"][:, :2], [[row["x_m"], row["y_m"]] for row in trace],
                       rtol=1e-11, atol=1e-11):
        raise ValueError(f"Replay path differs: {folder}")
    result["replay_sha256"] = hashlib.sha256(replay_path.read_bytes()).hexdigest()
    p = replay["c"]["p"]
    result["chain_ratio"] = p["chainRatio"]
    start, finish = result["crossings_s"][0], result["crossings_s"][-1]
    lap = time_window(trace, start, finish)
    channels = [
        ("min_soc", "soc", min, p["socMin"], ">="),
        ("min_voltage_v", "pack_voltage_v", min, p["packVmin"], ">="),
        ("max_voltage_v", "pack_voltage_v", max, p["packVmax"], "<="),
        ("peak_discharge_a", "pack_current_a", max, p["packImax"], "<="),
        ("peak_charge_current_a", "pack_current_a", min, -p["packIregen"], ">="),
        ("max_pack_temp_c", "pack_temp_c", max, p["hotPack"], "<="),
        ("max_motor_temp_c", "motor_temp_c", max, p["hotMotor"], "<="),
        ("max_inverter_temp_c", "inverter_temp_c", max, p["hotInv"], "<="),
    ]
    result["provisional_setup_limits"] = {}
    for name, channel, extreme, limit, comparison in channels:
        observed = extreme(sample[channel] for sample in lap)
        passed = observed >= limit if comparison == ">=" else observed <= limit
        result["provisional_setup_limits"][name] = dict(
            observed=observed, bound=limit, comparison=comparison, passed=bool(passed))
    result["energy_state_delta_j"] = float(np.interp(finish, run["time"], run["states"][:, 29])
                                           - np.interp(start, run["time"], run["states"][:, 29]))
    return run, result


def compare(first, second, output):
    runs = [verified_run(first), verified_run(second)]
    if not np.array_equal(runs[0][0]["options"]["Route"], runs[1][0]["options"]["Route"]):
        raise ValueError("Both replays must use the same route and speed request")
    if runs[0][1]["event_sha256"] != runs[1][1]["event_sha256"]:
        raise ValueError("Both replays must use the same timing gates")
    fig, axes = plt.subplots(3, sharex=True, figsize=(9, 7), layout="constrained")
    for (run, result), color in zip(runs, ["#315985", "#b75322"]):
        first_gate, last_gate = result["crossings_s"][0], result["crossings_s"][-1]
        i = (run["time"] >= first_gate) & (run["time"] <= last_gate)
        arc = run["routeArc"][i]
        origin = np.interp(first_gate, run["time"], run["states"][:, 29])
        label = f"Chain ratio {result['chain_ratio']:.2f}"
        traces = [run["vehicle"][i, 0], run["motor"][i, 1],
                  (run["states"][i, 29]-origin)/1000]
        for ax, trace in zip(axes, traces):
            ax.plot(arc, trace, label=label, color=color)
    for ax, name in zip(axes, ["Vehicle speed (m/s)", "Motor speed (rad/s)", "Net pack energy (kJ)"]):
        ax.set_ylabel(name)
        ax.grid(alpha=0.2)
    axes[0].legend()
    axes[-1].set_xlabel("Driver progress along supplied line (m)")
    fig.suptitle("ASE simulator lap · matched speed request, provisional Lite34")
    output.mkdir(parents=True, exist_ok=True)
    fig.savefig(output / "ase-chain-comparison.png", dpi=140)
    plt.close(fig)
    nominal, shorter = [result for _, result in runs]
    summary = {"nominal": nominal, "shorter": shorter,
               "delta_lap_s": shorter["lap_times_s"][0]-nominal["lap_times_s"][0],
               "delta_pack_energy_j": shorter["net_pack_energy_j"]-nominal["net_pack_energy_j"]}
    (output / "ase-chain-comparison.json").write_text(json.dumps(summary, indent=2)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("nominal", type=Path)
    parser.add_argument("shorter", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    compare(args.nominal, args.shorter, args.output)
