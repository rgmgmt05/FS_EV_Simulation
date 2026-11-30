"""Reproduce the Bump design comparison from verify_lite_platform's MAT file."""

import argparse
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.io import loadmat


def plot_study(source, folder):
    data = loadmat(source, simplify_cells=True,
                   variable_names=["finest", "stiff", "c", "modified", "balance"])
    nominal, stiff = data["finest"], data["stiff"]
    if not np.array_equal(nominal["time"], stiff["time"]):
        raise ValueError("Matched time grids required for the Bump comparison")
    time = nominal["time"]
    outputs = {}
    fig, axes = plt.subplots(3, 1, figsize=(8, 7), sharex=True, layout="constrained")
    for label, run, config, color in [
        ("Baseline", nominal, data["c"], "#315985"),
        ("Stiffer front", stiff, data["modified"], "#b75322"),
    ]:
        rate = float(config["p"]["springF"])
        load = run["tires"][:, 8]
        roll = np.rad2deg(run["states"][:, 3])
        stroke = 1000 * run["suspension"][:, 12]
        outputs[label] = {"front_spring_N_per_m": rate, "peak_FL_normal_N": float(load.max()),
                          "peak_abs_roll_deg": float(abs(roll).max()),
                          "peak_abs_FL_damper_travel_mm": float(abs(stroke).max())}
        for ax, values in zip(axes, [load, stroke, roll]):
            ax.plot(time, values, color=color, label=f"{label}  {rate/1000:g} N/mm")
    fig.suptitle("Left-wheel bump · Lite34 design comparison")
    for ax, name in zip(axes, ["FL normal load (N)", "FL damper travel (mm)", "Body roll (deg)"]):
        ax.set_ylabel(name)
        ax.grid(alpha=0.22)
        ax.set_xlim(1.2, 2)
    axes[0].legend()
    axes[-1].set_xlabel("Time (s) · synthetic Baseline, matched initial conditions")
    folder.mkdir(parents=True, exist_ok=True)
    fig.savefig(folder / "bump-comparison.png", dpi=150)
    plt.close(fig)
    with source.open("rb") as stream:
        outputs["source_mat_sha256"] = hashlib.file_digest(stream, "sha256").hexdigest()
    outputs["max_wheel_impulse_residual_Nms"] = float(np.max(data["balance"]["peakImpulse"]))
    outputs["max_wheel_work_residual_J"] = float(np.max(data["balance"]["peakWork"]))
    outputs["max_abs_FL_load_difference_N"] = float(np.max(abs(stiff["tires"][:, 8]-nominal["tires"][:, 8])))
    outputs["max_abs_roll_difference_deg"] = float(np.rad2deg(
        np.max(abs(stiff["states"][:, 3]-nominal["states"][:, 3]))))
    (folder / "bump-comparison.json").write_text(json.dumps(outputs, indent=2)+"\n", encoding="utf8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source_mat", type=Path)
    parser.add_argument("output_dir", type=Path)
    args = parser.parse_args()
    plot_study(args.source_mat, args.output_dir)
