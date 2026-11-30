"""Compare a frozen vehicle prediction with a declared measured holdout run."""

import argparse
from bisect import bisect_right
import hashlib
import json
import math
from pathlib import Path

from validate_team_data import LAYOUTS, csv_rows, numeric, require, validate


TIME = "time_s"
CHANNELS = tuple(LAYOUTS["runs"][1].split()[1:])


def timeline(rows, label, max_gap):
    require(len(rows) >= 2, f"{label} needs at least two samples")
    time = [numeric(row[TIME], TIME) for row in rows]
    require(all(0 < end - start <= max_gap for start, end in zip(time, time[1:])),
            f"{label} timestamps must increase within the declared maximum sample gap")
    return time


def resample(time, values, grid):
    aligned = []
    for tick in grid:
        right = bisect_right(time, tick)
        if right == len(time):
            aligned.append(values[-1])
            continue
        left = right - 1
        fraction = (tick - time[left]) / (time[right] - time[left])
        aligned.append((1 - fraction) * values[left] + fraction * values[right])
    return aligned


def compare(measured, predicted, criteria):
    require(isinstance(criteria["channels"], dict) and set(criteria["channels"]) == set(CHANNELS),
            "Criteria must specify every holdout channel")
    max_gap = numeric(criteria["max_sample_gap_s"], "max_sample_gap_s")
    require(max_gap > 0, "The sample gap limit must be positive")
    measured_time = timeline(measured, "Measurement", max_gap)
    predicted_time = timeline(predicted, "Prediction", max_gap)
    lo, hi = measured_time[0], measured_time[-1]
    require(predicted_time[0] <= lo and hi <= predicted_time[-1],
            "Prediction must cover the complete measurement time window")
    grid = sorted(set(measured_time) | {tick for tick in predicted_time if lo < tick < hi})
    intervals = [right - left for left, right in zip(grid, grid[1:])]
    metrics = {}
    for channel in CHANNELS:
        bounds = criteria["channels"][channel]
        rmse_limit = numeric(bounds["max_rmse"], "max_rmse")
        peak_limit = numeric(bounds["max_abs"], "max_abs")
        require(0 < rmse_limit <= peak_limit, f"Invalid residual limits for {channel}")
        actual = resample(measured_time, [numeric(row[channel], channel) for row in measured], grid)
        model = resample(predicted_time, [numeric(row[channel], channel) for row in predicted], grid)
        residual = [estimate - reference for estimate, reference in zip(model, actual)]
        squared_error = math.fsum(dt * (a * a + a * b + b * b) / 3
                                  for dt, a, b in zip(intervals, residual, residual[1:]))
        rmse = math.sqrt(squared_error / (hi - lo))
        peak = max(map(abs, residual))
        require(math.isfinite(rmse) and math.isfinite(peak), f"Nonfinite residual for {channel}")
        metrics[channel] = {"rmse": rmse, "max_abs": peak, "max_rmse_limit": rmse_limit,
                            "max_abs_limit": peak_limit, "pass": rmse <= rmse_limit and peak <= peak_limit}
    return {"status": "PASS" if all(entry["pass"] for entry in metrics.values()) else "FAIL",
            "window_s": [lo, hi], "measured_samples": len(measured), "predicted_samples": len(predicted),
            "channels": metrics}


def file_sha256(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def assess(manifest, run_id, prediction, acceptance):
    paths = {"manifest": manifest, "prediction": prediction, "acceptance": acceptance}
    fingerprints = {label: file_sha256(path) for label, path in paths.items()}
    data = validate(manifest)
    require(data["run_roles"].get(run_id) == "holdout", f"{run_id} must be a designated holdout run")
    measured = [row for row in data["run_rows"] if row["run_id"] == run_id]
    header, predicted = csv_rows(prediction)
    require(set(header) == {TIME, *CHANNELS}, "Prediction columns must match the documented SI trace")
    criteria = json.loads(acceptance.read_text(encoding="utf-8"))
    report = compare(measured, predicted, criteria)
    report.update(dataset_id=data["dataset_id"], run_id=run_id, source_id=measured[0]["source_id"])
    require(all(file_sha256(path) == fingerprints[label] for label, path in paths.items()),
            "Input changed while comparing the holdout run")
    report["sha256"] = fingerprints
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("run_id")
    parser.add_argument("prediction", type=Path)
    parser.add_argument("acceptance", type=Path)
    args = parser.parse_args()
    try:
        report = assess(args.manifest, args.run_id, args.prediction, args.acceptance)
    except (ValueError, KeyError, OSError, TypeError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(report["status"] == "FAIL")


if __name__ == "__main__":
    raise SystemExit(main())
