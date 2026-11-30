"""Validate local Formula Student team data and stage a separate parameter set."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re


DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "config"
SOURCE_KINDS = {"measurement": "measured", "manufacturer": "manufacturer-rated",
                "engineering-estimate": "engineering estimate"}
LAYOUTS = {
    "hardpoints": ("axle point", "x_m y_m z_m uncertainty_m"),
    "damper": ("corner", "speed_mps force_n temperature_c"),
    "tire": ("", "load_n slip_ratio slip_angle_rad camber_rad pressure_pa fx_n fy_n mz_nm"),
    "motor_inverter": ("", "speed_radps shaft_torque_nm dc_voltage_v dc_power_w efficiency"),
    "battery": ("test_id", "time_s soc temperature_c current_a voltage_v"),
    "lsd": ("", "slip_radps input_torque_nm bias_torque_nm"),
    "gear_chain": ("stage", "speed_radps torque_nm input_power_w output_power_w"),
    "aero": ("", "speed_mps front_ride_height_m rear_ride_height_m drag_n downforce_n"),
    "runs": (
        "run_id role", "time_s x_m y_m u_mps yaw_rate_radps roll_rad "
        "wheel_fl_radps wheel_fr_radps wheel_rl_radps wheel_rr_radps soc pack_power_w",
    ),
}
POSITIVE_COLUMNS = {"uncertainty_m", "pressure_pa", "voltage_v", "dc_voltage_v"}
NONNEGATIVE_COLUMNS = {"load_n", "time_s", "front_ride_height_m", "rear_ride_height_m"}
POSITIVE_PARAMETERS = {
    "mass", "Ixx", "Iyy", "Izz", "radius", "wheelJ", "motorJ", "diffJ", "sideJ",
    "gearRatio", "chainRatio", "shaftK", "capacity", "tireK", "springF", "springR",
}
NONNEGATIVE_PARAMETERS = {"shaftC", "damperF", "damperR", "lsdPre", "lsdVisc"}
SAFE_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*$")


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def input_file(root, descriptor):
    relative = Path(descriptor["path"])
    require(not relative.is_absolute() and not relative.drive and ".." not in relative.parts,
            f"Expected local relative path: {relative}")
    path = (root / relative).resolve()
    require(path.is_relative_to(root) and path.is_file(), f"File is outside dataset or missing: {relative}")
    with path.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()
    require(digest == descriptor["sha256"], f"SHA-256 mismatch: {relative}")
    return path


def csv_rows(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        header = reader.fieldnames or []
        rows = list(reader)
    require(len(header) == len(set(header)) and None not in header, f"Duplicate columns in {path.name}")
    require(all(set(row) == set(header) and all(value is not None for value in row.values())
                for row in rows), f"Irregular columns in {path.name}")
    return header, rows


def numeric(text, name):
    value = float(text)
    require(math.isfinite(value), f"{name} must be finite")
    if name in POSITIVE_COLUMNS:
        require(value > 0, f"{name} must be positive")
    if name in NONNEGATIVE_COLUMNS:
        require(value >= 0, f"{name} must be nonnegative")
    if name == "soc":
        require(0 <= value <= 1, "soc must be a fraction in [0, 1]")
    if name == "efficiency":
        require(0 < value <= 1, "efficiency must be a fraction in (0, 1]")
    return value


def reference_parameters(path):
    header, rows = csv_rows(path)
    require({"name", "value", "unit", "basis", "status"} <= set(header), "Invalid reference parameter table")
    index = {row["name"]: row for row in rows}
    require(len(index) == len(rows), "Duplicate reference parameters")
    return header, index


def validate_parameters(rows, reference):
    values = {}
    for row in rows:
        name = row["name"]
        require(name in reference and name not in values, f"Unknown or duplicate parameter {name}")
        require(row["unit"] == reference[name]["unit"], f"Unexpected unit for {name}")
        value = numeric(row["value"], name)
        require(numeric(row["uncertainty"], "uncertainty") >= 0, f"Negative uncertainty for {name}")
        if name in POSITIVE_PARAMETERS:
            require(value > 0, f"{name} must be positive")
        if name in NONNEGATIVE_PARAMETERS:
            require(value >= 0, f"{name} must be nonnegative")
        if name in {"gearEta", "chainEta"}:
            numeric(row["value"], "efficiency")
        if name == "socStart":
            numeric(row["value"], "soc")
        values[name] = row
    return values


def validate_table(table, rows, texts, numbers, config):
    previous = {}
    run_roles = {}
    hardpoint_keys = set()
    if table == "hardpoints":
        _, reference = csv_rows(config / "hardpoints.csv")
        hardpoint_keys = {(row["axle"], row["point"]) for row in reference}
    actual_points = set()
    for row in rows:
        require(all(row[name].strip() for name in texts), f"Empty identifier in {table}")
        values = {name: numeric(row[name], name) for name in numbers}
        if table == "hardpoints":
            key = (row["axle"], row["point"])
            require(key in hardpoint_keys and key not in actual_points, f"Unknown or duplicate hardpoint {key}")
            actual_points.add(key)
        elif table == "damper":
            require(row["corner"] in {"FL", "FR", "RL", "RR"}, "Invalid damper corner")
        elif table == "gear_chain":
            require(row["stage"] in {"gear", "chain"}, "Invalid reduction stage")
        elif table in {"battery", "runs"}:
            id_field = "run_id" if table == "runs" else "test_id"
            run = row[id_field]
            require(SAFE_ID.fullmatch(run), f"Invalid {id_field}")
            time = values["time_s"]
            require(run not in previous or time > previous[run], f"Non-increasing time in {run}")
            previous[run] = time
            if table == "runs":
                role = row["role"]
                require(role in {"calibration", "holdout"}, f"Unknown data role for {run}")
                run_roles.setdefault(run, (role, row["source_id"]))
                require(run_roles[run] == (role, row["source_id"]), f"Mixed role or source for {run}")
    return {run: role for run, (role, _) in run_roles.items()}


def validate(manifest_file, config=DEFAULT_CONFIG):
    manifest_file = manifest_file.resolve()
    root = manifest_file.parent
    manifest = json.loads(manifest_file.read_text(encoding="utf-8"))
    require(manifest["schema_version"] == 1 and SAFE_ID.fullmatch(manifest["dataset_id"]),
            "Unsupported schema version or invalid dataset ID")
    sources = manifest["sources"]
    require(sources and manifest["tables"], "Dataset must declare provenance and at least one table")
    for source_id, source in sources.items():
        require(SAFE_ID.fullmatch(source_id) and source["kind"] in SOURCE_KINDS and source["reference"].strip(),
                f"Invalid source {source_id}")
        input_file(root, source)
    header, reference = reference_parameters(config / "parameters.csv")
    parameters, runs, counts = {}, {}, {}
    run_rows = []
    for table, descriptor in manifest["tables"].items():
        require(table == "parameters" or table in LAYOUTS, f"Unknown table {table}")
        path = input_file(root, descriptor)
        columns, rows = csv_rows(path)
        require(rows, f"Empty team-data table {table}")
        if table == "parameters":
            texts, numbers = ["name", "unit"], ["value", "uncertainty"]
        else:
            texts, numbers = (part.split() for part in LAYOUTS[table])
        require(set(columns) == set(texts + numbers + ["source_id"]), f"Unexpected columns in {table}")
        require(all(row["source_id"] in sources for row in rows), f"Unknown provenance in {table}")
        if table == "runs":
            require(all(sources[row["source_id"]]["kind"] == "measurement" for row in rows),
                    "Calibration and holdout runs require measurement provenance")
            run_rows = rows
        if table == "parameters":
            parameters = validate_parameters(rows, reference)
        else:
            roles = validate_table(table, rows, texts, numbers, config)
            runs.update(roles)
        counts[table] = len(rows)
    return {
        "dataset_id": manifest["dataset_id"], "sources": sources, "table_rows": counts,
        "parameter_overrides": parameters, "run_roles": runs, "run_rows": run_rows,
        "reference_header": header, "reference_parameters": reference,
    }


def stage_parameters(data, destination):
    require(data["parameter_overrides"], "No scalar parameters to stage")
    # Use exclusive creation so an existing live or candidate configuration survives.
    with destination.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=data["reference_header"])
        writer.writeheader()
        for name, original in data["reference_parameters"].items():
            row = original.copy()
            candidate = data["parameter_overrides"].get(name)
            if candidate:
                source = candidate["source_id"]
                row.update(value=candidate["value"], basis=f"{data['dataset_id']}:{source}",
                           status=SOURCE_KINDS[data["sources"][source]["kind"]])
            writer.writerow(row)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--write-parameters", type=Path, help="Create a separate parameter CSV")
    args = parser.parse_args()
    try:
        data = validate(args.manifest)
        if args.write_parameters:
            stage_parameters(data, args.write_parameters)
    except (ValueError, KeyError, OSError, TypeError) as error:
        parser.error(str(error))
    print(json.dumps({name: data[name] for name in ("dataset_id", "table_rows", "run_roles")}, indent=2))


if __name__ == "__main__":
    main()
