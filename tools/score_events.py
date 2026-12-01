"""Score time-aligned Formula Student simulation traces independently of MATLAB."""

import argparse
from bisect import bisect_right
import csv
import hashlib
import json
import math
from pathlib import Path


REQUIRED = {"time_s", "x_m", "y_m", "speed_mps", "pack_power_w"}
WHEELS = ("fl", "fr", "rl", "rr")
ENDURANCE_CHANNELS = {
    "soc_min": ("soc", min),
    "voltage_min_v": ("pack_voltage_v", min),
    "discharge_current_max_a": ("pack_current_a", max),
    "regen_current_min_a": ("pack_current_a", min),
    "pack_temp_max_c": ("pack_temp_c", max),
    "motor_temp_max_c": ("motor_temp_c", max),
    "inverter_temp_max_c": ("inverter_temp_c", max),
    "power_max_w": ("pack_power_w", max),
}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_trace(path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        require(reader.fieldnames and REQUIRED <= set(reader.fieldnames), "Missing trace columns")
        require(len(reader.fieldnames) == len(set(reader.fieldnames)), "Duplicate trace columns")
        return [{name: float(value) for name, value in row.items()} for row in reader]


def validate_trace(trace):
    require(len(trace) >= 2, "At least two trace samples are required")
    columns = set(trace[0])
    require(REQUIRED <= columns, "Missing trace channels")
    require(all(set(row) == columns and all(math.isfinite(value) for value in row.values())
                for row in trace), "Trace has irregular or nonfinite data")
    require(all(a["time_s"] < b["time_s"] for a, b in zip(trace, trace[1:])),
            "Trace timestamps must be strictly increasing")
    require(all(row["speed_mps"] >= 0 for row in trace), "Speed must be nonnegative")


def interpolate(a, b, fraction):
    return {name: value + fraction * (b[name] - value) for name, value in a.items()}


def time_window(trace, start, finish):
    times = [row["time_s"] for row in trace]

    def sample(at):
        index = min(bisect_right(times, at), len(times) - 1)
        fraction = (at - times[index - 1]) / (times[index] - times[index - 1])
        return interpolate(trace[index - 1], trace[index], fraction)

    return [sample(start), *(row for row in trace if start < row["time_s"] < finish), sample(finish)]


def net_energy(trace):
    return math.fsum(
        (b["time_s"] - a["time_s"]) * (a["pack_power_w"] + b["pack_power_w"]) / 2
        for a, b in zip(trace, trace[1:])
    )


def acceleration(trace, config):
    a = trace[0]
    require(a["speed_mps"] <= 0.05, "Acceleration trace must begin at rest within 0.05 m/s")
    heading = math.radians(config.get("heading_deg", 0))
    require(math.isfinite(heading), "Acceleration heading must be finite")

    def displacement(row):
        return (row["x_m"] - a["x_m"]) * math.cos(heading) + (row["y_m"] - a["y_m"]) * math.sin(heading)

    for first, second in zip(trace, trace[1:]):
        left, right = displacement(first), displacement(second)
        if left < 75 <= right:
            finish = interpolate(first, second, (75 - left) / (right - left))
            duration = finish["time_s"] - a["time_s"]
            window = time_window(trace, a["time_s"], finish["time_s"])
            return {"status": "COMPLETE", "time_75m_s": duration,
                    "terminal_speed_mps": finish["speed_mps"], "net_pack_energy_j": net_energy(window)}
    return {"status": "DNF", "time_75m_s": None, "terminal_speed_mps": None, "net_pack_energy_j": None}


def gates_from_config(config):
    gates = {}
    for name, data in config.items():
        x, y = data["center_m"]
        nx, ny = data["forward"]
        width = data["half_width_m"]
        length = math.hypot(nx, ny)
        require(all(map(math.isfinite, (x, y, nx, ny, width, length))) and width > 0 and length > 0,
                f"Invalid gate geometry for {name}")
        gates[name] = (x, y, nx / length, ny / length, width)
    return gates


def forward_crossing(first, second, gate):
    x, y, nx, ny, half_width = gate
    px, py = first["x_m"] - x, first["y_m"] - y
    qx, qy = second["x_m"] - x, second["y_m"] - y
    before, after = px * nx + py * ny, qx * nx + qy * ny
    if before < 0 <= after:
        fraction = -before / (after - before)
        transverse = (-px * ny + py * nx) + fraction * (-(qx - px) * ny + (qy - py) * nx)
        if abs(transverse) <= half_width:
            return first["time_s"] + fraction * (second["time_s"] - first["time_s"])
    return None


def ordered_crossings(trace, gates, order):
    require(len(order) >= 2 and all(name in gates for name in order), "Invalid ordered course gates")
    found = []
    for first, second in zip(trace, trace[1:]):
        crossings = []
        for name, gate in gates.items():
            instant = forward_crossing(first, second, gate)
            if instant is not None:
                crossings.append((instant, name))
        for instant, name in sorted(crossings):
            if name == order[len(found)] and (not found or instant > found[-1]):
                found.append(instant)
                if len(found) == len(order):
                    return found, None
            elif name == order[0] and found:
                return found, "Timing line crossed before the required checkpoints"
    return found, None


def skidpad_course(radius=9.125, half_width=1.5):
    require(math.isfinite(radius) and math.isfinite(half_width) and radius > half_width > 0,
            "Invalid skidpad radius or width")
    geometry = {
        "center": {"center_m": [0, 0], "forward": [0, 1], "half_width_m": half_width},
        "exit": {"center_m": [0, radius], "forward": [0, 1], "half_width_m": half_width},
    }
    quarters = {}
    for side, sign in (("right", 1), ("left", -1)):
        initial = math.pi if sign == 1 else 0
        quarters[side] = []
        for number in (1, 2, 3):
            theta = initial - sign * number * math.pi / 2
            name = f"{side}-{number}"
            quarters[side].append(name)
            geometry[name] = {
                "center_m": [sign * radius + radius * math.cos(theta), radius * math.sin(theta)],
                "forward": [sign * math.sin(theta), -sign * math.cos(theta)],
                "half_width_m": half_width,
            }
    order = ["center"]
    for side in ("right", "right", "left", "left"):
        order.extend([*quarters[side], "center"])
    order.append("exit")
    return gates_from_config(geometry), order


def segment_distance_sq(point, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length_sq = dx * dx + dy * dy
    progress = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / length_sq if length_sq else 0
    u = min(1, max(0, progress))
    return (point[0] - a[0] - u * dx)**2 + (point[1] - a[1] - u * dy)**2


def xy(trace):
    return [(row["x_m"], row["y_m"]) for row in trace]


def wheel_positions(trace, corner):
    x, y = f"{corner}_x_m", f"{corner}_y_m"
    require({x, y} <= set(trace[0]), f"Missing wheel trace for {corner.upper()}")
    return [(row[x], row[y]) for row in trace]


def swept_hit(point, radius, positions):
    return any(segment_distance_sq(point, a, b) <= radius**2 for a, b in zip(positions, positions[1:]))


def course_observations(trace, config):
    positions = xy(trace)
    wheel_radius = config.get("wheel_envelope_radius_m")
    wheels = {}
    if wheel_radius is not None:
        require(math.isfinite(wheel_radius) and wheel_radius > 0 and config.get("centerline_m") is not None,
                "A positive wheel radius and a course corridor are required")
        wheels = {corner: wheel_positions(trace, corner) for corner in WHEELS}
    hits = []
    wheel_hits = []
    for cone in config.get("cones", []):
        radius = cone["envelope_radius_m"]
        point = tuple(cone["center_m"])
        require(radius > 0 and math.isfinite(radius) and len(point) == 2 and all(map(math.isfinite, point)),
                "Invalid cone envelope")
        wheel_hit = False
        if wheels and "marker_radius_m" in cone:
            marker_radius = cone["marker_radius_m"]
            require(math.isfinite(marker_radius) and marker_radius > 0, "Invalid cone marker radius")
            wheel_hit = any(swept_hit(point, marker_radius+wheel_radius, samples) for samples in wheels.values())
            if wheel_hit:
                wheel_hits.append(cone["id"])
        if wheel_hit or swept_hit(point, radius, positions):
            hits.append(cone["id"])
    require(len(set(hits)) == len(hits), "Duplicated cone IDs")
    centerline = config.get("centerline_m")
    off_course = None
    wheel_observations = {}
    if centerline is not None:
        width = config["centerline_half_width_m"]
        require(len(centerline) >= 2 and width > 0 and math.isfinite(width), "Invalid course corridor")
        require(all(len(point) == 2 and all(map(math.isfinite, point)) for point in centerline),
                "Nonfinite course centerline")
        segments = list(zip(centerline, centerline[1:]))
        off_course = sum(min(segment_distance_sq(p, a, b) for a, b in segments) > width**2 for p in positions)
        if wheels:
            require(width > wheel_radius, "Wheel radius exceeds the corridor half-width")
            threshold_sq = (width-wheel_radius)**2
            outside = {corner: [min(segment_distance_sq(p, a, b) for a, b in segments) > threshold_sq
                                for p in samples] for corner, samples in wheels.items()}
            wheel_observations = {
                "wheel_envelope_outside_samples": sum(any(row) for row in zip(*outside.values())),
                "wheel_envelope_outside_by_corner": {corner: sum(samples) for corner, samples in outside.items()},
                "wheel_cone_hits": wheel_hits,
            }
    penalty = config.get("cone_penalty_s", 0)
    require(math.isfinite(penalty) and penalty >= 0, "Invalid cone penalty")
    return {"cone_hits": hits, "cone_penalty_s": penalty * len(hits), "off_course_samples": off_course,
            **wheel_observations}


def endurance_limits(trace, energy, config):
    limits = config["limits"]
    required = set(ENDURANCE_CHANNELS) | {"energy_max_j"}
    require(required <= set(limits) <= required | {"voltage_max_v"}, "Incomplete or unknown endurance limits")
    channels = ENDURANCE_CHANNELS.copy()
    if "voltage_max_v" in limits:
        require(limits["voltage_min_v"] < limits["voltage_max_v"], "Invalid voltage range")
        channels["voltage_max_v"] = ("pack_voltage_v", max)
    violations = []
    observed = {}
    for key, (channel, bound) in channels.items():
        require(channel in trace[0] and math.isfinite(limits[key]), f"Missing {channel} or invalid {key}")
        value = bound(row[channel] for row in trace)
        observed[key] = value
        if (bound is min and value < limits[key]) or (bound is max and value > limits[key]):
            violations.append(key)
    require(math.isfinite(limits["energy_max_j"]) and limits["energy_max_j"] > 0, "Invalid energy limit")
    observed["energy_max_j"] = energy
    if energy > limits["energy_max_j"]:
        violations.append("energy_max_j")
    return observed, violations


def lap_statistics(trace, crossings, gate_count):
    starts = crossings[::gate_count]
    intervals = list(zip(starts, starts[1:]))
    return {
        "lap_times_s": [stop - start for start, stop in intervals],
        "lap_net_pack_energy_j": [net_energy(time_window(trace, start, stop)) for start, stop in intervals],
    }


def score(trace, config):
    validate_trace(trace)
    event = config["event"]
    if event == "acceleration":
        return {"event": event, **acceleration(trace, config)}
    require(event in {"skidpad", "autocross", "endurance", "timed-lap"}, f"Unknown event: {event}")
    if event == "skidpad":
        gates, order = skidpad_course(config.get("radius_m", 9.125), config.get("half_width_m", 1.5))
    else:
        gates = gates_from_config(config["gates"])
        lap = config["lap_gates"]
        count = config.get("laps", 1)
        require(isinstance(count, int) and not isinstance(count, bool) and count > 0, "Invalid lap count")
        require(len(lap) >= 1 and lap[-1] == config["start_gate"], "Lap must finish at its start gate")
        order = [config["start_gate"], *(lap * count)]
    crossings, reason = ordered_crossings(trace, gates, order)
    status = "COMPLETE" if len(crossings) == len(order) else "DNF"
    if reason:
        status = "INVALID_COURSE"
    result = {"event": event, "status": status,
              "gates_completed": len(crossings), "gates_required": len(order), "crossings_s": crossings}
    if reason:
        result["reason"] = reason
    if crossings:
        end = crossings[-1] if result["status"] == "COMPLETE" else trace[-1]["time_s"]
        timed = time_window(trace, crossings[0], end)
        if event in {"endurance", "timed-lap"}:
            timed_points = xy(timed)
            result["travel_distance_m"] = math.fsum(math.dist(a, b) for a, b in zip(timed_points, timed_points[1:]))
            if "nominal_lap_distance_m" in config:
                lap_distance = config["nominal_lap_distance_m"]
                require(math.isfinite(lap_distance) and lap_distance>0, "Invalid nominal lap distance")
                result["completed_nominal_distance_m"] = ((len(crossings)-1)//len(lap))*lap_distance
        if event == "timed-lap":
            result["net_pack_energy_j"] = net_energy(timed)
            if len(crossings) == len(order):
                result.update(lap_statistics(timed, crossings, len(lap)))
            return result
        result.update(course_observations(timed, config), net_pack_energy_j=net_energy(timed))
        if result["off_course_samples"] or result.get("wheel_envelope_outside_samples"):
            result["status"] = "OFF_COURSE"
        if event == "endurance":
            observed, violations = endurance_limits(timed, result["net_pack_energy_j"], config)
            result.update(observed_limits=observed, limit_violations=violations)
            if violations:
                result["status"] = "LIMIT_VIOLATION"
    if len(crossings) == len(order):
        elapsed = crossings[-1] - crossings[0]
        if event == "skidpad":
            right, left = crossings[8] - crossings[4], crossings[16] - crossings[12]
            result.update(timed_right_s=right, timed_left_s=left)
            elapsed = (right + left) / 2
        else:
            result.update(lap_statistics(timed, crossings, len(lap)))
        result.update(elapsed_s=elapsed, penalized_s=elapsed + result["cone_penalty_s"])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("event", type=Path)
    args = parser.parse_args()
    config = json.loads(args.event.read_text(encoding="utf-8"))
    result = score(read_trace(args.trace), config)
    for name, path in (("trace_sha256", args.trace), ("event_sha256", args.event)):
        with path.open("rb") as stream:
            result[name] = hashlib.file_digest(stream, "sha256").hexdigest()
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
