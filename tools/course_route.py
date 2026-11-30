"""Create an ordered waypoint and speed table from an event definition."""

import argparse
import csv
import json
import math
from pathlib import Path


def skidpad_points(config):
    radius = config.get("radius_m", 9.125)
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError("Skidpad radius must be positive")
    points = [(0.0, -radius), (0.0, 0.0)]
    for side in (1, 1, -1, -1):
        start = math.pi if side == 1 else 0.0
        for i in range(1, 96):
            angle = start - side * i * 2 * math.pi / 96
            points.append((side * radius + radius * math.cos(angle), radius * math.sin(angle)))
        points.append((0.0, 0.0))
    points.extend(((0.0, radius), (0.0, radius * 2)))
    return points


def event_points(config):
    event = config["event"]
    if event == "skidpad":
        return skidpad_points(config)
    if event == "acceleration":
        angle = math.radians(config.get("heading_deg", 0))
        return [(distance * math.cos(angle), distance * math.sin(angle)) for distance in (0, 75, 100)]
    if event not in {"autocross", "endurance"}:
        raise ValueError(f"Unsupported route type: {event}")
    centerline = [tuple(point) for point in config["centerline_m"]]
    laps = config.get("laps", 1)
    if len(centerline) < 4 or centerline[0] != centerline[-1] or type(laps) is not int or laps < 1:
        raise ValueError("The circuit must be closed and have a positive integral lap count")
    # Extend beyond the final timing gate before stopping at the route end.
    runout = config.get("runout_segments", 1)
    if type(runout) is not int or not 1 <= runout < len(centerline):
        raise ValueError("Invalid number of lap runout segments")
    return [*(centerline[:-1] * laps), *centerline[:runout + 1]]


def waypoints(config, cruise_mps, braking_mps2):
    if not math.isfinite(cruise_mps) or not math.isfinite(braking_mps2) or min(cruise_mps, braking_mps2) <= 0:
        raise ValueError("Cruise speed and braking capability must be positive and finite")
    points = event_points(config)
    if not all(len(p) == 2 and all(math.isfinite(v) for v in p) for p in points):
        raise ValueError("Route coordinates must be finite pairs")
    distance = [0.0]
    for a, b in zip(points, points[1:]):
        step = math.dist(a, b)
        if step <= 1e-9:
            raise ValueError("Consecutive waypoints must be distinct")
        distance.append(distance[-1] + step)
    return [
        (s, x, y, min(cruise_mps, math.sqrt(2 * braking_mps2 * (distance[-1] - s))))
        for s, (x, y) in zip(distance, points)
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("event", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--speed-mps", type=float, required=True)
    parser.add_argument("--braking-mps2", type=float, default=2.0)
    args = parser.parse_args()
    config = json.loads(args.event.read_text(encoding="utf-8"))
    rows = waypoints(config, args.speed_mps, args.braking_mps2)
    with args.output.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("arc_m", "x_m", "y_m", "target_speed_mps"))
        writer.writerows(rows)


if __name__ == "__main__":
    main()
