"""Convert JSAE ASE_Endurance v2.1.0 fast_lane.ai to a Lite driver route."""

import argparse
import csv
import hashlib
import json
import math
import struct
import zipfile
from pathlib import Path

from course_route import waypoints
from score_events import gates_from_config, ordered_crossings


ASSET = "https://github.com/JSAE-ARCHIVES/FSAEJ-simulator/releases/download/v2.1.0/ASE_Endurance.zip"
DIGEST = "9a871624e1667a93aaf81858f5639d8394da20f19f7e95a961ba8718f89d9c75"
MEMBER = "ASE_Endurance/ai/fast_lane.ai"


def timing_gates(dummy):
    # This pinned KN5 has an identity root and direct, childless dummy nodes.
    nodes = {}
    for i in range(4):
        ends = []
        for side in ("L", "R"):
            name = f"AC_TIME_{i}_{side}".encode("ascii")
            marker = struct.pack("<II", 1, len(name)) + name + struct.pack("<IB", 0, 1)
            if dummy.count(marker) != 1:
                raise ValueError(f"Invalid timing node {name!r}")
            transform = struct.unpack_from("<16f", dummy, dummy.index(marker) + len(marker))
            ends.append((transform[12], -transform[14]))
        (x, y), (u, v) = ends
        nodes[str(i)] = dict(center_m=[(x+u)/2, (y+v)/2], forward=[y-v, u-x],
                             half_width_m=math.dist(*ends)/2)
    return nodes


def route_from_archive(path, laps, speed, minimum_distance=None):
    with path.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != DIGEST:
            raise ValueError("Expected JSAE v2.1.0 ASE_Endurance.zip")
        stream.seek(0)
        with zipfile.ZipFile(stream) as archive:
            raw = archive.read(MEMBER)
            gates = timing_gates(archive.read("ASE_Endurance/Dummy.kn5"))
    version, count, _, _ = struct.unpack_from("<4i", raw)
    if (version, count) != (7, 676):
        raise ValueError("Unexpected ASE fast lane header")
    points = []
    for i, (x, height, z, arc, index) in enumerate(
        struct.iter_unpack("<4fi", raw[16:16 + 20 * count])
    ):
        if index != i or not all(map(math.isfinite, (x, height, z, arc))):
            raise ValueError(f"Invalid ASE point {i}")
        # Assetto Corsa Y up to vehicle-world Z up. Retain source origin.
        points.append((x, -z))
    if math.dist(points[-1], points[0]) > 3:
        raise ValueError("Fast lane closure exceeds 3 m")
    centerline = points + points[:1]
    lap_distance = math.fsum(math.dist(a, b) for a, b in zip(centerline, centerline[1:]))
    if minimum_distance is not None:
        if not math.isfinite(minimum_distance) or minimum_distance <= 0:
            raise ValueError("Minimum course distance must be positive and finite")
        laps = math.ceil(minimum_distance / lap_distance)
    config = dict(event="endurance", centerline_m=centerline, laps=laps, runout_segments=12)
    rows = waypoints(config, speed, 2.0)
    lap = ["1", "2", "3", "0"]
    event = dict(event="timed-lap", start_gate="0", lap_gates=lap, laps=laps, gates=gates,
                 nominal_lap_distance_m=lap_distance,
                 source=ASSET, source_sha256=DIGEST, attribution="JSAE FSAEJ-simulator",
                 license="CC BY-NC-SA 4.0", modification="Projected AC timing nodes to (x,-z) metres")
    geometry = [dict(time_s=i, x_m=x, y_m=y) for i, (_, x, y, _) in enumerate(rows)]
    order = ["0", *(lap * laps)]
    crossed, reason = ordered_crossings(geometry, gates_from_config(gates), order)
    if reason or len(crossed) != len(order):
        raise ValueError("Fast lane did not cross all directed timing gates")
    return rows, event


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("output", type=Path)
    length = parser.add_mutually_exclusive_group()
    length.add_argument("--laps", type=int, default=1)
    length.add_argument("--minimum-distance-m", type=float, help="Round up to whole simulator laps")
    parser.add_argument("--speed-mps", type=float, default=6.0)
    parser.add_argument("--timing-json", type=Path, help="Write simulator timing gates for score_events.py")
    parser.add_argument("--limits-json", type=Path, help="Attach endurance limits to the timing document")
    args = parser.parse_args()
    if args.limits_json and not args.timing_json:
        parser.error("Endurance limits require a timing document")
    if args.timing_json and (args.timing_json.exists() or args.timing_json.resolve()==args.output.resolve()):
        parser.error("Timing and route require distinct new output files")
    rows, event = route_from_archive(args.archive, args.laps, args.speed_mps, args.minimum_distance_m)
    if args.limits_json:
        event["event"] = "endurance"
        event["limits"] = json.loads(args.limits_json.read_text(encoding="utf-8"))
    with args.output.open("x", newline="", encoding="utf8") as handle:
        writer = csv.writer(handle)
        writer.writerow(("arc_m", "x_m", "y_m", "target_speed_mps"))
        writer.writerows(rows)
    if args.timing_json:
        with args.timing_json.open("x", encoding="utf8") as stream:
            json.dump(event, stream, indent=2)
    print(f"{len(rows)} points including runout, final arc {rows[-1][0]:.3f} m")
    print(f"Derived from JSAE FSAEJ-simulator, CC BY-NC-SA 4.0. Source: {ASSET}")


if __name__ == "__main__":
    main()
