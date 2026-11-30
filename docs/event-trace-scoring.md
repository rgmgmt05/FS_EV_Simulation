# Independent event trace scoring

Use `fs_event_trace(r,file)` to export timestamped position, speed, terminal
pack power, SOC, voltage, current and component temperatures from an FS EV
run. Positive terminal power discharges the pack. The same columns apply to
the reduced Baseline and native Detailed traces. The exporter has been
reviewed against the existing signal definitions and awaits R2025b execution.

`python -B tools/score_events.py <trace.csv> <event.json>` emits a JSON
result with source hashes. Results under `results/events/offline-trace-scoring`
include seven repeatable Python tests and one archived B1 MATLAB acceleration
trace. No new MATLAB run contributed to those results.

| Event | Scoring basis | Evidence scope |
| --- | --- | --- |
| Acceleration | First interpolated 75 m forward projection from rest, terminal speed and integrated signed pack energy through that instant | Archived synthetic-parameter B1 trace. Model start is its initial reference point. Official beam and staging offsets are external event setup. |
| Skidpad | Finite directed gates enforce two right laps and two left laps, then the exit. Average the second lap on each side before adding cone penalties. | Synthetic figure-eight trajectory. Default centerline radius, width and lap order follow the cited FSG reference. |
| Autocross | A configurable circuit has ordered directed checkpoints and a lap count. Cone envelopes and sampled reference-point corridor departures are separate from lap time. | Synthetic two-lap software fixture. Actual course and cone locations must be supplied. |
| Endurance | Configured ordered laps and measured terminal energy, SOC, voltage, current, pack power and motor/inverter/pack temperatures with explicit bounds. | Synthetic two-lap software fixture. Circuit and limits are examples. |

Each custom gate defines a center, a forward normal, and a half-width in
metres. A forward intersection must land within the aperture. An early
re-crossing of the timing line invalidates an incomplete checkpoint
sequence. The lap time remains separately visible from cone penalties.
Cone detection uses a configured reference-point envelope swept between
samples. Corridor detection counts sampled reference points and cannot
establish wheel or vehicle-envelope eligibility. Temperature thresholds or
penalty magnitudes in the fixture carry no competition-authority claim.

The 75 m metric follows the [Formula SAE Japan event outline](https://www.jsae.or.jp/formula/fsaej/outline/).
The skidpad dimensions and lap order follow D4.1 and D4.2 of the
[Formula Student Germany 2026 rules](https://www.formulastudent.de/fileadmin/user_upload/all/2026/rules/FS-Rules_2026_v1.1.pdf).
Competition-specific course coordinates, local rules and timing offsets
remain inputs to the event configuration.

## Course reference and controller

`python -B tools/course_route.py <event.json> <route.csv> --speed-mps <m/s>`
creates an ordered arc-length table with a speed reference and a zero-speed
exit. Route points are distinct on each segment; a skidpad center point may
recur after a full lap. Rectangular circuit examples are discrete software
fixtures. Replace them with a continuous, physically driveable course for
vehicle testing.

`fsd.courseCommand` computes a bounded pure-pursuit steering request from
world position, heading and speed. An externally retained arc cursor limits
projection to the next route interval, preventing a jump at the shared
skidpad center. Feed the next cursor through a sampled Unit Delay when
connecting the controller. Supply wheelbase and steering limits from the
selected vehicle configuration and let the existing powertrain/brake
controller follow the speed reference. Guarded suite `course-controller`
will run the separate R2025b algebraic fixture before any vehicle integration.

Nine offline Python tests now cover scoring and the new route files.
Route tests (historical evidence)
The MATLAB controller is source-only. Next acceptance covers connecting
its discrete loop to the reduced and Full vehicle models and running real
guarded laps with wheel-envelope track checks and vehicle protections.

## Local ASE setup comparison

Run the pinned importer first. For each design, use a separate local output folder. Run `run_lite_route_octave(routeFile,traceFile,'ASE',1.0)` with GNU Octave and the tools folder on the path. Repeat with chain scale 1.1. The harness writes replay.mat in its working directory. Name the trace trace.csv, copy the matching gate document as timing.json, and save the scorer output as score.json. Compare the two folders with tools/compare_lite_ase.py. Keep the route and replay local under the JSAE terms described in [third-party notices](../THIRD_PARTY_NOTICES.md).
