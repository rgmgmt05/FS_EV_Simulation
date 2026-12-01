# Independent event trace scoring

Use `fs_event_trace(r,file)` to export timestamped position, speed, terminal
pack power, SOC, voltage, current and component temperatures from an FS EV
run. Positive terminal power discharges the pack. The same columns apply to
Lite, reduced Simulink and native Detailed traces. The MATLAB course workflow
uses the exporter for independent scoring.

`python -B tools/score_events.py <trace.csv> <event.json>` emits a JSON
result with source hashes. Results under `results/events/offline-trace-scoring`
include seven repeatable Python tests and one archived B1 MATLAB acceleration
trace. No new MATLAB run contributed to those results.

| Event | Scoring basis | Evidence scope |
| --- | --- | --- |
| Acceleration | First interpolated 75 m forward projection from rest, terminal speed and integrated signed pack energy through that instant | Archived synthetic-parameter B1 trace. Model start is its initial reference point. Official beam and staging offsets are external event setup. |
| Skidpad | Finite directed gates enforce two right laps and two left laps, then the exit. Average the second lap on each side before adding cone penalties. | Synthetic figure-eight trajectory. Default centerline radius, width and lap order follow the cited FSG reference. |
| Autocross | A configurable circuit has ordered directed checkpoints and a lap count. Cone envelopes and sampled reference-point corridor departures are separate from lap time. | Three synthetic closed-loop setups completed in MATLAB. Supply actual course and cone locations for event analysis. |
| Endurance | Configured ordered laps and simulated terminal energy, SOC, voltage, current, pack power and motor/inverter/pack temperatures with explicit bounds. | Two timed ASE simulator laps completed. Limits use the public synthetic pack and thermal parameters. |

Each custom gate defines a center, a forward normal, and a half-width in
metres. A forward intersection must land within the aperture. An early
re-crossing of the timing line invalidates an incomplete checkpoint
sequence. The lap time remains separately visible from cone penalties.
The scorer sweeps the configured reference-point envelope between samples.
Enable `wheel_envelope_radius_m` in a course with a centerline corridor to
count outside samples by wheel and reject a run if any wheel envelope
leaves the corridor. With `marker_radius_m` on a cone, the scorer also
sweeps each wheel circle against that cone and records which cones touch
the wheel envelopes. The MATLAB course runner exports wheel centers with
`fs_event_trace(r,file,c)`. These are planar wheel envelopes in a sampled
centerline corridor. Supply surveyed boundaries and event-specific
disqualification criteria for competition analysis.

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
controller follow the speed reference. The `simulink-course` verification
executes the separate R2025b algebraic fixture before the vehicle integration.

The Lite vehicle calls the controller every 20 ms. The explicit Simulink
course model uses a 20 ms plant sample and a Unit Delay on the path cursor.
Full also delays the sensor input by one 20 ms sample to separate the
sampled controller from the continuous Simscape physical network.
The normal maneuver diagrams retain their scenario drivers.
See the [execution record](EXECUTION_STATUS.md) for tested routes, designs
and limits.

## MATLAB course runs and comparison

```shell
python -B tools/course_route.py config/events/autocross-synthetic.json auto-route.csv --speed-mps 6
```

```matlab
fs_course_run("auto-route.csv","results/auto-nominal")
fs_course_run("auto-route.csv","results/auto-alternative",Profile="Comparison")
```

Select `Backend="Simulink"` for the generated reduced diagram or
`Backend="Full"` for native Multibody and Driveline. Full uses the Detailed
profile. These calls build separate course diagrams in the output folders.
The design app displays native runs using the logged chassis and hub frames.
For Full, `replay.mat` retains original solver samples near a 10 ms display
grid. `trace.csv` and the MATLAB return value keep the whole logged history.

```shell
python -B tools/score_events.py results/auto-nominal/trace.csv config/events/autocross-synthetic.json > results/auto-nominal/score.json
python -B tools/score_events.py results/auto-alternative/trace.csv config/events/autocross-synthetic.json > results/auto-alternative/score.json
```

```matlab
fs_course_compare(["results/auto-nominal";"results/auto-alternative"],"results/auto-comparison")
```

The comparison reads the same course replays and independent score files.
The CSV retains the setup, status, cone penalty and energy. The PNG shows
the trajectories and the time and energy trade-off. The design app can also
open the two `replay.mat` files.

For a local ASE endurance check, add `--laps 2 --limits-json config/events/ase-endurance-limits.json`
to the pinned importer command, then pass the resulting timing JSON to the
scorer. The energy allowance uses 70% of the provisional 21 Ah capacity at
350 V. Keep the converted course and replay local.

Use `--minimum-distance-m 20000` instead of `--laps` to round up to a whole
number of ASE simulator laps at the nominal distance. The scoring summary
reports both completed nominal distance and distance integrated from the
trajectory. The 20 km benchmark uses the approximate endurance distance
in the [2026 Formula SAE Japan event overview](https://en.jsae.or.jp/formula/fsaej/outline/).

## Local ASE setup comparison

Run the pinned importer first. For each design, use a separate local output folder. Run `run_lite_route_octave(routeFile,traceFile,'ASE',1.0)` with GNU Octave and the tools folder on the path. Repeat with chain scale 1.1. The harness writes replay.mat in its working directory. Name the trace trace.csv, copy the matching gate document as timing.json, and save the scorer output as score.json. Compare the two folders with tools/compare_lite_ase.py. Keep the route and replay local under the JSAE terms described in [third-party notices](../THIRD_PARTY_NOTICES.md).
