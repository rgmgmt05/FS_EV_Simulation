# Formula Student EV design and simulation benchmark

R2025b and GNU Octave workflows for a synthetic single-motor RWD Formula Student
EV. The benchmark has a reduction gear, chain, mechanical LSD, and independent
double-wishbone pushrod suspension at all four wheels.

| Workflow | Entry point |
| --- | --- |
| Setup comparison, synchronized 3D replay and curves | fs_design_project() or fs_design_app() |
| Competition workbench, interactive design and packaged examples | [fs_workbench() and R2025b quick start](docs/QUICK_START.md) |
| Competition design grid, time-energy trade-offs and 3D shortlist review | [fs_course_study() and fs_study_app()](docs/competition-design-study.md) |
| Short Lite34 command-line study | fs_lite_run("Baseline","Bump") |
| Closed-loop course runs and setup comparison | fs_course_run() and fs_course_compare() |
| Eight synthetic scenarios across three Lite34 profiles | fs_lite_project() |
| Build and run the reduced Simulink vehicle | fs_project() |
| Reduced vehicle plus Driveline and Multibody bench validation | fs_validation_suite() |
| Native Full generation and staged protected tests | tools/gate_b.py and tools/gate_b_ladder.py |
| Portable source, scoring and runtime-policy checks | python -B tools/run_offline_checks.py |

Open the [saved Bump comparison](examples/bump/README.md) using MATLAB to replay
two setups without simulating. Select damper travel, pack state of charge or
terminal energy in the plot. Use **Open in SDI** to open loaded runs in
Simulation Data Inspector when Simulink is available. See [Lite34 usage](docs/lite-vehicle.md) for setup
overrides, interfaces and replay. For a neutral-source checkout, FS_EV.slx is
generated on first use of fs_run or fs_select, or explicitly with fs_build.
Create the other models using fs_driveline, fs_multibody and the guarded Full
suites. Create and inspect runtime results locally under results/.

## ASE simulator course

Obtain ASE_Endurance.zip from [JSAE v2.1.0](https://github.com/JSAE-ARCHIVES/FSAEJ-simulator/releases/tag/v2.1.0).
Run this command with Python 3.11 or later.

```shell
python -B tools/import_ase_route.py ASE_Endurance.zip ase-route.csv --timing-json ase-timing.json
```

Load the CSV in fs_design_app, or pass its four numerical columns in options.Route
to fs_lite_run("Baseline","Acceleration",options). Export the run with
fs_event_trace(r,"trace.csv") and score it with tools/score_events.py.
The derived geometry and MATLAB route data remain local. See [notices](THIRD_PARTY_NOTICES.md).
The [course workflow](docs/event-trace-scoring.md) includes a synthetic autocross
comparison and a two-lap ASE example with electrical and thermal limits.

## Development and evidence

Use the public main branch as the development line. PRs and pushes run portable
checks on ubuntu-latest without repository secrets. Separate workflows cover 24
full-duration synthetic cases and closed-loop course comparison. MATLAB GUI and
native assembly require licensed R2025b and the documented runner constraints.

The official MATLAB Actions workflow runs R2025b Update 1 on Ubuntu 24.04 for the Lite and
reduced Simulink checks. See the [MATLAB platform plan](docs/matlab-platform.md)
for expanded batches, design replay, native assembly and local SATK use.

```matlab
saved = load(fullfile("examples","bump","replay-baseline.mat"),"r");
runID = fs_sdi_run(saved.r,"Baseline Bump");
Simulink.sdi.view
```

[Development plan](docs/AUTONOMOUS_RUNBOOK.md) · [Acceptance gates](docs/readiness-gates.md) ·
[Execution status](docs/EXECUTION_STATUS.md) · [Third-party notices](THIRD_PARTY_NOTICES.md)
