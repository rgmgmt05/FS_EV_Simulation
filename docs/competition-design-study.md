# Competition design studies

## MathWorks comparison

The comparison uses the [official R2025b Formula Student release 25.2.4.11](https://github.com/simscape/Formula-Student-Vehicle-Simscape/tree/25.2.4.11).
Its quarter-car rigs, dedicated suspension sweep and optimization app, K&C
reports, event and scene libraries, and 2D and 3D viewers define useful stages
for a Formula Student design workflow. The project keeps its single-motor,
chain-driven mechanical LSD and four pushrod double-wishbone corners.

| Workflow | Official R2025b reference | This project and acceptance |
| --- | --- | --- |
| Configure vehicle and exercise subsystems | Parameterized vehicle data, quarter-car rigs, suspension tester and K&C compliance metrics | Profiles and parameter sources, native Driveline bench, four-corner Full and K&C travel checks. Hardpoint optimization and compliance test correlation require a separate suspension metric and input contract. |
| Evaluate a maneuver or a course | Open and closed-loop maneuvers, Hockenheim scenes, skidpad and lap termination | Independently scored 75 m, directed-gate skidpad and autocross, and guarded endurance evaluation on the pinned JSAE ASE simulator route. Course evidence records source and provenance by event. |
| Explore design options | Dedicated hardpoint sweeps, Fast Restart for tunable model parameters | Evaluate discrete combinations of ratios and suspension rates on a common route, view eligible time and energy trade-offs, and repeat selected candidates with the native vehicle. |
| Inspect and communicate results | Simscape views and results apps | Time-energy plot, sortable design table, synchronized A/B route and 3D replay and standard Simulation Data Inspector. |

The study uses MATLAB `combinations`, tables, `uifigure` graphics and the
existing independently tested Python event scorer. Discrete sprocket
options and gate or cone penalties make constrained comparison of a finite
set the first optimization workflow. Before enabling continuous optimization
or parallel design batches, compare the matching objective and feasibility
on the same designs. Use [Simulink Design Optimization](https://www.mathworks.com/help/sldo/sensitivity-analysis.html)
for continuous suspension sensitivities once the tunable variables and
metrics are specified. Use
[SimulationInput and Fast Restart](https://www.mathworks.com/help/simulink/run-multiple-parallel-simulations.html)
for batches of reduced and model-tunable simulations after confirming
equivalence. The `design-fast-restart` check confirmed identical histories
for two reduced configurations with one fixed solver step configured
before compilation and separate `SimulationInput` parameter values.
The study uses one simulation per candidate to preserve each candidate's
chosen solver or model settings. The Full builder writes gear ratios and spring rates
into native block definitions, so build a separate model for each changed
physical configuration and retain guarded resource admission.

## Run and inspect a study

Generate an authored synthetic route from the repository root.

```shell
python -B tools/course_route.py config/events/autocross-synthetic.json route.csv --speed-mps 6
```

```matlab
cfg = fs_config("Detailed","Acceleration");
candidates = combinations(cfg.p.chainRatio*[1 1.10], cfg.p.springF*[1 1.20]);
candidates.Properties.VariableNames = {'chainRatio','springF'};
study = fs_course_study("route.csv","config/events/autocross-synthetic.json", ...
    candidates,"results/course-study",Profile="Detailed");
fs_study_app("results/course-study")
```

Use the same route and speed reference for all cases. Each row is a design
and its numeric columns are named overrides in the configured SI units.
Supply a new output folder. The study calls the existing course runner,
scores each trace through Python 3.11 or newer, and saves its inputs,
table, independent scores, and 3D replays. On Windows, expose the Python
executable as `python`. On Linux and macOS it is `python3`.

The two objectives are penalized event time in seconds and net terminal
energy in kJ. A case must complete the independently scored event and meet
the optional `EnergyLimit_kJ`. A feasible case is on the Pareto front when
every other feasible case trades one objective against the other or has
equal values. Inspect incomplete runs in the table and use A/B replay to
diagnose course following and vehicle response.

Use the default Lite runner for screening. Select `Backend="Simulink"` for
a matched reduced diagram. Select `Backend="Full"` with `Profile="Detailed"`
for spring rates, reduction gear ratio and chain ratio in a guarded Full
run. The `design-study` MATLAB Actions scope generates a four-design Lite
study, checks the UI, and repeats a selected changed design with Full.
The independent `design-sensitivity` scope scores the nominal and shorter
final drives at 90% and 110% of the course speed reference and checks both
designs on the standing 75 m event.
The `design-endurance` scope checks the same ratios over two JSAE ASE
simulator laps in separate Detailed jobs and publishes only numerical
summaries, limits, and source hashes.
Public CI fixtures use the synthetic course. Keep JSAE-derived course and
replay files local according to the [third-party notices](../THIRD_PARTY_NOTICES.md).

## Observed design trade-off

At the nominal front spring rate, moving from chain ratio 3.40 to 3.74
improved scored time in the synthetic autocross, standing 75 m and
two-lap ASE benchmarks. The Lite Detailed battery energy increased by
0.037 kJ, 4.663 kJ and 3.662 kJ respectively at the tested conditions.
Full on the matched synthetic autocross recorded 17.144 kJ at 3.40 and
17.128 kJ at 3.74. The two Full runs used identical route and scoring
input hashes. The energy ordering across the backends motivates checking
model resolution and controller sensitivity before choosing a ratio.
See the [execution record](EXECUTION_STATUS.md) for the run and artifact links.

## Remaining verification

- Connect course, acceleration and endurance results to explicit multi-event
  requirements after measuring their sensitivities.
- Compare controller sample-period sensitivity before interpreting
  sub-tenth-second rankings as stable.
- Extend K&C checks to controlled roll, steering and compliance loads with
  documented metrics and tolerance inputs.
- Record independent measurements and holdout criteria before validation
  on the actual car.
