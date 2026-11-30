# FS_EV_Model: engineering readiness and acceptance gates

These gates define the **next testable engineering release**.
An existing green `results/tests.csv` is evidence of software smoke tests and internal
equation consistency. It is not evidence of measured vehicle accuracy.

## Illustrative benchmark architecture

Apply these gates per backend and use case. Lite design studies,
course intake and graphical acceptance may proceed during native Gate B.
See [workstream dependencies](AUTONOMOUS_RUNBOOK.md).

- Single drive motor, RWD; front traction torque = 0.
- Motor -> reduction gear -> chain/sprockets -> mechanical LSD -> RL/RR halfshafts.
- Both axles: double wishbones and pushrod/rocker/spring/damper geometry.
- Other inputs must be tagged as measured, manufacturer-rated, engineering estimate,
  or synthetic. Preserve the unknown-parts multiple-candidate / easy-selection design.

## Gate A: reproducibility and metric integrity

- `fs_project()` regenerates the main SLX and executes the main software tests.
- `fs_validation_suite()` additionally executes the native Driveline and Multibody rigs.
- Model runs in a fresh MATLAB R2025b session with local installed products.
- No hidden state from MATLAB base workspace; all model parameters have a source and unit.
- Acceleration **competition** metric is first crossing of 75 m of longitudinal
  progress, from a stationary start, with interpolated time; 0-75 km/h is a separate
  diagnostic. Either metric is NaN when not reached.
- Unit fixtures independently check synthetic speed and displacement signals.
- Existing 80-group results belong to the earlier commit. New tests must be run
  before updating result files or claiming an increased passing count.

## Gate B: native mechanics dynamically coupled into whole-vehicle Detailed

Required proof, by tracing *physical ports and state ownership* in the compiled model:

1. Exactly one traction motor, gear, chain and mechanical LSD physical path.
2. Independent RL and RR shaft and wheel dynamics, with correct equal-and-opposite
   differential reaction torque and positive passive dissipation.
3. Both front and rear *left and right* pushrod double wishbone mechanisms,
   including tire contact, reactions and rocker/damper forces, affect the moving vehicle.
4. Changing a real mechanical parameter (LSD preload, spring stiffness or hardpoint)
   demonstrably changes the relevant output, with sign/magnitude explained.
5. The compact Baseline remains available and still passes its regression tests.
6. Avoid double-counting chassis vertical, lateral or rotational degrees of freedom.
7. Report every approximate model, including any K&C table, as approximate,
   even when derived from a native Multibody rig.

Acceptable implementation choices include a fully conservative physical network or
an explicitly derived co-simulation interface with force/torque and power exchange.
A standalone bench sim that does not feed back to the main vehicle does **not** pass B.

## Gate C: independent physics and numerical validation

Add tests that **do not merely replay the same arithmetic performed by a kernel**:

- Independently compute torque/gear-ratio/velocity and shaft energy balances using
  measured boundary signals, rotational kinetic energy changes, and dissipated power.
- Independently reconstruct acceleration from position/velocity changes and verify
  local/global frame conventions, including roll/pitch/yaw.
- Apply static corner loads and road steps; independently check total normal load,
  quasi-static weight transfer, suspension motion ratio and damper power sign.
- Verify contact loss/re-contact, split-friction traction, compression/rebound and
  symmetric straight running.
- Perform step-size refinement on **time histories** of speed, yaw rate, roll,
  wheel angular speeds, LSD slip, SOC and accumulated energy; not final speed alone.
- Validate all advertised active variants. A selected profile name is insufficient.
- Error tolerances need physical units, an explicit normalization, and sensitivity
  checks. Record numerical convergence rates, not only PASS/FAIL flags.
- Native rigs must also be regenerated, compiled, simulated and verified after
  edits. A successful 0.10 s multibody smoke test alone does not prove load-bearing
  suspension dynamics.

## Gate D: actual competition tasks

- 75 m acceleration: time from standstill, arrival speed and pack energy.
- Skidpad: parameterized full test geometry with start/finish and left/right lap
  detection; report event times rather than radius alone.
- Autocross: closed-loop driver/path controller and course geometry, completed
  lap detection, cones and penalties handled distinctly.
- Endurance: actual course/lap count or distance, energy, voltage/current limits,
  thermal constraints and run completion. A 48 s sinusoidal velocity trace remains
  only a controller bench.
- Compare at least the initial, perturbed and alternative Variant designs; explain
  meaningful changes and uncertainty. Never treat synthetic provisional parameters
  as a predicted competition score.

## Gate E: real-car applicability

Requires actual team measurements/specifications and identifiable parameter bounds:
hardpoints, geometry, masses/inertias, dampers/ARB, tire data vs load/camber/pressure,
motor torque/speed/efficiency limits, sprocket ratio/efficiency, LSD breakaway/bias,
battery OCV/internal resistance/thermal parameters, aero and track data.

Use hold-out experimental measurements for model validation, with tolerances
selected from measurement uncertainty and design use cases. Release may state
**prototype suitable for comparative experiments** before E, but must not state
**predictive digital twin / validated competition results** before E.

## Versioned verification evidence

For each gate save an independently reproducible `results/` evidence package:
- exact Git SHA, MATLAB release, product licenses, scenario, solver and model hash;
- input parameters and their provenance;
- positive and negative controls (mutations that must cause tests to fail);
- numerical time-series traces, not only aggregate metrics;
- model/block/port graph and native solver reports;
- checks passed/failed/not run and reasons.

Keep public main at the verified revision until the candidate passes the
relevant checks in licensed R2025b. Use the local installation within the
Windows limits or the corresponding MathWorks Actions workflow.
