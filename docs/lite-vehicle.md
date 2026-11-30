# Lite34: dynamically coupled reduced-order Formula Student EV

**Development branch:** public main.
**Runtime:** MATLAB R2025b core language or GNU Octave for portable
kernel tests; no Simulink model compilation or Simscape runtime in this path.  
**Claim:** physically coupled *reduced-order* synthetic engineering prototype.
The high-fidelity four-corner 3D Simscape Multibody `FS_EV_Detailed_Full`
remains a separate, uncompiled gate.

## What actually runs

This backend calls the **existing kernel implementations** underlying
`FS_EV` (Baseline/Detailed/Comparison) through `+fsd/liteRhs.m` and
`+fsd/liteRun.m`, rather than duplicating dynamics in a different language.

| State indices | Owner and coupled mechanism |
| --- | --- |
| 1–3 | World XYZ chassis coordinates |
| 4–6 | Roll, pitch, yaw (ZYX Euler) |
| 7–9 | Chassis translational velocities |
| 10–12 | Chassis angular velocities |
| 13–16 | Independent FL/FR/RL/RR unsprung vertical positions |
| 17–20 | Independent FL/FR/RL/RR unsprung vertical velocities |
| 21–24 | Independent four wheel angular speeds |
| 25–30 | Battery SOC, polarization, temperatures, terminal energy |
| 31–34 | Independent RL/RR differential sun speeds and two torsional shaft twists |

- `kernels/kinematics.m` applies six-axis body velocity, rotation,
  front steering and four suspension displacements to individual corners.
- `kernels/suspension.m` computes four separate spring/damper/ARB/stop
  reactions, with a switchable linear or **hardpoint-derived K&C** law.
- `kernels/tires.m` computes each unilateral normal contact and the
  independent combined-slip longitudinal/lateral forces. Four tire
  forces feed `kernels/body.m` in full roll/pitch/yaw and XYZ dynamics.
- `kernels/wheels.m` applies each wheel's contact torque and its own
  brake torque. Front drive torque is always zero. Vertical contact,
  spring reaction and gravity couple each unsprung body.
- `kernels/halfshafts.m` drives a mechanical torsional RL/RR shaft;
  `kernels/differential.m` models a single motor-driven bevel differential
  and three switchable LSD torque laws. Gear and chain losses are computed
  by existing kernels, followed by motor, inverter, battery and thermal
  state evolution.
- `fsd.liteRun` integrates these **34 dynamically coupled states**
  with fixed-step RK4, using the stiffness-constrained step already
  calculated by `fs_config`. The optional `DriverFcn` allows controlled
  road/steering/torque counterfactuals.

The component graph above is a reduced-order *mechanical* coupling.
Lateral/longitudinal unsprung rigid-body motions, actual double-wishbone
joint constraint forces, high-fidelity flexible components and native
Simscape shaft/rocker power ports are outside this Lite approximation.
The inherited `kernels/body.m` also uses an approximate lateral/yaw
unsprung-mass lump. These approximations need explicit validation
against assembled native Full when a suitable MATLAB host exists.

## MATLAB user entry points

From the FS_EV_Model repository folder or with the repository on path:

```matlab
% One short, physically coupled scenario with all logged states.
[r,c] = fs_lite_run("Baseline","Bump",struct("Duration",2));
m = fs_metrics(r,c);

% Full scenario durations for all eight driver-defined maneuvers,
% for all three switchable component profiles (24 simulations).
report = fs_lite_project(["Baseline","Detailed","Comparison"]);

% Optional short sanity diagnostics, without mislabeling completion:
check = fs_lite_project("Baseline",struct("DurationLimit",0.2));
```

The standard scenarios are Acceleration (8 s), Braking (7 s),
StepSteer (9 s), Circle (14 s), Skidpad (21 s), Endurance (48 s),
SplitMu (8 s) and Bump (7 s). `fs_lite_project` writes a cumulative
`results/lite/lite-run-status.csv` and `lite-metrics.csv`, marking
each simulation **SIMULATED_FULL_HORIZON**, **SHORT_ONLY** or **FAIL**
and preserving source values in SI. Optional `SaveTraces=true` exports
per-run MAT and CSV time histories.

Time-to-75 m is interpolated by the existing `fs_metrics.m`; the
0–75 km/h diagnostic is separate. In simulated acceleration, the 75 m
metric is defined only after actual longitudinal displacement crosses
75 m. Driver-defined skidpad/autocross/endurance trajectories are
**controller/scenario benchmarks**, not geometrically verified Formula
Student event laps. No measured setup or vehicle telemetry is used.

## Prior synthetic prototype verification

1. Lite23 short-run CI: actual `fsd.liteRhs` and `fsd.liteRun`
   invoked for 23 cases: static four-wheel equilibrium, 4 single-corner
   road contact changes, body heave/roll response, steering, 3 LSD modes,
   eight short scenario segments, an integrated asymmetric road step,
   hardpoint-derived K&C fixture and all three reduced variants.
2. Eight-second Baseline acceleration CI:
   actual full 8 s transient under synthetic values. 75 m interpolated
   crossing: **5.181 s**; final speed **35.216 m/s**; 8 s longitudinal
   displacement **166.006 m**. Re-run the public workflow to produce new time histories.
3. **Eight complete Baseline scenario histories**: **8/8 PASS** under the path-gated
   `lite-full-scenarios.yml` off-host workflow, totaling **122 seconds**
   of simulated, 34-state coupled vehicle dynamics. Simulated horizons:
   Acceleration 8 s, Braking 7 s, StepSteer 9 s, Circle 14 s, Skidpad
   21 s, Endurance 48 s, SplitMu 8 s and Bump 7 s. All finite;
   nonnegative normal forces, correct RWD torque routing and full
   requested horizons. The public full-duration job reproduces the scenario matrix.
   This is synthetic time-horizon completion, not full event-course laps.

## Remaining engineering gates

The separate closed-loop course evidence (historical evidence) supersedes the original open-loop benchmarks for ASE lap timing and geometric skidpad completion. The matched Bump comparison (historical evidence) records independently evaluated wheel impulse/work and a spring design change. Native Full and measurement gates remain open.

- Extend the recorded eight Baseline horizons to Detailed and Comparison
  and independently verify all three profiles; quantify timestep
  refinement, controller tracking and force/power defects.
- Maintain a physical ledger for force and torque crossing tire,
  suspension, wheel, shaft, differential, motor and chassis interfaces.
- Convert the competition scenarios into actual 75 m, full skidpad,
  closed-loop autocross and endurance track completion metrics.
- Separately compile, simulate and compare the high-fidelity Simscape
  Multibody Full, including front/rear hardpoint and rocker forces.
- Import team data and validate against independent measured logs;
  current numbers are **synthetic**, not a predictive digital twin.

This new Lite pathway **does not require stopping the user's browser or
running MATLAB on the currently memory-constrained Windows laptop**.
The full-horizon Octave workflows run on GitHub-hosted Ubuntu resources.
