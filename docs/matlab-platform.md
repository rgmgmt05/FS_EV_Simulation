# MATLAB platform and verification plan

Use public main for engineering changes. Local R2025b Update 1 is the
interactive reference release. The public workflows request the same release
through MathWorks MATLAB Actions on Ubuntu 24.04, supported by R2025b. Install only the
products used by each job. Record installation, licensing, compilation and
simulation separately. [MATLAB Actions setup and licensing](https://github.com/matlab-actions/setup-matlab)

| Objective | Standard feature and decision | Evidence required |
| --- | --- | --- |
| Inspect and edit models | Use Simulink Agentic Toolkit for model hierarchy, parameters, library selection, scoped edits and diagnostics. | Confirm named interfaces and compiled topology on a licensed local session. |
| Simulate and test | Retain `Simulink.SimulationInput`. Use `matlab.unittest` and the official CI test action. Evaluate Simulink Test harnesses first for braking, split friction and port checks. Use `parsim` after serial evidence and memory sizing. | Match initial state, input and end conditions. Preserve negative controls, the independent Python scorer and power ledgers. |
| Review signals | Use Simulation Data Inspector for time-series alignment and tolerance comparisons. Open A/B runs directly from the design app or import existing runs with `fs_sdi_run`. The design app provides setup editing and synchronized 3D replay. | Confirm channel values, sample times and units using Lite replay and generated Simulink results. |
| Vehicle and components | Assess Vehicle Dynamics Blockset templates against the RWD mechanical LSD and four pushrod corners. Use Simscape Driveline and Multibody for native probes. Evaluate Simscape Electrical and Battery equivalent circuits at the existing boundaries. | Measure initialization, inertia, power flow and thermal response on each subsystem before integrating a replacement. Keep Lite34 for portable design studies. |
| Calibration and requirements | Evaluate Simulink Design Optimization and use Requirements Toolbox with Simulink Test for traceability when practical. | Calibrate with traceable inputs and evaluate with independent measurements. |

The local R2025b manifests list MATLAB, Simulink, Stateflow, Simulink Test,
Simscape, Driveline, Multibody, Electrical, Battery, Vehicle Dynamics Blockset,
Simulink Design Optimization, Requirements Toolbox, Parallel Computing
Toolbox and Variant Manager. Verify licenses at the point of use.

PR checks run three short Lite profiles, the 75 m benchmark and generated
reduced Simulink. The manual `lite-horizons` scope runs the 24 full-duration
conditions. The manual `design-ui` scope exercises the actual app and exports
a PNG from a virtual display. The manual `native-ports` scope runs the port
fixtures. The manual `native-assembly` scope executes the chassis, front-left
and rear-left partitions on independent hosted jobs. The `native-axles`
scope checks the front and rear pairs, and `native-four` checks all four
corners on one chassis. The `native-driveline` scope builds and simulates the
native driveline vehicle. The `native-full-compile` scope generates and updates
the Full diagram. Run `native-full-smoke` after that compile passes to check
the static and short acceleration transients. `native-full-causality` runs
the four separate road steps, preload-matched spring changes and split-friction
LSD cases with zero-motor and disconnected-load controls.
`native-full-refinement` runs three solver step settings each for braking,
step steering and split friction, plus a separate contact recovery test.
`native-full-75m` scores matched Full and Lite acceleration traces.
`native-full-suite` uses the original aggregated Full acceptance entry point.
The `validation-suite` scope
runs the main vehicle and standalone rigs. Each native assembly job admits the MATLAB
process to a Linux cgroup with swap disabled and caps its new memory charges
at 4 GiB minus startup resident memory. It requires 6 GiB of available memory
before assembly and records resource accounting. Multibody assembles the model
and computes hub frame positions for comparison with the synthetic hardpoints
using a 1 mm nominal geometry tolerance. Move each assembled lower arm by
2 degrees in compression and rebound. Compare Multibody damper stroke with
the Lite K&C lookup at the measured hub travel, using a 0.05 mm tolerance for
this local sweep. Qualify the hosted partitions before attempting Full.
Keep the Windows watchdog for local runs. Octave and Python remain independent
portable checks.

`lite-refinement` compares physical histories at three step sizes for each
Lite profile. `event-benchmarks` executes the synthetic autocross designs
and the two-lap JSAE ASE benchmark on independent jobs and hands their saved
traces to the Python scorer.
`endurance-distance` extends the ASE Baseline benchmark to at least 20 km
by whole simulator laps.
`simulink-course` runs matched reduced and native Full diagrams on the
synthetic autocross. Standard Zero-Order Hold and Unit Delay blocks provide
the sampled interface to the shared Lite path follower. Independent
scoring uses the full trajectory, while the two-run design app checks the
sampled native pose and wheel forces on a virtual display.

[SimulationInput and sim](https://www.mathworks.com/help/simulink/slref/sim.html) ·
[Simulation Data Inspector](https://www.mathworks.com/help/simulink/inspect-and-analyze-simulation-results.html) ·
[Vehicle Dynamics Blockset templates](https://www.mathworks.com/help/vdynblks/ref/virtualvehiclecomposer-app.html) ·
[MATLAB test reporting](https://github.com/matlab-actions/run-tests)
