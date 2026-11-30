# MATLAB platform and verification plan

Use public main for engineering changes. Local R2025b Update 1 is the
interactive reference release. The public workflows request the same release
through MathWorks MATLAB Actions on standard Ubuntu runners. Install only the
products used by each job. Record installation, licensing, compilation and
simulation separately. [MATLAB Actions setup and licensing](https://github.com/matlab-actions/setup-matlab)

| Objective | Standard feature and decision | Evidence required |
| --- | --- | --- |
| Inspect and edit models | Use Simulink Agentic Toolkit for model hierarchy, parameters, library selection, scoped edits and diagnostics. | Confirm named interfaces and compiled topology on a licensed local session. |
| Simulate and test | Retain `Simulink.SimulationInput`. Use `matlab.unittest` and the official CI test action. Evaluate Simulink Test harnesses first for braking, split friction and port checks. Use `parsim` after serial evidence and memory sizing. | Match initial state, input and end conditions. Preserve negative controls, the independent Python scorer and power ledgers. |
| Review signals | Use Simulation Data Inspector for time-series alignment and tolerance comparisons. Import existing runs with `fs_sdi_run`. The design app provides setup editing and geometric 3D replay. | Confirm channel values, sample times and units using Lite replay and generated Simulink results. |
| Vehicle and components | Assess Vehicle Dynamics Blockset templates against the RWD mechanical LSD and four pushrod corners. Use Simscape Driveline and Multibody for native probes. Evaluate Simscape Electrical and Battery equivalent circuits at the existing boundaries. | Measure initialization, inertia, power flow and thermal response on each subsystem before integrating a replacement. Keep Lite34 for portable design studies. |
| Calibration and requirements | Evaluate Simulink Design Optimization and use Requirements Toolbox with Simulink Test for traceability when practical. | Calibrate with traceable inputs and evaluate with independent measurements. |

The local R2025b manifests list MATLAB, Simulink, Stateflow, Simulink Test,
Simscape, Driveline, Multibody, Electrical, Battery, Vehicle Dynamics Blockset,
Simulink Design Optimization, Requirements Toolbox, Parallel Computing
Toolbox and Variant Manager. Verify licenses at the point of use.

PR checks run three short Lite profiles, the 75 m benchmark and generated
reduced Simulink. The manual `lite-horizons` scope runs the 24 full-duration
conditions. The manual `native-ports` scope runs two native port fixtures
before any hosted assembly work. Qualify hosted partition resource limits
before attempting Full. Keep the Windows watchdog for local runs. Octave
and Python remain independent portable checks.

[SimulationInput and sim](https://www.mathworks.com/help/simulink/slref/sim.html) ·
[Simulation Data Inspector](https://www.mathworks.com/help/simulink/inspect-and-analyze-simulation-results.html) ·
[Vehicle Dynamics Blockset templates](https://www.mathworks.com/help/vdynblks/ref/virtualvehiclecomposer-app.html) ·
[MATLAB test reporting](https://github.com/matlab-actions/run-tests)
