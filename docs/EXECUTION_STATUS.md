# Execution status

The first [public Octave regression](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46403509239)
passed. The table lookup fixture differed from the reference by at most
4.10e-12 in the logged history and 7.28e-12 in the motor cases. The same
short fixture ran in 6.70 s instead of 38.13 s for Detailed and 7.42 s
instead of 46.95 s for Comparison on that runner. These times apply to
that fixture. The full-duration runs have separate acceptance.

On public main at `0816d70`, the
[MATLAB and reduced Simulink checks](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46409459984)
passed all five tests in R2025b Update 1, including the 75 m benchmark and
both Data Inspector result imports. All 24 full-duration Lite conditions
completed in [MATLAB](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46409460700)
and [Octave](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46409460069).
The [native port job](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46409468166)
passed unit checks and simulated the isolated native subsystem. MATLAB jobs
now select Ubuntu 24.04 explicitly to match the R2025b support matrix.

The first [hosted assembly run](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46533745593)
admitted and constructed all three partitions under the memory cap. The
direct Multibody compiler rejected the open transform ports reserved for
downstream Simulink sensors and force blocks. The standalone assembly now
queries the mechanical frames directly and emits those ports only for diagram generation.

The [bounded assembly and travel check](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46535666558)
passed the chassis, front-left and rear-left partitions. Each chassis started
at the synthetic 0.285184 m height target. The nominal hub location errors
were below 1 mm. The largest damper stroke difference from Lite K&C across
the four compression and rebound cases was 0.56 micrometers. The peak
new cgroup charge was 394 MiB, with no out-of-memory events.

The [hosted R2025b design replay](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46535978841)
ran and saved two synthetic Bump setups, replayed both at 1.50 s, compared the
damper trace with the saved run and verified two reusable Data Inspector
imports. Its artifact contains a screenshot of the app.

| Scope | Public evidence and remaining gates |
| --- | --- |
| Lite34 solver, component profile selection and sampled route control | Implemented and simulated across eight scenarios and three profiles in MATLAB and Octave. |
| Table lookup optimization | Compared with the prior interpolation in a clean checkout. See the per-history errors and fixture timings above. |
| Design UI and replay | A/B setup editing, synchronized 3D replay, damper travel, SOC, terminal energy and Data Inspector import are implemented. The R2025b display fixture passed with the synthetic Bump runs. |
| Native Full | Isolated port checks and initial chassis and single-corner assembly passed. Single-corner damper travel agreed with the Lite K&C lookup. Paired-corner and Full diagram compilation, coupled transients and dynamic cross-fidelity verification are pending. |
| Event assessment | 75 m, directed-gate skidpad and ASE simulator lap scoring implemented. The [course comparison](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46403509102) passed. Surveyed boundaries, cone eligibility, actual autocross and competition endurance remain open. |
| Measurement validation | BLOCKED_DATA. Public examples use synthetic data. |

The public workflows use the clean checkout and local fixtures. Record new evidence
by public commit and distinguish results from prior synthetic prototype runs. Use
the [parallel work plan](AUTONOMOUS_RUNBOOK.md) and [acceptance gates](readiness-gates.md).
