# Execution status

The first [public Octave regression](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46403509239)
passed. The table lookup fixture differed from the reference by at most
4.10e-12 in the logged history and 7.28e-12 in the motor cases. The same
short fixture ran in 6.70 s instead of 38.13 s for Detailed and 7.42 s
instead of 46.95 s for Comparison on that runner. These times apply to
that fixture. The full-duration runs have separate acceptance.

The first [official MATLAB Actions run](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46404288752)
installed R2025b Update 1 and launched the test runner. The tests initially
failed to resolve project functions. The test fixture now adds the source
root and the portable full-duration check uses syntax valid in both engines.
The [follow-up MATLAB run](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46406742930)
passed all three Lite tests. The reduced Simulink job generated and simulated
the 75 m benchmark and imported both result formats to Data Inspector. The
two equality assertions expected double counts and R2025b returned int32.
The assertions now compare the numeric counts, and the final rerun will
establish acceptance.

| Scope | Status for the public starting snapshot |
| --- | --- |
| Lite34 solver, component profile selection and sampled route control | Implemented. Prior synthetic Octave evidence covered all eight Baseline horizons, the 75 m run, the geometric skidpad and one timing-gate lap of the ASE simulator course. Repeat in public CI. |
| Table lookup optimization | Implemented. The fixture in the integrated workflow compares against the previous interpolation in a clean checkout. Runtime equivalence and all 24 horizons are pending. |
| Design UI and replay | Implemented. Two synthetic Bump MAT files are included. Licensed R2025b GUI acceptance is pending. |
| Native Full | Generator and guarded stages available. A prior Full generation and isolated port checks ran. Full diagram compilation, transient and cross-fidelity verification are pending. |
| Event assessment | 75 m, directed-gate skidpad and ASE simulator lap scoring implemented. Surveyed boundaries, cone eligibility, actual autocross and competition endurance remain open. |
| Measurement validation | BLOCKED_DATA. Public examples use synthetic data. |

The public workflows use the clean checkout and local fixtures. Record new evidence
by public commit and distinguish results from prior synthetic prototype runs. Use
the [parallel work plan](AUTONOMOUS_RUNBOOK.md) and [acceptance gates](readiness-gates.md).
