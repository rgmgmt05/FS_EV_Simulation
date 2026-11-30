# Execution status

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
