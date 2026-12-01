# Autonomous engineering runbook: complete FS EV prototype

## Public development plan

Use public main and topic branches for checkpoints. The [readiness gates](readiness-gates.md) define evidence quality. Track independent workstreams in [execution status](EXECUTION_STATUS.md).

Follow the [MATLAB adoption plan](matlab-platform.md) for standard tools,
validation and execution. Run reduced MATLAB and Simulink checks on PRs.
Run synthetic batches on official MATLAB Actions when local resources are
scarce. Use licensed local MATLAB for SATK inspection and interactive checks.

Use the [R2025b delivery acceptance](DELIVERY_PLAN.md) for the integrated
workbench, package construction and independent clean-folder verification.

| Independent work | Acceptance | Integration dependency |
|---|---|---|
| Lite34 design runs | Eight scenarios × three profiles, independent balances, negative controls and history refinement | No native compile |
| Project UI and saved-run 3D comparison | Change a front spring, run Bump, compare tire load and body response, replay both setups after restart and reproduce via CLI | Lite result and configuration |
| JSAE course conversion | Verify source hash, axis mapping, horizontal scale, ordered route and closure | No vehicle simulation |
| Closed-loop events | Verify tracking on fixtures, then JSAE geometry, independent directed gates, 75 m timing, energy and limits | Feedback driver and verified geometry for each claimed metric |
| Competition design study | Screen the same course across a discrete design grid, display feasible time and energy trade-offs, replay two setups and confirm a selected design in Full | Scored course runner and bounded Full job |
| Native Full and real-car correlation | Guarded staged assembly and simulation, then matched Lite comparison and measured holdout | M0 before native work, actual data before correlation |

## Definition of finished

Build an engineering-usable, **physically coupled**, R2025b-compatible RWD Formula Student EV simulation project with one motor, gearbox+chain+mechanical LSD, and four spatial double-wishbone/pushrod corners. Preserve the low-cost Baseline and representative selectable candidates for uncertain parts. Deliver real simulations, independent physical and numerical verification, actual competition-style 75 m/skidpad/autocross/endurance scenario machinery, reproducible configs, plots, evidence, and real-car data-import interfaces.

A generated `.slx` or standalone Multibody rig is a **partial milestone**. A software-only test is distinct from runtime physical verification, and a synthetic scenario result is distinct from vehicle-correlated competition performance. Data-based calibration/holdout validity remains **BLOCKED pending team measurements**. Report the highest truthful milestone completed.

## Unattended execution contract

- Advance M0–M4 independently where dependencies allow. Use synthetic benchmark parameters in public tests.
- Preserve passing checkpoints. Review changes on topic branches before merging to main.
- Record public source versions, PASS/FAIL/BLOCKED states, artifact hashes and next actions. Export only anonymized results.
- Keep human-readable logs short; preserve raw diagnostic files under versioned `results` as appropriate without committing oversized binary caches. Use small decisive experiments, static checks, and independent evidence, rather than repeated expensive Full runs.
- Agent connection or usage limits can interrupt local work. Ensure the most recent committed state allows another Codex session to continue with **one instruction**, and do not rely on running after agent/session termination.
- If an independent workstream is blocked, mark it BLOCKED with cause and exact next action, then advance a different nondependent task. Never claim success when a check was not run.

## Before launching any MATLAB process

1. Read current execution status and readiness gates. Check immutable source revision and available resources before starting MATLAB.
2. Existing watchdog in `tools/gate_b_windows.py` is mandatory: one job across checkouts, 4 GiB process-tree commit cap, 900-s wall time, at least 2 GiB host RAM reserve, durable progress and kill-on-close; never bypass it for large builds, never raise these budgets as a workaround, never kill unrelated MATLAB sessions.
3. If free memory <2 GiB: **no MATLAB start**. The Full suites require at least 6 GiB at launch and enough to cover the configured job memory budget plus the host reserve. The runner checks before preparing an archive, and the supervisor checks again before launch. During execution the watchdog maintains the configured reserve. If host is busy, perform code review or standalone lightweight offline work.
4. Open native models only through the guarded admission and process supervision.
5. For a direct executable startup failure (`File system inconsistency`): isolate a minimal guarded `matlab.exe -batch` job with environment, preference/temp/cache-path diagnostics and exit status. Prove direct startup before a Full test. Keep heavy local MATLAB Agent calls out of the hot path until process ownership is controlled.
6. Test watchdog with one tiny real MATLAB job, including timeout/cleanup, and retain the passing Python Windows tests.
7. Keep automatic Multibody Explorer disabled on Full updates. The hosted
   Full compile and simulation preserved the headless model setting.
8. Use R2025b `sldiagnostics` for generated diagrams and `compile(mechanism)` and
   `computeState` for staged assembly. The hosted workflow qualified the
   isolated ports, chassis, separate corners, pairs, four-corner chassis and
   Full compile under the resource cap. Use the matching scoped jobs for regressions.

## M0/M1: Full compilation diagnosis and system proof

Start with the [execution record](EXECUTION_STATUS.md). It lists the generated,
compiled, simulated and physically checked scopes and their exact hosted runs.

A. Map architecture from physical-conserving ports and logs: 6-DOF chassis ownership, 4 independent suspension corners, five force/moment filters, actual spring/rocker/tire forces, 2 rear mechanical shaft/wheel states. Check no duplicate energy source and sign-convention agreement.

B. Run a staged compilation ladder with explicit source partitions: (i) port fixtures, (ii) one-corner movable assembly, (iii) front/rear paired corners, (iv) four-corner isolated chassis, (v) assembled Full without transient, (vi) Full short transient. For each step collect diagram-update outcome, joint assembly warning, block/state/constraint counts where available, memory peak, elapsed time, and model SHA. Reuse established R2025b generator; physically simplify only a *clearly labeled diagnostic variant*.

C. Diagnose constraint rank/overconstraint, near-singular geometry, opposing initialization targets, repeated spatial joints, excessive dense Jacobian size, and unwanted Simulink↔Simscape direct feedthrough. Confirm cause by minimal counterfactual: removing/reintroducing one subsystem changes memory/compile behavior.

D. Repair real root causes while maintaining physical equivalence and engineering constraints. If 16 GiB host cannot compile high-fidelity assembly in ≤4 GiB job budget, preserve that high-fidelity variant; implement a properly coupled reduced/co-simulation alternative that fits hardware, with explicit fidelity, transport, energy accounting and physical validation. Do not call it a solved high-fidelity Full compile.

E. Investigate native initial-speed target conflicts via actual high-priority target/zero-input initial speed and energy tests. Carefully distinguish rotational speed ratio, generalized vs wheel rate, carrier and motor speeds. Verify mechanical energy and momentum exchange between component boundaries.

F. End M1 only after model generation **and** diagram compilation **and** physically coupled vehicle simulation pass, with quantitative negative controls and Baseline regression.

## M2: Independent engineering credibility

- Independently reconstruct net wheel, driveline, chassis and road-contact power, gravitational potential, kinetic energy, tire slip/rolling losses, torque/reaction and filter contributions from independently logged signals; record model approximations, residual units, scales and error tolerances.
- Four-corner static support, roll/pitch/yaw sign, K&C camber/toe/travel, damper power sign, left/right symmetry, isolated bump/rebound, unilateral contact loss and recovery, split-mu traction and coast.
- Repeat for representative plausible Variant alternatives; prove parameter sensitivity with causal direction, avoid only checking parameter-name selection.
- Time-history convergence at multiple steps/resolutions for vehicle speed, yaw, roll, wheel speeds, LSD slip, SOC and cumulative energy. Include negative controls that deliberately violate physics or units and must fail. Compare to Baseline but interpret differences by fidelity.

## M3: Event-ready scenarios

- **Acceleration:** first interpolated 75-meter longitudinal crossing from rest, correct time origin, speed and battery energy. Distinguish 75 km/h as a separate diagnostic.
- **Skidpad:** actual left/right trajectory and lap/event geometry; track completion logic and timers, steering sign verification, penalties where defined.
- **Autocross:** track and lap definition, closed-loop driver, off-track/cone hit detection and penalties, speed and thermal constraints, completion proof.
- **Endurance:** configurable event course and laps/distance, energy/SOC/voltage/current/thermal protection and event-completion logic, not a short controller sine-wave.
- Run Baseline + Detailed + meaningful Variant comparison with reproducible inputs and cautious interpretation (all synthetic until measured vehicle data exist).
- Follow the [competition design study](competition-design-study.md) for
  candidate screening, independent scoring, shortlist inspection and
  matched Full confirmation.

## M4: Deliverables and release

- Engineering-ready model generator and regenerable SLX, config/provenance register with units, selectable alternatives, per-scenario scripts and evidence. No hardcoded private paths beyond documented local installation settings.
- Tested one-command reproducibility and Windows resource-aware runner; concise overall PASS/FAIL/BLOCKED machine-readable and human-readable scorecards and visualization reports.
- Typed and checked real-car input pipeline plus parameter calibration, independent holdout-test interfaces, and explicit data request list. Unavailable measurements remain `BLOCKED_DATA`.
- Document limitations (approximate gyroscopic spin transport, provisional wrench filters, approximate tire/aero/thermal/driver models) and conditions to replace approximations.

## Control checkpoints

| Gate | Evidence that changes state to PASS |
| --- | --- |
| M0 | 7 watchdog stand-in tests + bounded *actual* MATLAB smoke, clean shutdown, environment and version/exit record |
| M1 | Full/reduced-coupled generated, **compiled and ran**, four corners affect load-bearing dynamics, native driveline tests, init consistency, Baseline regression |
| M2 | Independent signed power/energy, K&C, contact/split-mu, negative controls, quantitative time-history refinement and variant runs |
| M3 | Completed geometrically defined 75 m/skidpad/autocross/endurance event tests with logged timing/energy, not placeholders |
| M4 | Regenerable package, measurable data interfaces and clear bounded claims; vehicle-measurement validation only with genuine data |

## Host and sources

- Use a licensed MATLAB R2025b host and the guarded [Windows launcher](../tools/gate_b.py).
- MathWorks references: [Multibody assembly constraints](https://www.mathworks.com/help/sm/ug/assembling-multibody-systems.html), [compilation diagnostics](https://www.mathworks.com/help/simulink/ug/troubleshoot-and-speed-up-simulation-performance.html), [large Simscape compilation options](https://www.mathworks.com/help/simscape/ug/about-scalable-compilation.html), [Multibody Explorer setting](https://www.mathworks.com/help/sm/ref/openmultibodyexploreronmodelupdateorsimulation.html).

**Do not stop at a source code or ZIP artifact and describe it as a completed engineering simulation. Finish the highest reachable verified milestone, checkpoint every result, and continue through the next dependency-resolved milestone until an external runtime or measurement blocker is documented.**
