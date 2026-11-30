# Full vehicle: wheel/chassis angular momentum and wrench-filter power audit

**Scope:** Engineering checks for the body-load and shaft-reaction boundaries. R2025b runtime checks require an adequately provisioned, licensed host.

## 1. Unfiltered spin/body torque balance

For corner i, write the contact wrench at the hub as force F and moment M,
with unit wheel spin axis a, brake torque B, and rear shaft torque S
(S=0 on the front axle).

The present source computes:
- Upright moment: M - a*(a dot M) + a*B
- Spin inertia torque: a*(a dot M + S - B)
- Rear chassis reaction: -a*S

Their vector sum equals M. The applied contact forces stay unchanged.
Consequently the **algebraic unfiltered torque bookkeeping** has the
expected cancellation, including arbitrary oriented wheel axes.

The experimental `tools/verify_full_wrench_bookkeeping.m` exercises the
production `fsd.bodyLoads` and `fsd.shaftReaction` functions with eight
three-dimensional hub orientations and an intentionally duplicated brake
reaction negative control. It emits `full-wrench-bookkeeping.csv`.
Run only through the guarded suite:

```powershell
python -B tools/gate_b.py --suite full-wrench-bookkeeping --detach
```

A passing fixture would establish this specific boundary identity. It
would **not** prove Multibody's coupled dynamic behavior, rigid-body
constraint solvability, steering geometry, or numerical conservation
under time-varying forces.

## 2. Force/torque filters and port-power error

The Full generator sets a six-state strictly proper wrench filter per
body and hub (`State-Space`, `A=-I/tau`, `B=I/tau`,
`C=I`, `D=0`, `tau=WrenchFilterTime`) before converting commands
to physical force/torque inputs. It separately filters torque actuation
through `Transfer Fcn` and `Simulink-PS Converter` blocks.

These **computational filters** permit requested wrench and actually
applied wrench to differ during transients. At each frame, define
instantaneous port-power discrepancy as

```text
deltaP = (F_applied - F_requested) · v_world
       + (M_applied - M_requested) · omega_world
```

The sum over FL/FR/RL/RR and chassis is an observable numerical
coupling error at the Multibody wrench boundary. The signed time
integral reveals a net artificial work contribution; the integrated
absolute difference prevents positive and negative errors from
cancelling in the diagnostic. This port-power measure alone is **not**
a complete whole-vehicle energy balance; independent tire/shaft
power, aerodynamic/rolling losses, and filter sensitivity remain
required. At launch time, no measured Full trace exists, and no pass
threshold is asserted.

## 3. Reproduction on an actual Full trace

`fs_gate_b("full-smoke")` on this experimental branch writes
`B2 smoke-wrench-history.csv` and `Static-wrench-history.csv`,
using the new `fsd.exportFullWrenchHistory` helper. The CSV is an
exact row-wise export of existing logged `requestedWrenches`,
`appliedWrenches`, `hubMotion`, `chassisMotion` and the simulation
time grid. It uses 0-based indexed names `requested_0`–`requested_29`
and corresponding 30, 72 and 18 channel sets for machine processing.

On any computer with Python 3.11+:

```powershell
python -B tools/audit_full_wrench_power.py "B2 smoke-wrench-history.csv" --output wrench-audit.json
python -B tools/test_audit_full_wrench_power.py -v
```

Without independently justified tolerances, the analyzer reports
`ANALYSIS_ONLY`. Optional `--limit-j` and `--limit-relative`
must be explicitly supplied for a pass/fail gate; do not assume an
arbitrary default. Test both the simulated transient and the
`WrenchFilterTime` and `ShaftInputFilter` parameter sensitivity
before drawing design conclusions.

**Reference:** `docs/readiness-gates.md` Gate B–C and the initial-speed audit.
The source baseline
remain unchanged. This experimental PR should be reviewed and
executed on R2025b before merging.

## 4. Native tire contact boundary fixture (full mechanism not required)

The additional guarded `full-tire-contact` suite exercises the **actual**
`fsd.nativeTires` function rather than a surrogate Python implementation.
It uses a known horizontal spin axis, a six-wrench contact moment, and all
three selectable tire variants; it compares seven conditions per variant
(21 cases total):

1. At 5 mm tire penetration and zero speed, the normal contact force equals
   `tireK * penetration`, with no spurious traction or axial moment.
2. At 20 mm tire clearance, the unilateral contact force and wrench vanish.
3. At pure rolling (`wheelOmega = longitudinalSpeed / radius`),
   longitudinal slip force is approximately zero, and the rolling-resistance
   moment extracts spin power.
4. Increasing/decreasing wheel speed relative to ground travel changes
   the sign of longitudinal force and wheel-spin reaction correctly.
5. A rigid yaw rotation of the wheel frame and travel direction rotates the
   world-frame force and moment and retains the same local tire signals.
6. The `fsd.contactPower` calculation confirms equality of split-coordinate
   wheel-plus-upright work and contact-patch work at the raw unfiltered
   contact boundary.
7. A deliberately injected, unmatched axial wheel moment must cause
   the contact-power identity to fail (negative control).

Run on a licensed R2025b host, **subject to the existing memory/job watchdog**:

```powershell
python -B tools/gate_b.py --suite full-tire-contact --detach
```

The output is `results/native-coupling/full-tire-contact/native-contact-physics.csv`.
This is an isolated contact constitutive/boundary test; a passing result
is not evidence that a **loaded Full four-corner model** has compiled or
completed a transient. The mathematics depend on a level-road
vertical ground normal and synthetic parameters, so correlate to real
tire tests before considering predictive results.

**Present result: SOURCE PREPARED / MATLAB NOT RUN.** Use the guarded R2025b suites to collect host evidence.
