# Full vehicle: isolate front spring stiffness from preload and measure chassis causality

## Finding and physical meaning

In the current Full generator, front spring stiffness is multiplied by
`SpringScale`, while the spring's natural length is fixed. Varying
`SpringScale` therefore changes **two physical conditions simultaneously**:
incremental spring stiffness and the static force at nominal spring length.
The existing `Soft_Front_Springs` / `Stiff_Front_Springs` sweep in
`fs_gate_b("full")` can show sensitivity but does not isolate stiffness.

The independent reference `tools/audit_full_spring_preload.py` uses
`config/parameters.csv`, the actual Full hardpoint distance in
`config/hardpoints.csv`, and centered finite differences of the pinned
Gate A front K&C `DamperTravel_m` archive:

- Front nominal damper length: about **0.159201 m**.
- Front effective centered motion ratio: about **0.519528**, the value
  used as `c.knc(mid,5)` by the Full generator. This is distinct from the
  provisional reduced-model `p.mrF = 0.78`.
- Sprung-load contribution per front corner: about **549.453 N**.
- Target front spring axial preload per corner: about **1057.601 N**.
- Baseline spring natural extension over nominal length: about **0.027118 m**.
- Under the original fixed-length 0.75 / 1.25 stiffness sweep, this
  nominal-geometry preload changes by roughly **-264.4 N / +264.4 N**
  per front spring. Both front corners together differ by about
  **-528.8 N / +528.8 N** in raw axial spring force at fixed geometry.

These quantities are synthetic source/reference calculations and must be
distinguished from a measured R2025b Full vehicle transient.

## Experimental modification (opt-in, legacy behavior preserved)

At a front corner, define its nominal geometry length `Lnom`,
baseline natural length `L0`, nominal stiffness `k`, scale `s>0`.
The source baseline uses `k_effective=k*s` and `L0_effective=L0`.

The opt-in mode `PreserveSpringPreload=1` uses

```text
k_effective = k*s
L0_effective = Lnom + (L0 - Lnom)/s
F_at_nominal = k_effective*(L0_effective - Lnom)
             = k*(L0 - Lnom)
```

The force equality holds at **nominal geometry only**. Actual spring
loads and global equilibrium will change when the mechanism deforms,
and must be established by real simulation. This feature adjusts only
the **two front spring blocks**; rear spring parameters are unchanged.
The default `PreserveSpringPreload=0` reproduces the original fixed-rest-
length sweep, including its initial preload change. This keeps the
previously recorded B1 and Full source semantics comparable.

Implementation is in `+fsd/multibodySignals.m`,
`fs_build_detailed.m`, and `+fsd/simulate.m`. The latter records the
effective natural lengths and front spring scale in each case's
configuration, so `fsd.chassisChecks` computes stored spring energy
using the **effective** natural length rather than the fixed base value.

The MathWorks Spring and Damper Force block measures signed force at
`fm` (positive for repulsion). At arbitrary measured spring
length `L` and signed rate `Ldot`, the intended constitutive law is

```text
fm_expected = k_effective*(L0_effective - L) - c*Ldot
```

Official reference:
https://www.mathworks.com/help/sm/ref/springanddamperforce.html

## Guarded dynamic experiment and acceptance

A new targeted suite `full-spring-causality` generates the Full vehicle
and runs the **same Bump scenario** at front scales 1.00, 0.75, 1.25,
each with `PreserveSpringPreload=1`.

The independent postprocessor `fsd.checkSpringCausality` checks:

1. Each Full run's config confirms the requested scale and compensated
   natural length; nominal front spring axial preload is invariant
   within 1e-6 N.
2. The **measured physical spring force sensor** matches the independently
   reconstructed spring+damper constitutive law, within 2 N or 0.5% of
   the maximum calculated force (whichever larger).
3. During 1.45–2.80 s of the road-bump transient, front spring force
   differs between soft/hard by an RMS of more than 1 N.
4. The observed physical chassis **heave, roll, or pitch** trajectory
   differs beyond 1e-5 (m or rad), proving a measurable dynamic pathway
   from this spring perturbation to native chassis motion.
5. Save aligned histories and machine-readable force-law, preload,
   chassis response tables; do not label the test PASS until each
   input run has passed the established initial and physical checks.

Use only a suitable, separately available licensed R2025b Windows host:

```powershell
python -B tools/gate_b.py --suite full-spring-causality --detach
# read returned case path, then:
python -B tools/gate_b.py --status "PATH_TO_CASE"
```

This suite is classified as a **Full** build by the existing watchdog:
minimum 6 GiB free at launch, 4 GiB job commit cap, host-reserve
monitoring, and no bypass of protection. Record guarded results on a suitable R2025b host.

The new check tests a causal change in the **compiled Full four-corner**
model when run, but it does not yet establish exact dynamic transfer
functions, wheel-force vs chassis mechanical power, damping parameter
identifiability, or correlation with team measurements. Those are
future acceptance gates after a successful Full compilation.

## Independent reproducibility and current status

```powershell
python -B tools/audit_full_spring_preload.py
python -B tools/test_audit_full_spring_preload.py -v
python -B tools/test_full_spring_source_contract.py -v
```

GitHub Actions runs these source/physics-oracle tests off-host. The
MATLAB dynamic experiment is prepared but **NOT RUN**. Keep this
independent PR in draft until MATLAB R2025b validation. The approved
the benchmark baseline is preserved.
