# Full EV: four-corner tire/suspension/body coupling acceptance

**Scope:** Static review of the synthetic Full generator. Full compilation and coupled transients require a suitable R2025b host.

## 1. Actual generator feedback chain (static contract)

The source generator assembles these logical chains:

- Chassis 6-DOF and four rigid corner assemblies:
  `fsd.multibody` builds FL/FR/RL/RR suspension joints, pushrods, tie rods,
  rigid chassis, physical spring anchor and upright probes.
- Native world-frame motion packets:
  `Chassis_Probe` and four `Hub_Probe` bodies through
  `fsd.multibodySignals.motionPacket`.
- Vehicle observation and tire load:
  `State_Assembly=fsd.stateMultibody(Integrated_States, Native_Driveline,
  Chassis, Hubs, Parameters)`, then `Tires=fsd.nativeTires(...)`.
- Contact wrenches:
  `Tires/3 -> Body_Loads/1 -> Body_Load_Channels/1 -> per-body filter ->
  force/torque converters -> External Force and Torque` at the chassis
  and each of the four upright hub frames.
- Physical suspension:
  `Spring and Damper Force` connects the **chassis** spring anchors to
  each **rocker** damper probe using conserving Multibody frame connectors.
  Its force/length/rate sensors are observations, not duplicate force inputs.
- State ownership:
  chassis spatial pose and rate come from the physical motion packet;
  the reduced `Body_Dynamics/1` integrator is excluded in Full.
  The remaining Full numerical integrator handles front wheel spin and
  battery states; two rear wheel spins are native drivetrain physical states.

`tools/audit_full_coupling_contract.py` checks these exact generator
contracts, including ordered signal operands and 4-corner inventory.
`tools/test_audit_full_coupling_contract.py` has **ten** tests (a
nominal code contract plus nine mutation/invariance controls). It detects
misrouted `Tires/2` instead of wrench `Tires/3`, disconnected spring
and external-force ports, welded chassis, duplicate pose integration,
wrong front-brake sign, lost lift-off gating, and wrong chart input order.

**Limit:** Static source inspection proves the source includes a route and
detects changes to the specified statements. A compiled Simscape network,
constraint assembly, sign, and runtime power balance require separate real
MATLAB tests. The source contract fails closed if material source text is
reformatted or refactored and should be reviewed along with a generator edit.

## 2. Independent static reference load distribution

The generator assigns a total mass `m`, wheelbase distances `a,b`,
front and rear per-corner unsprung masses `muF,muR`, and tire vertical
stiffness `tireK`. Nominal **one-corner** support at level ground is:

```text
sprung = m - 2*(muF + muR)
Fz_FL = Fz_FR = muF*g + sprung*g*b/(2*(a+b))
Fz_RL = Fz_RR = muR*g + sprung*g*a/(2*(a+b))
initial penetration_i = Fz_i/tireK
```

This is the nominal lumped wheel-and-chassis force model used for source
initialization. Summed vertical support equals `m*g`. The horizontal
gravity moment of the four near-axle unsprung masses cancels the horizontal
contact moment from this distribution, leaving zero roll and pitch moment
about the nominal sprung CG. The actual Multibody corner mass centers are
distributed among wishbones/uprights/rockers, so exact real static equilibrium
and its initial pose must still be confirmed by the solver.

`tools/audit_full_static_loads.py` independently calculates reference
normals, penetrations, force and moment residuals using only
`config/parameters.csv`. Seven Python tests include local bump, lift-off,
vertical heave, yaw invariance and invalid-input controls.

```powershell
python -B tools/audit_full_coupling_contract.py
python -B tools/test_audit_full_coupling_contract.py -v
python -B tools/audit_full_static_loads.py
python -B tools/test_audit_full_static_loads.py -v
```

GitHub Actions can run all of these off the user's Windows machine.

## 3. Actual native contact/body function fixture (MATLAB, NOT RUN)

`tools/verify_full_contact_body_balance.m` calls the **actual**
`fsd.stateMultibody`, `fsd.nativeTires`, `fsd.bodyLoads` and
`fsd.nativeDriver`, with source-consistent mass partition and known hub
frames, and verifies **14** algebraic conditions:

- One nominal all-four-corner load and gravitational moment equilibrium
- Four separate hub lift-off tests, each clearing the matching physical
  contact force and leaving the other three contacts unchanged
- Four 2 mm single-wheel road-bump tests, each changing only that contact
  by the reference `tireK * bump`
- One 1 mm whole-vehicle heave test, reducing support by `4*tireK*heave`
- Three yaw rotations, preserving vertical force/moment balance and the
  chassis yaw observation
- One deliberately duplicated FL normal-force channel, independently
  detected as a 100 N force residual

Run only when a separate adequately provisioned licensed R2025b host is
available and the existing watchdog admission requirements are satisfied:

```powershell
python -B tools/gate_b.py --suite full-contact-body-balance --detach
```

The MATLAB fixture emits `full-contact-body-balance.csv`.
The actual suspension Multibody constraints, physical spring forces,
initial solver convergence, tire load transfer during acceleration or
braking, and Full transient energy/power conservation remain future
acceptance gates, with the original `b2-native-assembly`,
`b2-geometry`, `b2-full-compile` and `full-smoke` suite ladder.

**Status:** Python CI tests verify the independent reference and source
contracts. All MATLAB cases and Full coupled dynamics are **NOT RUN**.
Do not merge a physics change into `main` based on this audit alone.


## 4. Portable core-function runtime proof on GitHub (GNU Octave)

`tools/test_full_core_octave.m` **executes the checked-in native Full
function bodies** in GNU Octave: `fsd.stateMultibody`,
`fsd.nativeTires`, `fsd.bodyLoads`, `fsd.frontSpin`, and
`fsd.contactPower`, plus the real `kernels/tires.m` function.
The test reads `config/parameters.csv` rather than hardcoding the
provisional physical parameter values. Three tire variants and
independent frame/body perturbations cover the following **37 individual
test scenarios**:

- 3 nominal four-wheel static supports, matching sprung + unsprung
  allocation and independent body force balance
- 12 single-wheel lift-off cases, asserting remaining corners unaffected
- 12 independent 2-mm single-wheel road bump load cases
- 3 pure rolling, acceleration/braking slip sign and front-spin cases
- 3 contact-patch work identities with intentional duplicate moment
  negative controls
- 3 rigid yaw-coordinate rotations preserving measured local tire
  signals and world force/moment covariance
- 1 four-wheel brake/shaft/contact moment cancellation test

GitHub Actions installs GNU Octave on an isolated Ubuntu runner and
executes this test in addition to the 17 Python source/reference tests.
Reproduce without Simulink on a computer with Octave:

```sh
octave --no-gui --quiet --eval "addpath('tools'); test_full_core_octave"
```

**Meaning of a green Octave test:** actual portable function-level
calculations execute and obey tested conservation/sign contracts.
**Remaining runtime gate:** GNU Octave does not compile the Simscape
Multibody physical network, simulate Simulink blocks, validate MATLAB
R2025b mask semantics or show Full dynamic chassis/suspension response.
Those still require a compatible, licensed MATLAB runtime.
