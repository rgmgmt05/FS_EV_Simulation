# MathWorks Formula Student reference audit — M1 prerequisite

Audit date: 2026-11-30 JST. This is a source-level audit, not a new simulation or a measured vehicle specification.

- Upstream: MathWorks Formula Student Vehicle with Simscape v4.12, [6bcec382](https://github.com/simscape/Formula-Student-Vehicle-Simscape/tree/6bcec3828e49102f21841b3239bfaf3632dfec8d) (2026-07-05). The relevant preset is **Vehicle_data_dwpushrod.m**, not a generic passenger car.
- Benchmark topology: one motor, RWD, reduction gear + chain, mechanical LSD, front/rear independent double wishbone with pushrods. Preserve switchable variants for unconfirmed component laws. Upstream four-motor topology is a reference only; do not copy it.
- Precedence: team measured/confirmed data > compatible upstream reference (with units and physical definitions verified) > independently justified component data > explicitly provisional fixture. Preserve the current synthetic profile for regression, and keep any reference-derived configuration separate until validation passes.

## Sources inspected at pinned revisions

U1 [pushrod vehicle data](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/Scripts_Data/Data_Vehicle/Vehicle_data_dwpushrod.m) (actual text, not just README).
U2 [generic tire TIR](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/Libraries/Vehicle/Tire/Data_TIR/fsae190_50R10.tir).
U3 [skidpad trajectory generator](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/Libraries/Event/Scene/Skidpad/sm_car_trajectory_skidpad.m) and [maneuver](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/Libraries/Event/Maneuver_data_skidpad.m).
U4 [WOT/braking input](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/Libraries/Event/Maneuver_data_wot_braking.m) and [initialization](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/Libraries/Event/Init_data_wot_braking.m).
U5 [repository tree](https://github.com/simscape/Formula-Student-Vehicle-Simscape/tree/6bcec3828e49102f21841b3239bfaf3632dfec8d) and [README](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/README.md).
U6 [license](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/LICENSE.md): the software and derivatives are restricted to use in conjunction with MathWorks products/services; retain notices on redistribution. Do not vendor or port upstream code/data to Octave or GitHub CI without resolving applicability/permission. Keep original independent implementation and use references for engineering comparison. This audit reports selected factual observations only.

Local: [parameters](../config/parameters.csv), [hardpoints](../config/hardpoints.csv), [scenarios](../config/scenarios.csv), [parameter rationale](../config/README.md), [body](../kernels/body.m), [suspension](../kernels/suspension.m), [event scoring](event-trace-scoring.md), [Lite](lite-vehicle.md), [existing references](references.md).

## User clarification: prioritize the reference engineering workflow and UI

Provisional values are acceptable. The user's primary concern is fidelity to the original template's **design philosophy, user interface, modular architecture, and engineering workflow**, apart from explicitly specified vehicle topology. The parameter crosswalk above is informative, not a prerequisite to all further work. Do not block UI/workflow development on final vehicle numbers.

Source-inspected upstream design (same pinned revision):
- [startup](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/Scripts_Data/startup_sm_car.m): project startup loads separate Vehicle, Init, Maneuver, Driver, Scene, Control, Camera and visualization data; opens overview and model.
- [vehicle configuration](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/Scripts_Data/Configure_Event/sm_car_config_vehicle.m) and [variants](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/Scripts_Data/Configure_Event/sm_car_config_variants.m): mask-driven variant selection throughout hierarchy, with compatible controller/solver configuration.
- [maneuver configuration](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/Scripts_Data/Configure_Event/sm_car_config_maneuver.m): event selects compatible initial state, driver, road, checks and termination, not merely a time duration.
- [3D results plotter](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/Scripts_Data/Plots/3DPlotter/Code/sm_car_plot3d_overview.m): workspace/file replay, scene and body selection, tire force arrows, path, time slider, animation, GIF and equivalent command-line operation.

Before the design app was implemented, fs_build.m builds visible subsystem blocks, but embeds each kernel in a MATLAB Function and uses numeric Cfg selectors instead of named masked Variant Subsystems. fs_select.m is a command-driven model workspace setter. fs_plot.m exports offscreen static PNG summaries and K&C plots. fs_lite_run/project are separate command/batch entry points. No project/app or equivalent 3D playback found in the inspected source tree. Existing reduced SLX and K&C/driveline rigs remain valuable. No live MATLAB UI inspection was possible.

Priority acceptance (independent implementation; do not vendor upstream restricted source into Octave):
1. A single MATLAB Project/launcher and model overview: select vehicle configuration, event and fidelity, inspect parameters/units/provisional status, Run, view results; no mandatory manual CSV editing or shell commands for normal use. Keep programmatic API for batch regression.
2. Modular hierarchy Driver / Controller / Vehicle / Road / Checks / Results, Vehicle subdivided into chassis, steering, suspension, tire, brakes, RWD powertrain, battery/thermal. Shared named interfaces and result schema across Lite, reduced SLX and native Full; choose backend explicitly with transparent capability labels. No separate physics copies for UI.
3. Named independently selectable component variants using masks/Variant Subsystems where appropriate; preserve five existing choices and validated kernels; distinguish topology, dataset, fidelity, and scenario. Configuration validation and readable dependency/solver selection.
4. Maneuver presets bind road/route, driver, initial states, checks, stop criteria, and metrics; existing synthetic cases remain available and labeled. Support real closed-loop courses as distinct events.
5. Common replay viewer for saved results without rerunning physics: 3D pose and four-wheel motion, tire force vectors, path, time slider, camera, synchronized plots and compare runs. Start from simple geometrically consistent shapes, not expensive native assembly. Preserve dedicated K&C/drive bench inspection.
6. Verify with real R2025b UI acceptance once host available: open project, switch each compatible variant and event, edit provisional parameters without modifying kernels, run lightweight backend, replay saved data, compare two configurations, reproduce same run by API. Headless CI and static checks complement but cannot certify graphical operation.

This clarification supersedes the earlier suggested priority of replacing provisional parameters before running the remaining cases. Existing numerical regression can continue independently. No runtime behavior changed by this audit amendment.

## Quantitative crosswalk

Reference values are sample values, not team truth. Source-level candidate status only; no parameter replacements in this commit.

| Quantity | Current candidate | Upstream pushrod preset / source field | Disposition |
|---|---|---|---|
| Wheelbase | 1.570 m | 1.530 m (U1 Body.sAxle2 relative to sAxle1) | Reference candidate, recompute both CG offsets jointly |
| Front/rear track | 1.220/1.190 m | nominal wheel center separation 1.238/1.150 m (U1 SuspA1/A2 Linkage.Upright.sWheelCentre y times 2) | Reference candidate; verify mirrored coordinates and loaded toe |
| CG longitudinal distances front/rear | 0.84/0.73 m | body CG 0.800/0.730 m from axle datums | Recompute effective sprung/vehicle CG after RWD mass changes |
| CG height | 0.290 m | Body.sCG z 0.289 m | Check datum and static loaded ride height first |
| Mass | total 275 kg, inferred sprung 241 kg | Body.m 165 kg | NOT equivalent: upstream has separate links, wheels, steering, etc.; build mass ledger |
| Body inertia | 42/105/115 kg m² | Body.J 43/192/206 kg m² | Compare same body and CG, account for separately represented parts and existing unsprung yaw correction |
| Spring rate front/rear | 39/43 N/mm | 43.780/30.650 N/mm (Chassis.Spring.Axle1/2.K) | Compare spring-side, recompute motion ratio from geometry |
| Damper front/rear | 2400/2600 N s/m | 5000/5000 N s/m (Chassis.Damper.Axle1/2.Damping.d) | Reference candidate after force/velocity and motion ratio checks |
| Spring preload | computed static force | xPreload 10 mm, fPreload 0 in preset | Compare initialization convention, not literal substitution |
| Travel/endstop | 46/50 mm, stop 90 kN/m | front Linkage.Endstop limits +42/-38 mm; damper endstop stiffness 1000 kN/m | Different coordinate definitions possible; map and test before adoption |
| ARB | 3400/2800 N/m equivalent | linkage/droplink and torsional parameters | Derive equivalent wheel rate via geometry, never equate angular and translational stiffness |
| Tire free radius | 0.231 m | 0.23323 m (U2 and U1 wheel center z) | Verify free vs loaded vs rolling radius |
| Tire vertical stiffness/damping | 140000 N/m, 370 N s/m | 306652 N/m, 300 N s/m (U2) | Generic example; do not treat as measured or transfer blindly |
| Tire nominal load | 650 N | 6000 N (U2) | Incompatible load scale without recalibration |
| Tire force law | linear/nonlinear/table variants | MFMbody/Magic Formula 6.2 example | Check active block/parameter mapping and force curves at FS load; preserve alternatives |
| Drag area | 1.03 m² | 1.20 m² (CD=1, ARef=1.2) | Reference candidate, same sign and area convention |
| Downforce area | 2.00 m² | 3.00 m² (CL=-2.5, ARef=1.2) | Reference candidate; verify sign, aero moment and center of pressure |
| Air density | 1.20 kg/m³ | 1.225 kg/m³ | Environmental reference, configurable |
| Aero center/split | front 0.45 | sPressureCentre [-0.8,0,0.6] m in body datum | Compute moments with transformed coordinates; not a direct split |
| Brakes | max 740 Nm, front 0.57 | front/rear disc mean radii 0.15/0.10 m, caliper pressure limits 85/57 (verify units), disc friction parameters | Derive pedal-to-torque from actual block and hydraulic definition; verify static/dynamic friction |
| Motor, gear, chain, LSD | user topology, synthetic parameters | four separately driven wheels | Do not inherit torque maps or gear ratios as team defaults; select compatible single-motor datasheet and LSD variants |
| Battery | 350 V nominal, 21 Ah, SOC 0.82 | converter 650 V reference, battery capacity table 230 Ah, SOC initial 0.8 | Do not equate DC-link reference and battery nominal voltage; independently size RWD pack, retain configurable SOC/thermal maps |

U2 explicitly describes the example tire coefficients as generic, with dimensions adjusted for example tire size. Its nominal load and mass/inertia fields are not evidence of a real FS tire. Do not copy them as realistic values.

## Suspension geometry and interface audit

U1 actually has both axles of DoubleWishbonePushrod with lower/upper arm inboard front/rear and outboard points, upright center, track rod, pushrod, bellcrank pivot, shock endpoints, ARB linkage. Local 14 points/axle are independently created. Example front hub local coordinates (0,0.610,0) vs upstream wheel center (0,0.619,0.23323); rear (0,0.595,0) vs (0,0.575,0.23323). This exposes a z datum difference; direct coordinate copy would be wrong. Map point semantics (including shock moving/fixed endpoint and rocker axis), axle and wheel center datums, mirror left/right, maintain rear toe-link/nonsteer, and verify pushrod length, static assembly branch, clearance, motion ratio, camber/toe and wheel travel across sweep. Use upstream quarter-car rig and suspension metrics as reference procedure in MATLAB; source tree contains testrigs and metric extraction but SLX internals were not inspected here.

## Driver / maneuver / event audit

- U4 WOT/braking preset starts at 1 m/s, accelerator ramp 1–1.2 s, accelerator release 10–10.2 s, brake ramp 11–11.2 s to 0.7. Its accelerator request is 0.0875, which is not the local full throttle request and requires powertrain/control mapping. Local acceleration starts at rest and separate braking starts at 18 m/s. Keep local regression scenarios; add a separately named matched reference benchmark after verifying driver interface.
- U3 skidpad generator uses radius 9.125 m, four circles (two in each direction), a 6 m/s circle speed, approach and exit. Local 21 s steering benchmark at target 8.3 m/s is not a completed four-lap course. Existing rule-based radius agrees. Verify full closed-loop path and ordered gate completion; use actual configured source trajectory and stop logic in the MATLAB reference comparison where permitted.
- U5 tree contains Hockenheim centerline workbook, normal/filtered CRG scene and trajectory MAT data, Mallory Park obstacle scene and trajectories, four-post K&C maneuver, quarter-car rigs and plotting/logging scripts. Binary workbook/MAT/SLX content was not inspected or executed; Hockenheim is a reference circuit, not the official current Japanese event course. Local autocross/endurance 12x5 m rectangular fixtures remain scoring unit tests, not vehicle acceptance routes.
- Local split-mu/bump and 75 m launch are useful additional tests. Maintain them and match units, initial state, inputs and metrics for upstream comparisons. Do not overwrite competition-specific rules with unrelated reference circuit settings.
- Compare plots of wheel speeds, body states, tire forces and torque, power and maneuver tracking, with explicit sign/unit checks. Local independent event scoring can remain and must pass measured gate/vehicle-envelope criteria before competition claims.

## Required next development gates (before claiming a reference-based vehicle)

1. Freeze source refs and licensing boundaries. Make a per-field provenance manifest (source field, source unit, destination semantics, transform, acceptance and uncertainty). Keep user-confirmed topology and current synthetic regression unchanged.
2. For compatible unconfirmed geometry and component data, create an opt-in reference configuration in MATLAB after license review. Do not import the four-motor mass budget, tire coefficients or pack wholesale. Create component mass/inertia ledger and consistent coordinate and unit transformations; check source defaults vs active variants.
3. Run static load balance and front/rear K&C sweeps, compare ride/wheel rates, camber/toe, motion ratio, travel, rack and antiroll behavior. Validate mapped brake and tire curves independently before dynamic runs.
4. Use matched driver and initial conditions; verify full skidpad trajectory and genuine closed-loop course, then compare state/force/power traces and convergence. Separate reference benchmark, rule-based competition runs and synthetic CI fixtures.
5. On Lite, run 8 x 3 profiles and independent power/force balance only after recording which dataset is tested; MATLAB source reference runtime and native Full comparison remain separate gates. No laptop memory guard changes.
6. Require no untraceable default promoted as reference or actual vehicle, and no regression silently renamed a completed competition event. Any unavailable value stays provisional with reason and compatible variants.

This audit does not change parameters, executable code, topology, CI workflow, or protected main. It is a source inspection and roadmap; numerical equivalence and actual license applicability of a derived Octave profile remain unresolved.
