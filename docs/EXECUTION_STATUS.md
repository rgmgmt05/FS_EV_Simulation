# Execution status

The R2025b delivery passed [clean Linux acceptance](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46752704517)
and [clean Windows acceptance](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46755112596).
Both opened the extracted MATLAB project, ran the delivered reduced model,
exercised the Workbench, and checked the replay and design-study workflow.
The Windows Job Object supervised a live native Full acceleration run from
the extracted archive. The independent scorer reported 5.069673 s to 75 m
for the provisional reference vehicle. The same guard also passed the
[R2025b startup and timeout checks](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46753487903).
Windows requires approximately 6 GiB available RAM at Full launch. The
developer host verified the Git-free worker snapshot in preparation mode.

The verified `FS-EV-R2025b.zip` was built from `319cf72`. Its SHA-256 is
`35e0a9f55d02d05b23faf55c6d05e84b842c2b139a0d8a3785dbe175fddb9359`.
Verification includes the manifest hashes and the five packaged scored
event examples. The delivery branch also passed the
[MATLAB regression](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46755128524)
and [integrated offline regression](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46755128485)
at `3c05dd8`. The working vehicle specification remains provisional.

The [delivery plan](DELIVERY_PLAN.md) tracks product acceptance separately
from the underlying physics suites. The initial
[workbench UI acceptance](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46746631923)
exercised all four live competition actions with a changed chain ratio,
displayed a two-case design study, opened the replay and imported both
runs into Simulation Data Inspector. The
[model generation run](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46746133064)
generated the reduced, native Driveline and native Full diagrams and
ran the reduced and guarded Full vehicle.

The [clean-package run](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46750448970)
verified all eight project checks, the three supplied diagrams, live
reduced and Lite runs, the packaged Full replay, a design study and SDI.
The manifest also passed the Git-free Windows worker preparation.
The [Windows child diagnostic](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46751741665)
advanced from a file-system startup error to a license-file error with
isolated preferences and temporary files and an explicit startup folder.
The Full workbench worker uses that startup configuration. The automatic
license on the hosted Windows MATLAB action did not extend to its
direct child. The final clean Windows acceptance launches the licensed
MathWorks Action inside the same watchdog.
The [licensed Windows watchdog run](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46753487903)
placed the MathWorks Action and actual R2025b in the Windows Job Object.
The normal command exited and the deliberate timeout terminated the
process tree. The [Windows clean extract](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46752204770)
opened the supplied project, ran the packaged reduced diagram and a
live event, loaded the Full replay beside a Lite run, and opened SDI
and the design-study browser.

The public main [MATLAB regression](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46631808703)
and [integrated portable regression](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46631808845)
passed at `4e44e67`. The
[competition design study](competition-design-study.md) adds finite design
screening with the independent scorer, a MATLAB study browser linked to
the 3D replay app, and an isolated Full finalist job. Runtime evidence is
tracked by the `design-study` scope.

The [Lite study and MATLAB UI job](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46639301516/job/142613974944)
completed all four synthetic autocross designs and opened two chosen
replays. The partial-run negative control remained ineligible. At the
nominal front spring rate of 39,000 N/m, chain ratio 3.74 scored 15.891 s
and 15.808 kJ, while ratio 3.40 scored 15.920 s and 15.771 kJ.
Raising the front spring rate to 46,800 N/m shifted the scored time by
about 0.3 ms on this fixture. The [independent sensitivity and 75 m job](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46639738279)
completed both ratios at 90% and 110% of the autocross speed reference.
The 3.74 configuration gained 26.1 and 31.7 ms respectively. Standing
75 m times were 5.231 s at 193.582 kJ for 3.40 and 5.078 s at
198.245 kJ for 3.74. These results apply to the provisional inputs and
the tested speed references.

The [guarded Full finalist](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46639301516/job/142616788880)
repeated the selected 3.74 ratio and 39,000 N/m front spring. Both Lite
and Full completed the same course with zero cone contacts and zero
wheel envelope departures. Full scored 15.845 s and 17.128 kJ for that
design, compared with 15.891 s and 15.808 kJ in Lite. The
[paired results](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46639301516/artifacts/15484822645)
include the two trajectories and original independent scores.

The [matched Detailed endurance jobs](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46640809274)
completed two laps of the pinned JSAE ASE simulator route for both ratios.
The 3.40 case used 339.749 kJ in 337.461 s, and the 3.74 case used
343.411 kJ in 336.929 s. Both passed the configured electrical and thermal
limits. The course timing input hash matched between the two runs.
The artifacts contain numerical summaries and hashes.

The [Fast Restart diagnostic](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46641527842)
showed that R2025b rejects setting the fixed solver step through the
second `SimulationInput` while compiled for restart. The follow-up sets
one common stable step in the model configuration before compiling the
batch and varies only the parameter vector.
The [corrected R2025b Fast Restart job](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46683217113)
ran two reduced cases at a common 0.125 ms step. All logged state,
battery and driver samples matched the ordinary runs exactly, and changing
the ratio changed the vehicle history. The ordinary sequence took 21.81 s
and the following Fast Restart sequence took 4.77 s on the same runner.
This order includes the initial compilation in the ordinary sequence.

The first [sampled course driver job](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46624468495)
failed to compile both diagrams because Simulink could not infer signal
dimensions through the controller feedback loop. The candidate now declares
the controller port sizes and aligns sampled commands to the plant log using
zero-order hold. The [reduced Simulink replay](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46626108237/job/142568177882)
completed the synthetic route in 15.920 s with zero wheel envelope departures.
The [Full job at the same revision](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46626108237/job/142568177197)
advanced through dimension propagation and identified algebraic feedback
through the Simscape sensors. The candidate adds a 20 ms sensor delay in
Full and initializes it from the configured course starting pose. The
[existing Lite replay check](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46626105123)
passed after the visualization changes.

The [sampled course verification at `a6cff9d`](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46627020701)
completed the 33 s horizon for both generated diagrams. The scorer used
the four simulated Multibody hub positions for Full and planar wheel
centers for reduced Simulink. Both passed all five timing gates with zero
cone contacts and zero wheel envelope departures.

| Detailed backend | Scored time (s) | Net terminal energy (kJ) |
| --- | ---: | ---: |
| Reduced Simulink | 15.920 | 15.771 |
| Full Simscape Multibody and Driveline | 15.882 | 17.144 |

The guarded Full job recorded 3063 MiB peak new cgroup charge and no
out-of-memory events. Both artifacts record the R2025b Update 1 solver
settings and the exact input and generated model hashes. The reduced
maneuver and integrated regression checks also passed at this revision.
The [paired replay artifact](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46627020701/artifacts/15477147676)
records the synchronized 8 s view, the two trajectories and the trade-off
plot. The test compared the Full force vectors with the original logged
native channel at the displayed time.
The [compact replay verification](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46629267009)
kept the full scoring CSV and used original solver samples near the 10 ms
display grid. The native hub, chassis and force channels matched the full
history at every stored replay timestamp, and independent scoring again
completed all gates without departures. The Full CI archive dropped from
225.5 MB to 20.1 MB.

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

The [guarded acceptance suite](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46577037621)
ran `fs_project()` with all 81 current test groups passing, followed by the
native Driveline bench and the front and rear Multibody K&C rigs. All three
families completed in one clean R2025b job.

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

The [front and rear axle jobs](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46541452957)
assembled both left and right corners. The [four-corner job](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46542326253)
assembled them on one chassis. In the axle tests, the maximum stroke difference
from Lite K&C was 0.56 micrometers. The four-corner job charged at most 402 MiB
to its cgroup and recorded no out-of-memory events.

The first hosted native driveline build exposed a missing embedded lookup
function in generated MATLAB Function code. Both builders now use the same
source composition. The [corrected native driveline smoke](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46543549405)
compiled and ran 2 s of acceleration. The peak rotational energy residual
was 0.0097 J.

The [bounded Full diagram job](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46544112836)
generated the integrated Multibody and Driveline model and completed the
Simulink diagram update in 27.4 s after generation. Peak new cgroup charge
was 2067 MiB, with zero out-of-memory events. The coupled transient is
tracked separately. The [first Full smoke job](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46544843240)
simulated 3 s of static settling and 2 s of acceleration. Both passed the
native force and energy checks. The subsequent K&C check failed when it
looked for the rack block name in the generated joint IDs. It now selects
the rack and suspension hinge IDs by their block paths.
The [corrected Full smoke](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46572905939)
passed both transients and all 212 points of the four-corner K&C sweep.
The maximum Lite K&C differences were 1.92e-9 rad camber, 1.14e-8 rad toe
and 2.34e-10 m damper stroke over ±65 mm of imposed hub travel. Peak new
cgroup charge was 2405 MiB.

The [Full refinement run](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46573757791)
completed the three braking histories but failed initial-state acceptance.
Simscape relaxed the native driveline targets during initialization.
The body and four road wheels started at the requested speed, while the
upstream rotor started at 13.34 rad/s instead of 410.65 rad/s. Do not use
these braking traces for convergence or design comparisons. The isolated
`native-startup` fixture checks rotor-target and unlocked-sun alternatives
with zero external commanded torque.
In the [isolated startup runs](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46574582083),
the rest case passed. The locked rotor target and unlocked left sun target
both failed to reach the required rotor speed at a moving start. The next
isolated diagnostics test consistent low-priority seed values, removal of
chain drag and the open lossless reference. Acceptance still checks the
actual velocities, shaft twist, rotor energy and solver warnings. The
[seeded locked-clutch trial](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46575499834)
matched all 18 m/s startup targets without warnings. The production model
now uses the high-priority rotor target with consistent low-priority
carrier and sun seeds, delivered through SimulationInput for each case.
[Production startup](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46576373163)
passed at rest and at 18 m/s. The
[repeated Full refinement](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46576373481)
passed three maximum step sizes for Braking, StepSteer and SplitMu, and the
separate contact loss and recovery test passed.
The [Full causality jobs](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46576372830)
passed individual road steps at all four corners, both LSD preload cases,
the zero-motor and disconnected-load controls, and the preload-matched
front spring sweep. The soft and stiff cases differed by 38.85 N RMS front
spring force and 0.609 mm RMS body heave in the post-bump window.

The [first instrumented Full 75 m run](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46575080652)
crossed 75 m in 5.207 s. The 8 s history failed the travel gate because both
rear hubs reached 70.08 mm of compression, beyond the validated ±65 mm.
The Full generator now maps the existing bump and droop settings to
compliant Multibody revolute-joint limits. The same motion guard still
applies to the follow-up test.
The [corrected Full 75 m benchmark](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46576372854)
passed the full 8 s physical checks, with peak hub compression 46.93 mm.
Full crossed 75 m in 5.207 s at 27.987 m/s and 194.140 kJ. Matched
Lite Detailed crossed in 5.231 s at 28.122 m/s and 193.582 kJ. The
independent scorer interpolated the crossing and integrated terminal power.
The [aggregate Full suite](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46577182221)
covers all eight named driver scenarios and matched Baseline histories
under the same resource cap.

The [three-profile Lite refinement](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46542844092)
passed StepSteer and SplitMu at three step sizes for each profile. Reported
histories include wheel speeds, LSD slip, SOC and terminal energy. Acceleration
derived from world position agreed with the logged tire and aerodynamic forces
within 0.15 m/s² RMS on each horizontal axis. The reversed-force check failed
the balance on every tested maneuver as intended.

The [course benchmark](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46542245431)
completed three synthetic autocross setups in R2025b. Nominal Baseline,
shorter final drive and Comparison recorded 15.921, 15.893 and 15.872 s,
respectively. All completed without a scored cone hit or an off-course
reference sample. Baseline completed two timed laps on the JSAE ASE simulator
route in 337.615 s using 274.341 kJ of net terminal energy. The synthetic
electrical and thermal limits passed. These times apply to the supplied speed
reference and provisional model inputs.
The [two-profile endurance run](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46543925927)
also completed two laps with the Detailed voltage and thermal model in
337.461 s, using 339.749 kJ and passing all configured limits. The
[autocross report](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46545394687)
verified each wheel envelope and recorded zero outside samples and cone
contacts for all three setups.
The [long ASE benchmark](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46573550333)
completed 20 timed laps. Nominal course distance was 20.45 km and the
integrated trajectory covered 20.21 km in 3374.944 s. Baseline used
2.717 MJ of net terminal energy and passed the configured limits with a
minimum SOC of 0.717. The detailed two-lap case provides the separate
voltage and thermal model check.

The [hosted R2025b design replay](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46535978841)
ran and saved two synthetic Bump setups, replayed both at 1.50 s, compared the
damper trace with the saved run and verified two reusable Data Inspector
imports. Its artifact contains a screenshot of the app.

| Scope | Public evidence and remaining gates |
| --- | --- |
| Lite34 solver, component profile selection and sampled route control | Implemented and simulated across eight scenarios and three profiles in MATLAB and Octave. |
| Table lookup optimization | Compared with the prior interpolation in a clean checkout. See the per-history errors and fixture timings above. |
| Design UI and replay | A/B setup editing, synchronized 3D replay, damper travel, SOC, terminal energy and Data Inspector import are implemented. The R2025b display fixture passed with the synthetic Bump runs. |
| Native Full | Compiled and simulated. Full passed static settling, four-corner K&C, 75 m, corner steps and contact recovery, spring and LSD causality and three solver-resolution studies. The aggregate eight-scenario suite has separate evidence. |
| Event assessment | 75 m and directed-gate skidpad passed prior public checks. A synthetic closed-loop autocross comparison and two timed ASE simulator endurance laps passed in R2025b. Surveyed wheel-envelope eligibility and the actual competition course and distance remain separate inputs. |
| Measurement validation | BLOCKED_DATA. Public examples use synthetic data. |

The public workflows use the clean checkout and local fixtures. Record new evidence
by public commit and distinguish results from prior synthetic prototype runs. Use
the [parallel work plan](AUTONOMOUS_RUNBOOK.md) and [acceptance gates](readiness-gates.md).
