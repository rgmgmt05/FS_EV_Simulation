# Team vehicle data intake

The validator accepts a local manifest with SHA-256 references to each CSV
and each original source. Keep team measurements in an approved data
directory. The sample manifest lists placeholders and contains no vehicle
measurements. [Manifest format](../config/team-data/manifest.example.json)

`python -B tools/validate_team_data.py <manifest.json>` checks the dataset
without MATLAB. `--write-parameters <new-file.csv>` exclusively creates a
candidate scalar configuration. A candidate preserves the model's parameter
order and units, and records the dataset and source ID on each changed row.
The original measurement and scalar uncertainty remain in the checked source
table. Partial datasets are accepted for inspection. Models continue to load
the existing representative profiles unless a subsequent reviewed run selects
a candidate.

Every table must include `source_id`, referencing an artifact in `sources`.
Use `measurement`, `manufacturer`, or `engineering-estimate` as the source
kind. Record the acquisition or publication details in `reference`. Both
source artifacts and table files must be inside the manifest directory.
The validator checks SHA-256, headers, finite numbers, key uniqueness where
applicable, units against the live scalar configuration, and basic ranges
including positive inertia and valid SOC and efficiency.

| Table | Columns in addition to source_id |
| --- | --- |
| parameters | name, value, unit, uncertainty |
| hardpoints | axle, point, x_m, y_m, z_m, uncertainty_m |
| damper | corner, speed_mps, force_n, temperature_c |
| tire | load_n, slip_ratio, slip_angle_rad, camber_rad, pressure_pa, fx_n, fy_n, mz_nm |
| motor_inverter | speed_radps, shaft_torque_nm, dc_voltage_v, dc_power_w, efficiency |
| battery | test_id, time_s, soc, temperature_c, current_a, voltage_v |
| lsd | slip_radps, input_torque_nm, bias_torque_nm |
| gear_chain | stage, speed_radps, torque_nm, input_power_w, output_power_w |
| aero | speed_mps, front_ride_height_m, rear_ride_height_m, drag_n, downforce_n |
| runs | run_id, role, time_s, x_m, y_m, u_mps, yaw_rate_radps, roll_rad, wheel_fl_radps, wheel_fr_radps, wheel_rl_radps, wheel_rr_radps, soc, pack_power_w |

Hardpoints follow the existing left-corner chassis coordinate conventions,
in metres. That generator mirrors the geometry, so separate left/right
asymmetry is a later model extension. Preserve signed force, slip, shaft
torque and current readings. SOC and efficiencies are fractions.
`runs` uses `calibration` or `holdout`; a run ID keeps one role and one
measured source, with strictly increasing time. Review physical test
independence and sensor calibration before using any holdout data.

With team data, first select representative calibration runs for each
parameter group. Fit the identified parameters within measurement uncertainty,
record residuals and preserve the held-out runs for independent comparisons.
Export candidate fits separately, then compare dynamic histories and load
cases in guarded MATLAB.

## Frozen-candidate holdout

Use `fs_holdout_trace(r,"prediction.csv")` on the guarded vehicle result,
then run `python -B tools/compare_holdout.py manifest.json RUN_ID prediction.csv acceptance.json`.
The run must have the `holdout` role with measurement provenance. The prediction
and measurement must use the same test-clock origin, initial conditions, command
history and coordinate frame. See the vehicle axes and pack-power signs in
[architecture.md](architecture.md). The comparator takes the time-weighted RMS
and peak of signed residuals over the full observed time window, with linear
interpolation between each trace's original timestamps. It rejects timeline gaps
above the criterion and predictions that leave part of the observed run uncovered.

Freeze the acceptance file before scoring the held-out measurements. Supply
`max_sample_gap_s` in seconds and a `channels` object. Each channel from the
`runs` table except `time_s` has a `max_rmse` and `max_abs` in its SI units.
Derive those limits from the sensor accuracy and the intended design decision.
Save the JSON report and the simulation's revision, parameter and input
command hashes alongside it. Verify physical dataset independence outside
the comparator. Its PASS applies to the supplied run, criteria and prediction.

Map fitting, parameter identifiability and vehicle correlation remain pending
authentic data and guarded runtime verification. Eight software fixtures pass
with generated test artifacts. The
[R2025b reduced vehicle regression](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46629590556/job/142580289297)
also exports a prediction from a compiled 75 m simulation, reads it back
and compares its SI columns and values with the logged history.
Fixture results (historical evidence)
