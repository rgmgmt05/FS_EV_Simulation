# FS EV for MATLAB R2025b

Extract the delivery ZIP to a writable directory. In MATLAB R2025b Update 1,
set Current Folder to the extracted directory and run:

```matlab
fs_workbench
```

The supplied MATLAB Project also has an `fs_workbench` shortcut. Open the
`.prj` file from the project root or run `fs_design_project` to register the
project files and models from source.

1. Select an event and vehicle profile. Edit the listed design parameters
   in the units shown. Start with the Lite backend for interactive work.
2. Choose **Run event** to simulate and independently score the event.
   **Choose course** accepts matching timing JSON and route CSV for an
   external skidpad, autocross or endurance. The included configurations
   use authored example geometry and provisional vehicle data.
3. Select two recorded runs and choose **Compare in 3D**. Drag the time
   slider to compare vehicle response. **Open in SDI** imports both runs
   into Simulation Data Inspector.
4. Choose a design parameter, enter two or more
   comma-separated values in its shown units and choose **Run design study**.
   An optional energy cap excludes designs above the entered kJ value.
   Inspect the time and energy trade-off, then select two cases to replay.
5. **Load examples** opens the precomputed competition results, including
   a native Full 75 m run. The reduced Simulink diagram opens from the
   workbench or Project files. The computed study is in `examples/design-study`.

MATLAB alone supports Lite and the workbench. Python 3.11 or newer on PATH
is required for live event scoring and route preparation. The executable
is `python` on Windows and `python3` elsewhere. Simulink and Stateflow
support the generated reduced diagram. Full generation and simulation
also require Simscape, Simscape Driveline and Simscape Multibody. On
Windows, choose **Full** to queue one event in the guarded worker.
The worker requires about 6 GiB of free physical RAM on launch. Its
evidence folder is displayed while it runs. Closing the workbench leaves
the supervised job running. Use the
[guarded execution and hosted workflow](AUTONOMOUS_RUNBOOK.md) for native
validation suites. Saved replays can be reviewed without compiling the
native vehicle.

Per-run scores, replays and traces are saved under `results/session-workbench`.
See the [engineering acceptance](readiness-gates.md), the
[design study guide](competition-design-study.md) and the
[third-party notices](../THIRD_PARTY_NOTICES.md) for input provenance,
accuracy boundaries and conditions for using JSAE assets.
