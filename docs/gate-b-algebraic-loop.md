# Gate B smoke: Simulink / Simscape algebraic-loop correction

## Reproduction

In a prior synthetic R2025b test, the detailed Driveline model generated successfully and the 2 s smoke simulation stopped at algebraic-loop analysis.

Error: `Unable to solve algebraic loop ... one or more blocks in the loop
with a constant sample time are connected to constant sample time ports`.
The diagnostic lists `Drive_Commands`, `Native_Driveline/Solver`,
`State_Assembly`, `Motor_Inverter`, `Tires`, `Brakes` and other
direct-feedthrough computations.

### Cause

Physical rotational motion is measured in `Native_Driveline`, returned to
Simulink, and used to calculate the motor command and contact/brake torque.
Those commands are immediately applied to ideal torque sources in the same
Simscape network. The resulting direct-feedthrough **Simulink algebraic loop
contains a Simscape physical network**, a configuration MathWorks documents
as unsupported. The existing Simulink-PS input filtering did not remove
the compiler diagnostic in this generated model.

Reference: https://www.mathworks.com/help/simscape/ug/limitations.html

## Proposed source fix (not yet run in host MATLAB)

`fs_build_detailed.m` now inserts three *independent, scalar, strictly
proper* `simulink/Continuous/Transfer Fcn` blocks between
`Drive_Commands` and the physical torque sources:

```text
Native_Driveline/1  -- physical wheel and shaft speed --> vehicle equations
  -> Drive_Commands
    -> Demux (motor, RL contact+brake, RR contact+brake)
      -> Transfer Fcn (1 / (ShaftInputFilter*s + 1)) for EACH channel
        -> Mux -> Native_Driveline/1 -> 3 torque sources
```

Simulink `Transfer Fcn` has a **scalar input**, so a single vector-input
block would have been invalid. The implemented Demux / 3 filters / Mux
follows the documented interface.

Reference: https://www.mathworks.com/help/simulink/slref/transferfcn.html

The parameter `ShaftInputFilter` is 0.0002 s in the provisional native
coupling CSV and is positive-validated when the model is generated.
There is also converter-side input filtering at the three source ports.
Thus command actuation currently has **two provisional filter stages**.
They are part of the actual simulated dynamics and must be retained in
its interpretation and sensitivity tests. Do **not** hide this cost by
reporting ideal instantaneous torque transfer.

## Acceptance protocol

From the repository root in **ordinary Windows PowerShell**, after fetching
the fixed commit, run:

```powershell
python -B tools/gate_b.py --ref HEAD --suite smoke
```

1. The model generator must produce a valid `FS_EV_Detailed.slx`.
2. Simulink must compile without the preceding algebraic-loop error.
3. A 2 s acceleration must finish and produce finite physical measurements.
4. The independent `fsd.rotationalBalance` sensor-based torque/energy
   checks and `fsd.vehicleChecks` must pass.
5. The runner must emit a `PASS` marker and status evidence.
6. **Before any design-readiness claim**, perform a study at several actuator
   time constants with numerical refinement, and validate that the performance
   metrics are insensitive within specified engineering tolerances.
   Check filtered input torque against measured physical torque.

This commit is a source-level correction. Existing Gate A passes are
preserved and are not evidence that Gate B has passed.
