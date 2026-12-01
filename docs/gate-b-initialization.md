# Gate B Driveline initialization

This document tracks the initialization
warnings in the original passing Gate B1 run (historical evidence).
At 18 m/s and a 0.231 m tire radius, Braking starts with a target wheel and
carrier speed of 77.922 rad/s, gear output speed of 264.935 rad/s and rotor
speed of 410.649 rad/s. The original measured carrier and rotor speeds were
5.064 and 26.689 rad/s, respectively.

The two independent rear wheels and the motor rotor have high-priority
absolute speed targets. The carrier and both sun inertias use consistent
low-priority speed seeds. A locked initial LSD clutch sets equal sun speeds
and its friction law permits slip during the transient. Both compliant
shafts target zero initial twist. The open lossless reference retains the
carrier and one independent sun high-priority target.

Run the isolated host check in ordinary Windows PowerShell:

```powershell
python -B tools/gate_b.py --ref <commit> --suite initialization
python -B tools/gate_b.py --ref <commit> --suite driveline
```

The targeted suite logs the initial variables, configured priorities, warning
diagnostics, energy traces and actuator-lag sensitivity. It runs Braking at
2, 1 and 0.5 ms maximum steps and applies half and double the nominal lag to
both actuator filtering stages. The nominal series also measures coast.
Documented thresholds are engineering checks for the synthetic configuration.

In the [isolated seeded trial](https://github.com/rgmgmt05/FS_EV_Simulation/actions/runs/46575499834),
the measured startup speeds, shaft twists and rotor energy met the requested
values with no initialization warnings. `native-production-startup` verifies
the generator's same setup at rest and at the 18 m/s rolling start.
