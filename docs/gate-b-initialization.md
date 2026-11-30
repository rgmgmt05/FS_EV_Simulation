# Gate B Driveline initialization

This document tracks the initialization
warnings in the original passing Gate B1 run (historical evidence).
At 18 m/s and a 0.231 m tire radius, Braking starts with a target wheel and
carrier speed of 77.922 rad/s, gear output speed of 264.935 rad/s and rotor
speed of 410.649 rad/s. The original measured carrier and rotor speeds were
5.064 and 26.689 rad/s, respectively.

The two rear wheel speeds and the carrier speed are high-priority targets.
A locked initial LSD clutch sets zero differential speed at a symmetric start.
The clutch friction law can subsequently slip. The open lossless reference
uses one independent sun speed target. Both compliant shafts target zero
initial twist. The gear and chain determine the rotor and intermediate speeds
from the carrier. No redundant rotor or second sun target is imposed.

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

Status of the revised initialization and re-run of the B1 regression: **NOT RUN**.
