# Synthetic regression inputs

- knc.csv contains the nominal front/rear suspension sweep of the illustrative
  hardpoints in config/hardpoints.csv. The portable Octave path uses this fixed
  sweep. MATLAB can build a fresh K&C table from the source configuration.
- b1-initial-states.csv contains initial states of a synthetic native drivetrain
  benchmark. The expected failure of the absolute initial-speed audit is a
  regression control. The data describe a model run and do not come from a car.
- The sibling reference-interpolation folder contains the project's former
  MATLAB interpolation implementations used by the current-source parity test.
