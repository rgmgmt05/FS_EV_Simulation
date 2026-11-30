# Saved Bump comparison

Two synthetic Lite34 cases share the same initial conditions and 201 time
samples over 2 s. The setup changes the front spring rate from 39 to 46.8 N/mm.
Open both MAT files with fs_design_app. The paths, source identifiers and
experimental vehicle data are absent from the replay configuration.

```matlab
fs_design_app(fullfile("examples","bump",["replay-baseline.mat","replay-stiff.mat"]));
```
