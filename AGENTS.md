# Public FS EV development

Use the public main branch as the development line. Read docs/AUTONOMOUS_RUNBOOK.md,
docs/readiness-gates.md and docs/EXECUTION_STATUS.md before changing a subsystem.

- Keep Lite34 as the lightweight design backend and preserve the native Full generator.
  The public single-motor RWD drivetrain and double-wishbone pushrod geometry are
  an illustrative benchmark. Use synthetic parameters in public fixtures.
- Test the closest portable workflow for each change. Compile and simulate structural
  changes on licensed MATLAB when the host admits the run. Record implemented,
  generated, compiled, simulated, independently verified and measured status separately.
- Use tools/gate_b_windows.py through tools/gate_b.py for guarded local MATLAB. Retain
  single-run admission, the 900 s limit, 4096 MiB process-tree commit limit and
  2048 MiB host reserve. Require about 6144 MiB free for Full. Under the reserve,
  use only static/offline work. Keep user processes outside the watchdog.
- Keep the M0–M4 plan, negative controls, convergence and mechanical/electrical
  balances. Score acceleration by 75 m elapsed time. Keep synthetic fixtures,
  simulator course timing, and actual event results individually labelled.
- Commit reproducible, synthetic examples and public-safe summaries. Keep real
  vehicle files, raw runner outputs containing local paths, and equipment/affiliation
  details outside this repository. Apply THIRD_PARTY_NOTICES.md to derived data.
- Use the installed R2025b products and Simulink Agentic Toolkit for model
  inspection, isolated diagnosis and GUI workflows. Check release and license
  availability. Compare standard features with existing behavior before replacement.
- Use official MATLAB Actions on standard GitHub-hosted runners for MATLAB
  verification and resource-heavy synthetic batches. Keep Octave and Python
  checks for independent portable evidence. Apply the local Windows resource
  limits and qualify hosted resource limits before Full runs.
