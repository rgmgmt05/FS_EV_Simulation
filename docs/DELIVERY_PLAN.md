# R2025b delivery acceptance

The deliverable is an extractable MATLAB project with generated vehicle
diagrams, source, provisional configuration and computed public examples.
Use the existing verified dynamics, event scorer, design studies and 3D app.
The [Formula Student workflow comparison](competition-design-study.md) and
[engineering acceptance gates](readiness-gates.md) remain applicable.

| Independent work | Observable acceptance |
| --- | --- |
| Competition runners | One entry point drives standing 75 m acceleration, four-loop skidpad, autocross and a two-lap endurance example. Independent scoring confirms timed completion or an explicit failure. |
| Product UI | Set a design parameter and profile, run each competition from the workbench, browse a constrained design study, inspect a saved comparison in 3D and use Simulation Data Inspector. |
| MATLAB Project and models | Open the supplied project by path. Resolve the generated reduced and native models and standard libraries. Rebuild the checked models and retain bounded Full simulation evidence. |
| Package and provenance | Create a ZIP from a source allowlist, generated model files and computed examples. Include a version and SHA-256 manifest, a quick start, product requirements and third-party notices. |
| Clean-folder acceptance | Extract the finished ZIP into a new path. With a fresh R2025b session, open the project, launch the workbench, exercise a live event and compare saved runs. Confirm artifact locations, paths and scores. |

The interactive sweep uses Lite by default. Keep native execution subject to
host admission and supervision. Use the hosted MathWorks Actions scopes for
expensive synthetic work when the Windows reserve is unavailable.
Publish only project-authored examples and admissible numerical summaries.
The optional imported JSAE route remains subject to the third-party notices.
Vehicle correlation is outside this delivery and retains the local
measurement-import and holdout workflow.
