# Third-party material

## JSAE course adapter

The ASE importer uses JSAE's [FSAEJ-simulator v2.1.0](https://github.com/JSAE-ARCHIVES/FSAEJ-simulator/releases/tag/v2.1.0).
The official release declares [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).
Credit JSAE and retain the developer/contributor credits and notices from the
[upstream README](https://github.com/JSAE-ARCHIVES/FSAEJ-simulator#備考--notes-).
The adapter verifies the release SHA-256, projects the AI driving line and timing
markers to metres in the solver frame, and writes local route and gate data. Raw
MOD files, converted routes, gate coordinates, and course replays are excluded
from the repository. The ASE CI job publishes only numerical summaries and hashes.
If sharing a converted route, include the source version, credits, transformation
and applicable CC BY-NC-SA 4.0 terms with the file. Commercial use of the data requires
separate permission. The synthetic skidpad and Bump fixtures have independent provenance.

## MathWorks sample and tools

The linked [MathWorks Formula Student sample](https://github.com/simscape/Formula-Student-Vehicle-Simscape/tree/6bcec3828e49102f21841b3239bfaf3632dfec8d)
informed workflow and model design. Its [license](https://github.com/simscape/Formula-Student-Vehicle-Simscape/blob/6bcec3828e49102f21841b3239bfaf3632dfec8d/LICENSE.md)
limits use of its software and derivatives to use with MathWorks products or
services and requires retention of notices when redistributed. The Octave fixtures
and kernels here are project-authored synthetic examples. Installation of MATLAB
and the Simscape products is separate, according to MathWorks licensing.

GitHub Actions, GNU Octave, Python, NumPy, SciPy and Matplotlib are referenced
dependencies. Their implementations are obtained from their own distributions
and are subject to their respective terms.
