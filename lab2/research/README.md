# Lab 2 - UFACTORY Lite 6 golf swing

Esta é a versão completa de **investigação e desenvolvimento**. A versão
académica está separada na pasta irmã `entrega`; nenhuma está dentro da outra.
Leia [o mapa do código](docs/CODIGO.md) e [o guia das configurações](config/README.md).

Independent forward kinematics, six-axis trajectory design, MuJoCo validation
and guarded controller execution for the Robotics laboratory.

![Selected swing - MuJoCo simulation](approved/swing.gif)

[Laboratory guide in Portuguese](START_HERE.md) | [Report and evidence ZIP](report.zip) |
[Video](approved/swing.mp4) | [Verification](docs/VERIFICATION.md)

The selected swing lasts **11.85 s in simulation**. Its controller reference is
stretched to **25 s** and uses a fully preloaded blended queue. A matching
Studio trace and the physical trial are still pending. The empty stock gripper
passes a virtual ball; no club or impact is modelled.

| Selected simulation | Result |
| --- | ---: |
| Physics step | 2 ms |
| Maximum TCP tracking error | 0.253 mm |
| Minimum sampled nominal clearance | 8.180 mm |
| Forbidden contacts | 0 |

[Metrics](approved/simulation_metrics.json) and [hash manifest](approved/manifest.json)
identify the selected reference. These model results do not establish physical
accuracy or clearance.

## Install and run

Use CPython **3.12**. Abra a pasta `research` no PowerShell (ou execute `cd research` a partir de `lab2`):

```powershell
powershell -ExecutionPolicy Bypass -File .\setup_lab.ps1
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
.\lab.cmd
.\lab.cmd preview
.\lab.cmd check --tests
& $py .\scripts\verify_outputs.py
```

Setup installs pinned dependencies and downloads the checksum-verified model.
The launcher defaults to offline checks. Follow [START_HERE.md](START_HERE.md)
for configuration, native Studio capture and supervised physical execution.

Lab 1's published history contains the Windows-reserved filename `aux.py`.
For a fresh Windows clone, use:

```powershell
git clone --no-checkout https://github.com/franciscomariquitos/robotics_labs.git
Set-Location robotics_labs
git -c core.protectNTFS=false sparse-checkout set lab2
git -c core.protectNTFS=false checkout main
```

## Contents

- `lite6lab/core/`: Task 1 kinematics, generic trajectories and validation.
- `lite6lab/swing/`: Task 2 swing construction, timing and approved reference.
- `lite6lab/simulation/`: Task 2 MuJoCo validation and previews.
- `lite6lab/robot/`: Task 3 guarded controller access and execution.
- `lite6lab/analysis/`: Task 4 controller IK analysis and evidence readers.
- `lite6lab/cli/`: the implementation behind the single `golf.py`/`lab.cmd` CLI.
- `approved/`: the selected trajectory, recorded states, metrics, video and GIF.
- `tests/`: numerical checks and mock-controller regressions.
- `docs/`: current execution, verification and source attribution.
- `scripts/`: setup support, readiness checks and artefact verification.
- `report.zip`: LaTeX report, its 16 figures and supporting numerical evidence.

Run the complete offline regression suite from `research` with:

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
& $py -m unittest discover -s tests -t . -v
```

The report ZIP contains the historical `high_open` baseline and the earlier
physical session summary. That physical trial completed in 29.609 s including
approach, with ten intermediate stops; it is separate from the current selected
swing. Extract the ZIP into an empty folder and compile `report/main.tex` from
its `report/` directory. The included manifest hashes all 40 original files;
[the ZIP checksum](report.zip.sha256) verifies the package. Runtime readers use
its data directly without unpacking files into the project.

The two `config/swing_*.json` files are curve-builder defaults; additional test
presets live in `tests/fixtures/`. The launcher selects `approved/trajectory.json`. Superseded searches, candidate
arrays, old animations, report-generation runners and redundant guides were
removed; earlier source snapshots remain in Git history.

[SDK details](docs/SDK_EXECUTION.md) ? [Provenance](docs/PROVENANCE.md) ?
[Reference analysis](REFERENCE_ANALYSIS.md)
