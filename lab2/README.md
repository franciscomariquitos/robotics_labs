# Lab 2 — UFACTORY Lite 6 golf swing

Robotics coursework: independent forward kinematics, six-axis swing design,
MuJoCo simulation, guarded SDK execution and controller inverse-kinematics evaluation.

![Selected Lite 6 swing — MuJoCo simulation](approved/swing.gif)

[Laboratory instructions](START_HERE.md) · [Report source](report/main.tex) ·
[Simulation video](approved/swing.mp4) · [Verification](docs/VERIFICATION.md)

## Current result

The selected swing lasts **11.85 s in simulation**. The physical execution
planner stretches the reference to **25 s** and uses a fully preloaded native
blended queue, with no intermediate settling waits. Controller interpolation
and actual timing still require a matching Studio trace and a physical trial.
The selected swing is **not physically qualified**.

| Evidence | Result |
| --- | --- |
| Selected MuJoCo simulation | Passed; 2 ms physics step |
| Maximum simulated TCP tracking error | 0.253 mm |
| Minimum sampled nominal clearance | 8.180 mm |
| Forbidden simulated contacts | 0 |
| Selected native controller / physical trial | Pending |
| Earlier physical baseline, 5 November | Completed in 29.609 s including approach; stopped at ten intermediate targets |

The [selected simulation metrics](approved/simulation_metrics.json) and
[integrity manifest](approved/manifest.json) accompany the recorded states.
The [earlier physical session summary](results/hardware_session_20261105.json)
belongs to a different baseline. Simulation clearance and tracking values do
not establish physical accuracy or clearance. The stock narrow gripper is
empty; the ball is a virtual target, with no club or impact.

## Assignment tasks

| Task | Implementation and evidence |
| --- | --- |
| 1 — Forward kinematics | Independent standard DH chain, exact MJCF chain and geometric Jacobian; [numerical checks](results/kinematics_metrics.json) |
| 2 — Swing trajectory | Full position/orientation reference, continuous IK, joint/clearance checks and dynamic simulation |
| 3 — Built-in SDK motion | Guarded native joint commands, measured approach and continuous queue; [execution procedure](docs/CONTINUOUS_EXECUTION.md) |
| 4 — Controller IK evaluation | Pose requests, raw SDK solutions and independent FK reconstruction; simulation and controller observations remain separate |

Conventions: metres, radians and seconds internally; millimetres at the SDK
position boundary. `T_A_B` maps coordinates from B to A. Roll/pitch/yaw uses
`Rz(yaw) Ry(pitch) Rx(roll)`. The [report](report/main.tex) contains the DH
parameters, frame definitions, derivation, figures and experimental limits.

## Installation

Use **CPython 3.12** and the separate `lab2/.venv` environment. From the
repository root, in Windows PowerShell:

```powershell
powershell -ExecutionPolicy Bypass -File .\lab2\setup_lab.ps1
.\lab2\lab.cmd
.\lab2\lab.cmd preview
.\lab2\lab.cmd check --tests
```

Setup installs the pinned dependencies and downloads the checksum-verified
MuJoCo model. The launcher runs offline unless connection flags are explicitly
provided. Interactive preview needs a desktop; checks use offscreen rendering.

Lab 1's published history contains the Windows-reserved name `aux.py`. For a
fresh Windows clone, check out Lab 2 using:

```powershell
git clone --no-checkout https://github.com/franciscomariquitos/robotics_labs.git
Set-Location robotics_labs
git -c core.protectNTFS=false sparse-checkout set lab2
git -c core.protectNTFS=false checkout main
powershell -ExecutionPolicy Bypass -File .\lab2\setup_lab.ps1
```

## Repository structure

```text
lab2/
  README.md                 Project overview and selected animation
  START_HERE.md             Current laboratory procedure
  lab.cmd / golf.py         Offline check, preview, diagnosis, plan and execution
  lite6lab/                 Kinematics, trajectories, simulation and SDK adapters
  approved/                 Selected reference, recorded states, video and hashes
  tests/                    Numerical and mock-controller regressions
  docs/                     Execution, verification and provenance
  report/                   LaTeX report and original figures
  results/final/            Academic high_open baseline and numerical evidence
  results/research/         Candidate data consumed by figure generation
  results/redesign/         Earlier candidate comparison inputs
  results/baseline_*/       Numerical inputs needed by historical comparisons
  *.template.json           Incomplete templates for measured hardware settings
```

The `swing_*.json` presets support trajectory construction and regression
fixtures; the launcher always selects `approved/trajectory.json`. Virtual
environments, vendor installations, local measurements, raw physical logs,
temporary renders and superseded development notes are excluded from Git.

## Reproduce the checks

```powershell
& .\lab2\.venv\Scripts\python.exe .\lab2\verify_preparation.py
& .\lab2\.venv\Scripts\python.exe .\lab2\verify_outputs.py
```

`run_lab.py` retains the academic simulation and figure/report pipeline.
Its `simulate`, `figures`, `report` and `search` commands can replace generated
outputs; review newly generated evidence before establishing another baseline.
The selected reference and the academic `high_open` baseline have separate
manifests and durations.

## Laboratory execution

Follow [START_HERE.md](START_HERE.md) for configuration, Studio capture and
physical execution. The continuous launcher requires a matching native review
and typed operator confirmation before movement. Diagnosis is read-only.
Live mode-1 servo streaming remains disabled.

The [SDK review](docs/SDK_EXECUTION.md), [physical guide](docs/PHYSICAL_LAB_GUIDE.md)
and [validation methodology](report/validation_strategy.tex) explain controller
assumptions, stopping behavior and the limits of each evidence source.

## Sources and reproducibility

- [Lite 6 manual](https://docs.lite6.ufactory.cc/).
- [Official xArm Python SDK](https://github.com/xArm-Developer/xArm-Python-SDK).
- [Pinned MuJoCo Menagerie model](https://github.com/google-deepmind/mujoco_menagerie/tree/b0655057a9df2abe39ea7fc989914ba6f248301c/ufactory_lite6).
- [Publication and provenance](docs/PROVENANCE.md); [research attribution](REFERENCE_ANALYSIS.md).
