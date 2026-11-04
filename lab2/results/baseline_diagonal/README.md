# Robotics Lab 2 — Lite 6 bare-arm swing

The selected diagonal_balanced trajectory uses only the six-axis arm and stock narrow gripper: address, rising backswing, transition, accelerated downswing, noncontact ball passage, broad follow-through and a stable elevated finish. No club or additional attachment is present.

- [Three-quarter GIF](results/final/swing_three_quarter.gif) and [side GIF](results/final/swing_side.gif): fixed cameras, actual simulated states, real-time playback.
- [Seven phases](report/figures/07_configurations.png), [visual comparison](report/figures/11_visual_comparison.png), [quantitative comparison](report/figures/10_baseline_comparison.png).
- [Overleaf source](report/main.tex), [handoff](HANDOFF.md), [candidate data](results/redesign/candidate_comparison.json), [final metrics](results/final/simulation_metrics.json).

The previous swing, figures, results and source snapshot remain under results/baseline_previous/, with a hash manifest. Task 1 kinematics and the original vendor model remain unchanged. Lab 1 is not imported, executed or modified.

## Reproduce from the repository root

Use the existing Lab 2 environment; no new environment is required.

~~~powershell
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py all --animation
& .\lab2\.venv\Scripts\python.exe -m unittest discover -s lab2/tests -v
~~~

Individual stages:

~~~powershell
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py kinematics
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py search
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py simulate
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py figures --animation
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py report
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py preservation
~~~

Search compares fourteen deterministic concepts with bounded IK and complete-branch posture costs, recording infeasible branches and design rejections. The final reference is checked at <=5 ms intervals; simulated distances, contacts and speeds are checked every 2 ms. These are sampled model checks, not a continuous physical safety certificate.

Final simulation compensation runs at 500 Hz. The compensated 100 Hz trial is preserved in results/redesign/sample_hold_100hz/ for a fair cadence comparison. The separate SDK draft generates 100 Hz position targets at 25% reference speed; simulation compensation is never exported.

## Task 3/4 without a connection

All of these commands are dry-runs or offline analysis:

~~~powershell
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py dry-run
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py execute
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py acquire-ik
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py analyze-ik --record .\lab2\results\final\task4_simulation_only_records.json --output .\lab2\results\final\task4_analysis_recheck.json
~~~

The new reference has 208 Task 4 poses. Demonstration records use offline numerical IK and explicitly identify SIMULATION_ONLY provenance; genuine controller IK remains pending. Previous-swing controller recordings must not be used for the new trajectory. Later physical work requires separate authorization and measured inputs described in [COMMISSIONING.md](COMMISSIONING.md).

The original course scripts connect at module scope. They are preserved as source material and are not part of this execution path.

## Implementation map

| File | Purpose |
| --- | --- |
| lite6lab/kinematics.py | Independent nominal DH and exact MJCF chains; Jacobian |
| lite6lab/trajectory.py | Preserved baseline, bounded IK and C2 joint interpolation |
| lite6lab/arm_swing.py | New arc, SO(3) orientation, timing and complete-branch costs |
| lite6lab/redesign.py | Fourteen concepts and common numerical/design gates |
| lite6lab/simulation.py, validation.py | Full geometry, dynamics, limits and evidence |
| lite6lab/hardware.py, task4.py | Dry-run defaults, future SDK adapter and reconstruction |
| lite6lab/figures.py, redesign_figures.py | Scientific plots and actual-state renders |
| lite6lab/reporting.py | Single self-contained report generation |
| results/final/ | NPZ/CSV series, metrics, Task 4 data, GIFs, frames and repeats |

Metadata records code/model hashes, units and package versions. Other dependency/platform stacks may differ at round-off level. GIFs, the environment and caches are ignored by Git; report PNGs and numeric evidence are retained. No commit or push was performed.

## Overleaf and practical limits

Upload report/main.tex and the entire report/figures/ directory to Overleaf, selecting pdfLaTeX. The bibliography and original frame diagram are embedded; no other TeX inputs are needed.

No local TeX engine was available, so PDF compilation was not performed. results/report_checks.json records static source checks and all twelve figure paths. The scene is assumed and geometry nominal. Hardware acceleration/jerk limits, calibration, controller timing and built-in IK accuracy remain unverified.
