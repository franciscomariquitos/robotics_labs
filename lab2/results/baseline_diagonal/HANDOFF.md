# Lab 2 handoff

## A. Current deliverable

Task 2 is redesigned as a full bare-arm swing. Fourteen concepts were compared with bounded full-pose IK, whole-arm posture/travel/smoothness costs, complete collision checks and dynamic tracking. The selected motion has a rising backswing, distinct accelerating downswing, continuous ball passage, broad follow-through and a stable elevated finish. Only the stock gripper is attached.

## B. Watch and compare

- [Full three-quarter GIF](results/final/swing_three_quarter.gif)
- [Full side GIF](results/final/swing_side.gif)
- [Seven phase frames](report/figures/07_configurations.png)
- [Same-camera previous/new comparison](report/figures/11_visual_comparison.png)
- [Quantitative comparison](report/figures/10_baseline_comparison.png)

Both GIFs show recorded simulated states, fixed cameras and real-time playback. The previous swing and original figures/results/source remain under results/baseline_previous/, with integrity hashes.

| Measure | Previous | Redesigned |
| --- | ---: | ---: |
| Backswing rise | 65.6 mm | 180.4 mm |
| Top-to-follow-through span | 213.9 mm | 415.0 mm |
| Joint 1 excursion | 23.5 deg | 85.6 deg |
| Finishing behavior | Returns to address | Holds elevated finish |
| Duration | 11.44 s | 11.36 s |

## C. Verification results

49 tests pass. Task 1 was rerun across 516 configurations, preserving the independent DH implementation. Two fresh final simulations produce identical arrays.

- Maximum position/orientation tracking errors: 0.1370 mm / 0.01311 deg.
- Maximum joint/TCP speeds: 0.64440 rad/s / 0.23104 m/s.
- Minimum self/ball/environment gaps: 5.2011 / 33.6159 / 149.9196 mm.
- No forbidden contacts or MuJoCo warnings.
- Reference validation <=5 ms; actual-state clearance/speed checks every 2 ms.
- 99 protected files and the existing staged/unstaged Git diffs pass preservation checks.

The simulation-only servo uses a 2 ms update. The comparable 100 Hz redesigned trial is preserved: maximum error 1.0577 mm, with a small velocity ripple. The final controller-cadence change is distinguished from the geometric swing improvement.

## D. Task 3/4 status

The dry-run adapter generates 4,545 commands over 45.44 s at 25% reference speed, without SDK construction or sockets. There are 208 updated Task 4 pose requests. The analysis demonstration is explicitly simulation-only; no controller IK results or physical tracking measurements are fabricated.

Genuine controller acquisition, measured calibration, workspace/timing qualification and any physical execution remain pending. See [COMMISSIONING.md](COMMISSIONING.md). No robot was connected or moved.

## E. Reproduce

From the repository root, using the existing environment:

~~~powershell
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py all --animation
& .\lab2\.venv\Scripts\python.exe -m unittest discover -s lab2/tests -v
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py dry-run
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py acquire-ik
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py preservation
~~~

For only the plots/GIFs/report, run figures --animation. For only the report source, run report. README.md documents all stages and the analysis command.

## F. Report

[report/main.tex](report/main.tex) is self-contained except for its twelve PNG figures in report/figures/. Upload both to Overleaf and compile with pdfLaTeX. It includes six explicit DH matrices, an original frame diagram, trajectory equations, phase timing, candidate comparison, measured results and Task 3/4 limitations.

No local TeX engine was available. Source structure and every figure path were checked; PDF compilation was not performed.

## G. Practical limits and preservation

The model and environment are nominal/assumed. Clearances are sampled rather than continuously certified; the minimum self gap is only 0.201 mm above the declared 5 mm model criterion. Hardware acceleration/jerk limits and real timing remain unverified.

Lab 1, original Lab 2 scripts/PDF, vendor files and existing Git changes were preserved. The work stayed in the repository; no full filesystem permission, new environment, commit or push was used. Generated GIFs, caches and the virtual environment are ignored by Git.
