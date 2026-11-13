# Report

`main.tex` includes Task 1 and the English sections `task2.tex`, `task3.tex` and `task4.tex`.
All report figures are in `Images/`. `overleaf.zip` is the complete current Overleaf project.
Required packages: amsmath, amssymb, graphicx, booktabs, hyperref and float.

Numerical values are preserved in `task2_metrics.json`, `task3_metrics.json` and `task4_metrics.json`.
The selected raw data are in `../results/simulation/`, `../results/docker/`, `../results/physical/`
and `../results/ik/`; their file hashes are in `../results/evidence.json`.
Physical trials had no ball. Ball contact/flight and Task 4 Docker IK are separate model/virtual-controller evidence.

Run `python main.py figures` from the submission root for interactive figures 01 and 02.
The Camera 3D sliders change the view; S in the graph saves a custom PDF/PNG.
Other figure-generation tools remain in the repository's `research/tools/` directory outside the submission.
There is no need to restore historical code, tests or alternate trajectories to run this version.
