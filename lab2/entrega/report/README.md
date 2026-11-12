# Report and Overleaf package

`task2.tex` is the current complete English Task 2 section. All of its image paths use **Images/**, matching the Overleaf project. Upload `overleaf-task2.zip` to get the section, a small standalone `main.tex`, and all figures. Alternatively copy the section into the existing report and upload the Images directory. Required packages: amsmath, graphicx, booktabs, hyperref and float.

Both sections describe the single package `../trajectories/selected/`. The scene uses a tee-supported ball and a near-central simulated strike. The real trials contained no ball. Replaying their measured robot motion in the dynamic model supports predicted contact, but impact force and outgoing ball speed are model estimates.

The selected package includes its geometric definition under `geometry/`, its time law in `retiming.json` and its native queue in `native-plan.json`. The loader verifies these construction inputs without reading archived simulation media.

The full multi-task source is the local `main.tex`. `academic.pdf` is an older export and has not been rebuilt; compile the updated LaTeX in Overleaf. Current numerical data are in `task2_metrics.json`; model-ball dynamics are in `../results/analysis/20261112-central-strike/`.


## Task 3

`task3.tex` is the detailed English SDK execution section. `overleaf-task3.zip` contains a standalone project and four new figures in `Images/`. The Task 2 and Task 3 packages can be uploaded to Overleaf; local compilation has not been performed.

Task 3 uses the real controller journals, including the rejected first attempt. The measured actual/target differences and geometric path distances are reported separately. The figure generator is `../../research/tools/build_task3_figures.py`; numerical values are in `task3_metrics.json`.
