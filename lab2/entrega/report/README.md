# Report and Overleaf package

## Task 4

`task4.tex` is the complete English section, with three new figures: `Images/13-ik-cartesian-reconstruction.pdf`, `Images/14-ik-pose-errors.pdf` and `Images/15-ik-joint-solutions.pdf`. `overleaf-task4.zip` contains a standalone project with those files. Its figures and tables come from 510 genuine built-in IK responses acquired from the local Docker virtual controller (firmware v2.4.0), not from the physical controller in Task 3.

All poses returned valid solutions. Independent DH reconstruction and SDK FK closure have small numerical residuals; a separate MJCF comparison exposes model differences. The unseeded IK answers switch branches once in the follow-through; these answers were never used as the physical motion queue. Metrics are in `task4_metrics.json`, and hashed raw evidence is in `evidence/task4-docker-ik-records.zip`.

To reproduce the figures offline from the repository root, run `& .\.venv\Scripts\python.exe .\research\tools\build_task4_figures.py`. It reads the evidence ZIP directly and does not connect to a controller. Use `--record <folder>/record.json` to analyze another acquisition. A fresh acquisition can use `acquire_ik` in `lite6lab/robot/docker_controller.py` with `count=501`; the controller must first pass the existing loopback Docker identity and frame checks.

## Task 2

Interactive 3D mode also opens a **Camera 3D** window. Its **Azimuth** and **Elevation** sliders rotate the view directly. **Enable mouse rotation** clears the toolbar's pan/zoom mode; left or right dragging then rotates the 3D view. Press **s in the main graph window** to export the selected angle.

From `entrega/`, run `& ..\.venv\Scripts\python.exe ..\research\tools\build_task2_figures.py --interactive` to open figures 01 and 02. Figure 01 is the rotatable 3D path; figure 02 contains 2D time plots. Rotate with the mouse, then press **s** in the figure to save the current view as `report/Images/<figure-name>-custom.pdf` and `.png`. The 3D camera angles and axis limits are also saved in a `.json` file. **Ctrl+S** opens the standard save dialog. The existing report figures are preserved. Initial angles can be supplied with `--elev 30 --azim -80`.

`task2.tex` is the current complete English Task 2 section. All of its image paths use **Images/**, matching the Overleaf project. Upload `overleaf-task2.zip` to get the section, a small standalone `main.tex`, and all figures. Alternatively copy the section into the existing report and upload the Images directory. Required packages: amsmath, graphicx, booktabs, hyperref and float.

Both sections describe the single package `../trajectories/selected/`. The scene uses a tee-supported ball and a near-central simulated strike. The real trials contained no ball. Replaying their measured robot motion in the dynamic model supports predicted contact, but impact force and outgoing ball speed are model estimates.

The selected package includes its geometric definition under `geometry/`, its time law in `retiming.json` and its native queue in `native-plan.json`. The loader verifies these construction inputs without reading archived simulation media.

The full multi-task source is the local `main.tex`. `academic.pdf` is an older export and has not been rebuilt; compile the updated LaTeX in Overleaf. Current numerical data are in `task2_metrics.json`; model-ball dynamics are in `../results/analysis/20261112-central-strike/`.


## Task 3

`task3.tex` is the detailed English SDK execution section. `overleaf-task3.zip` contains a standalone project and four new figures in `Images/`. The Task 2 and Task 3 packages can be uploaded to Overleaf; local compilation has not been performed.

Task 3 uses the real controller journals, including the rejected first attempt. The measured actual/target differences and geometric path distances are reported separately. The figure generator is `../../research/tools/build_task3_figures.py`; numerical values are in `task3_metrics.json`.
