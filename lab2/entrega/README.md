# Lab 2 — Lite6 golf swing

This submission contains one selected trajectory, the independent kinematics,
the MuJoCo scene, the native SDK execution workflow and the evidence used in
the report. There are no alternate trajectories or test suites in this folder.

```text
entrega/
  README.md
  main.py
  requirements.txt
  core/
    kinematics.py       # independent DH and pinned-MJCF forward kinematics
    trajectory.py       # selected joint path and time law
    simulation.py       # scene, collision policy and sampled geometry audit
    evaluation.py       # IK analysis, saved-run analysis and interactive figures
  robot/
    controller.py       # native queue, Sim acquisition and physical execution
    safety.py           # SDK reads, identity, frames, payload and motion limits
  data/
    swing_reference.json
    fast_retiming.json
    controller_plan.json
    config.template.json
    reference_samples.npz
    package.json        # integrity and original evidence identifiers
    model/              # selected narrow-gripper XML, required meshes, license
  results/
    simulation/
    docker/
    physical/
    ik/
  docs/LAB_GUIDE.md
  report/
```

`core/` and `robot/` also contain empty `__init__.py` files for normal Python
imports. `data/config.local.json` is a local bench configuration and is not
distributed. Historical code and tests are archived outside the submission,
under `../research/`; the delivered program does not import them.

## Environment

Use CPython 3.12. In a fresh copy:

```powershell
py -3.12 -m venv .venv
& .\.venv\Scripts\python.exe -m pip install -r requirements.txt
& .\.venv\Scripts\python.exe main.py check
```

On this workspace, the existing shared interpreter is
`..\.venv\Scripts\python.exe`. No installation change is needed.

## Commands

```powershell
# Short offline acceptance check; this is also the default action.
python main.py check

# Task 1: independent forward kinematics.
python main.py fk --output results/simulation/fk.json

# Task 2: verify the selected reference and saved simulation evidence.
python main.py simulate

# Open the rotatable 3D graph and pose-versus-time plots.
python main.py figures

# Task 3: prepare an offline plan without sending commands.
python main.py plan

# Task 4: prepare full-trajectory pose requests without connecting.
python main.py ik
```

For interactive figures, the **Camera 3D** window has **Azimuth** and
**Elevation** sliders. Its rotation button clears toolbar Pan/Zoom. Press
**S in the main graph window** to save a `-custom.pdf` and `-custom.png` in
`report/Images/`; the selected camera is saved alongside them as JSON.

The reference lasts **8.347 s**, the matching native Sim capture **9.790 s**,
and the accepted physical swing **10.582 s**. These are different timebases
for the selected motion. Of the two reported physical attempts, one passed
and one failed the final sampled fluidity criterion. Neither used a real ball.
Ball impact and flight in the simulation are model predictions.

The configured TCP ceiling is **0.5 m/s**. The physical data still show speed
variation and downswing deceleration; the report does not claim perfect
constant acceleration or zero following error.

## Controller and report

Follow [docs/LAB_GUIDE.md](docs/LAB_GUIDE.md) for the measured configuration,
native Sim review and real execution commands. Connections and motion require
explicit CLI flags. Existing identity, payload, frame, queue and feedback
checks remain active.

The English report sources are `report/main.tex`, `task2.tex`, `task3.tex` and
`task4.tex`. Images use `Images/`. The Overleaf ZIPs contain the current text
and its referenced figures. Raw controller filenames and identifiers are
preserved so the original evidence remains verifiable.
