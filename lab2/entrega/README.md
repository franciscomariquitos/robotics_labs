# Lab 2 - UFACTORY Lite6 golf swing

A robotics laboratory project covering independent forward kinematics, joint-space
trajectory design, native Python SDK execution and built-in inverse kinematics.
One selected swing connects all four tasks: its mathematical definition, simulated
ball strike, controller command queue and recorded physical motion are kept together
with the evidence used in the report.

**Start with the [report](report/README.md) for the experiment, the project map below
for the code, or the [lab guide](docs/LAB_GUIDE.md) for a controller session.**

## Project map

The diagram follows the data through the project. The recorded-motion replay is an
offline model experiment driven by measured joints; the physical trials had no ball.

```mermaid
flowchart TB
    parameters["Selected geometry and time law<br/>data/swing_reference.json + fast_retiming.json"]
    reference["Analytical joint trajectory<br/>core/trajectory.py"]
    kinematics["Task 1 - Independent FK and Jacobian<br/>core/kinematics.py + data/model/"]
    parameters --> reference

    subgraph evaluations["Three complementary evaluations of the selected swing"]
        direction LR
        simulation["Task 2 - MuJoCo model study<br/>Robot motion, ball and tee"]
        execution["Task 3 - Native SDK execution<br/>60-command plan + matching Sim review"]
        inverse["Task 4 - Built-in Docker IK<br/>510 pose queries, without motion"]
    end

    reference --> simulation
    reference --> execution
    reference --> inverse
    kinematics --> simulation
    kinematics --> inverse
    checks["Bench configuration and SDK checks<br/>robot/safety.py"] --> execution
    execution --> measured["Actual joint readbacks<br/>results/physical/ - no ball"]
    measured -->|Prescribed offline replay| simulation
    simulation --> predictions["Simulated impact and ball flight<br/>results/simulation/"]
    inverse --> reconstruction["Independent reconstruction<br/>core/evaluation.py - results/ik/"]
    kinematics --> reconstruction
    measured --> report["Figures, metrics and LaTeX<br/>report/"]
    predictions --> report
    reconstruction --> report

    classDef input fill:#eff6ff,stroke:#2563eb,color:#0f172a;
    classDef calculation fill:#f5f3ff,stroke:#7c3aed,color:#0f172a;
    classDef model fill:#ecfdf5,stroke:#059669,color:#0f172a;
    classDef physical fill:#fff7ed,stroke:#ea580c,color:#0f172a;
    classDef output fill:#f8fafc,stroke:#64748b,color:#0f172a;
    class parameters,checks input;
    class reference,kinematics,reconstruction calculation;
    class simulation,inverse,predictions model;
    class execution,measured physical;
    class report output;
```

The native Sim review in Task 3 was captured on the laboratory controller in
UFACTORY Studio Sim. Task 4 used a separate Docker virtual controller. Their source
fields and firmware versions remain distinct in the saved records.

## What each task contributes

| Task | Method | Main evidence |
|---|---|---|
| **1 - Forward kinematics** | Independent standard-DH and pinned-MJCF chains; flange and gripper-site poses; geometric Jacobian. | `core/kinematics.py`, `main.py fk` and the report's frame diagram. |
| **2 - Swing design** | Polynomial joint path with smoothing and a selected time law; nominal geometric checks; prescribed robot motion with a dynamic model ball. | `data/`, `results/simulation/` and [task2.tex](report/task2.tex). |
| **3 - SDK execution** | Controller-planned, blended joint moves in position mode; stationary preload, one resume and actual-joint feedback. | `results/physical/`, the native Sim review and [task3.tex](report/task3.tex). |
| **4 - Inverse kinematics** | Built-in virtual-controller IK at 510 poses; independent DH reconstruction, SDK FK closure and branch-continuity analysis. | `results/ik/controller-ik.zip` and [task4.tex](report/task4.tex). |

Task 3 executes the selected joint trajectory. The independently returned Task 4
IK solutions are analysed separately and are not used as its motion queue.

## Code and selected data

```text
entrega/
  README.md
  main.py                     # one command-line entry point
  requirements.txt
  core/
    kinematics.py             # independent FK, transforms and Jacobian
    trajectory.py             # selected joint path and time law
    simulation.py             # MuJoCo scene and geometric collision policy
    evaluation.py             # saved-run/IK analysis and interactive figures
  robot/
    controller.py             # native queue, Sim capture and real execution
    safety.py                 # SDK reads, configuration and feedback checks
  data/
    swing_reference.json      # selected geometric construction parameters
    fast_retiming.json        # selected time parameterisation
    controller_plan.json      # the 60 native commands used for the swing
    reference_samples.npz     # saved positions and joint derivatives
    package.json              # integrity and original evidence identities
    config.template.json      # template for a measured bench configuration
    model/                    # selected MJCF, required meshes and licence
  results/
    simulation/               # saved robot/ball dynamics and videos
    docker/                   # native Sim review; provenance is in each record
    physical/                 # original physical journals and accepted result
    ik/                       # raw built-in IK acquisition archive
    evidence.json             # hashes of the retained results
  docs/LAB_GUIDE.md
  report/                     # LaTeX, Images/, metrics and overleaf.zip
```

`core/` and `robot/` also contain empty `__init__.py` files for ordinary Python
imports. The trajectory is reconstructed by code from its parameters; the saved
samples provide a numerical comparison. The path, time law and native plan are
different representations of the same selected swing.

`data/config.local.json` contains the measured local bench settings and is excluded
from distribution. Historical code, development tests, alternative trajectories
and research tools live outside this submission under `../research/`. The delivered
program does not import archived code. Figure-generation tools for the full report
also remain in that research directory.

## Results and interpretation

| Result | Confirmed value | Meaning |
|---|---:|---|
| Mathematical reference | **8.347 s** | Duration of the selected analytical time law. |
| Native controller Sim | **9.790 s** | Saved controller-target capture, with native interpolation. |
| Accepted physical swing | **10.582 s** | Actual-joint completion including final settling; approach and startup hold are separate. |
| Physical attempts | **2; 1 accepted** | One attempt failed the final sampled fluidity criterion. Both were performed without a ball. |
| Built-in Docker IK | **510/510 valid** | One unseeded branch change in the follow-through; these solutions were not executed. |
| Configured TCP ceiling | **0.5 m/s** | Physical speeds are estimated from sampled joints; the data show speed variation and downswing deceleration. |

The three durations use different timebases. Blending reduces intermediate
settling but does not imply constant TCP speed or identical analytical/controller
timing. The physical records contain measured joint angles; Cartesian positions
and clearances reconstructed from them are model calculations.

Ball forces, impulses and flight speeds in Task 2 are **MuJoCo predictions**.
Prescribing measured robot joints in the replay does not turn the simulated impact
into a physical ball-strike measurement. The Docker IK controller reported firmware
v2.4.0, while the physical trials used firmware v2.7.1 and SDK 1.18.4.

## Explore the project offline

Use CPython 3.12. From a fresh copy of this submission:

```powershell
py -3.12 -m venv .venv
& .\.venv\Scripts\python.exe -m pip install -r requirements.txt
& .\.venv\Scripts\python.exe main.py check
```

In this workspace the shared interpreter is `..\.venv\Scripts\python.exe`.
With the appropriate environment activated, the main commands are:

```powershell
python main.py check            # integrity, reference samples, queue and Jacobian
python main.py fk               # Task 1: forward kinematics at the selected address
python main.py simulate         # Task 2: verify the saved simulation evidence
python main.py figures          # interactive figures 01 and 02
python main.py plan             # Task 3: prepare a plan without controller motion
python main.py ik --samples 501 # Task 4: prepare pose requests without connecting
```

`simulate` verifies the saved reference and presents the existing model results;
it does **not** rerun ball dynamics. `check` is the short acceptance check for this
selected submission. It checks data/model integrity, sampled positions and
derivatives, the native command digest and the independent Jacobian.

For the 3D graph, use the **Camera 3D** window's **Azimuth** and **Elevation**
sliders. Its rotation button clears toolbar Pan/Zoom. Press **S in the main graph
window** to save a `-custom.pdf` and `-custom.png` in `report/Images/`, together
with the selected camera as JSON. Figure 02 contains the ordinary 2D time plots.

To analyse the accepted physical journal offline:

```powershell
python main.py analyze --record results/physical/candidato-real-20261112-160404-610.jsonl
```

Historical filenames containing `candidato` are retained to preserve the original
evidence identity. They do not select a second trajectory. New analyses use new
output directories, leaving the original records intact.

## Controller sessions and report

The [lab guide](docs/LAB_GUIDE.md) covers measured configuration, state inspection,
native Sim acquisition and physical execution. Controller motion requires explicit
`--connect --execute` flags. Configuration, queue and feedback checks are part of
`robot/`; they remain separate from the archived development test suite.

The [report overview](report/README.md) links the source organisation and evidence.
`report/main.tex` includes the four tasks, with separate `task2.tex`, `task3.tex` and
`task4.tex` sections. Figures use the relative folder `Images/`.
[report/overleaf.zip](report/overleaf.zip) contains the report sources and referenced
figures. Numerical tables and derived metrics are retained as JSON beside the text;
original controller records remain under `results/` with hashes in
[results/evidence.json](results/evidence.json).
