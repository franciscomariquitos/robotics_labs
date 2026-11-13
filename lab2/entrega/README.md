# Lab 2 - UFACTORY Lite6 golf swing

A robotics laboratory project covering independent forward kinematics, joint-space
trajectory design, native Python SDK execution and built-in inverse kinematics.
One selected swing connects all four tasks: its mathematical definition, simulated
ball strike, controller command queue and recorded physical motion are kept together
with the evidence used to evaluate each task.

This README contains the project overview, laboratory guide, result index and
self-clearance analysis. All commands are run from this submission folder.

- [Project map](#project-map)
- [Code and selected data](#code-and-selected-data)
- [Results and interpretation](#results-and-interpretation)
- [Offline setup and analysis](#explore-the-project-offline)
- [Controller sessions](#controller-sessions)
- [Reproducing figures and ball simulation](#reproducing-figures-and-ball-simulation)
- [Self-clearance analysis](#self-clearance-analysis)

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
        execution["Task 3 - Native SDK execution<br/>60-command plan + actual-joint feedback"]
        inverse["Task 4 - Built-in Docker IK<br/>510 pose queries, without motion"]
    end

    reference --> simulation
    reference --> execution
    reference --> inverse
    kinematics --> simulation
    kinematics --> inverse
    checks["Bench configuration and SDK checks<br/>robot/safety.py"] --> execution
    execution --> measured["Actual joint readbacks<br/>results/task3/physical/ - no ball"]
    measured -->|Prescribed offline replay| simulation
    simulation --> predictions["Simulated impact and ball flight<br/>results/task2/"]
    inverse --> reconstruction["Independent reconstruction<br/>core/evaluation.py - results/task4/"]
    kinematics --> reconstruction
    measured --> outputs["Figures, metrics and original evidence<br/>results/task1 through task4"]
    predictions --> outputs
    reconstruction --> outputs

    classDef input fill:#eff6ff,stroke:#2563eb,color:#0f172a;
    classDef calculation fill:#f5f3ff,stroke:#7c3aed,color:#0f172a;
    classDef model fill:#ecfdf5,stroke:#059669,color:#0f172a;
    classDef physical fill:#fff7ed,stroke:#ea580c,color:#0f172a;
    classDef output fill:#f8fafc,stroke:#64748b,color:#0f172a;
    class parameters,checks input;
    class reference,kinematics,reconstruction calculation;
    class simulation,inverse,predictions model;
    class execution,measured physical;
    class outputs output;
```

The native Sim review in Task 3 was captured on the laboratory controller in
UFACTORY Studio Sim. Task 4 used a separate Docker virtual controller. Their source
fields and firmware versions remain distinct in the saved records.

## What each task contributes

| Task | Method | Main evidence |
|---|---|---|
| **1 - Forward kinematics** | Independent standard-DH and pinned-MJCF chains; flange and gripper-site poses; geometric Jacobian. | `core/kinematics.py`, `main.py fk` and `results/task1/figures/`. |
| **2 - Swing design** | Polynomial joint path with smoothing and a selected time law; nominal geometric checks; prescribed robot motion with a dynamic model ball. | `data/`, `results/task2/` and [Task 2 results](results/task2/). |
| **3 - SDK execution** | Controller-planned, blended joint moves in position mode; stationary preload, one resume and actual-joint feedback. | `results/task3/physical/`, the native Sim review and [Task 3 results](results/task3/). |
| **4 - Inverse kinematics** | Built-in virtual-controller IK at 510 poses; independent DH reconstruction, SDK FK closure and branch-continuity analysis. | `results/task4/controller-ik.zip` and [Task 4 results](results/task4/). |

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
    task1/                    # FK outputs and frame figures
    task2/                    # simulation states, impact metrics and figures/
    task3/                    # physical/, native_sim/, self_clearance/, figures/
    task4/                    # IK evidence, reconstruction CSV and figures/
    evidence.json             # hashes of the retained original records
    layout.json               # original-to-current paths for moved results
  tools/
    plots.py                  # regenerate Task 2/3/4 figures from saved evidence
    ball_simulation.py        # repeat reference and recorded-motion ball dynamics
    render.py                 # render simulated contact images, GIF and videos
```

The trajectory is reconstructed by code from its parameters; the saved
samples provide a numerical comparison. The path, time law and native plan are
different representations of the same selected swing.

`data/config.local.json` contains the measured local bench settings and is excluded
from distribution. Copy the supplied template and enter the actual settings before
a controller session. The delivered program and all three reproduction tools are
self-contained: no `research/`, report folder, LaTeX files or development archive
is needed. Original records and numerical results stay under `results/taskN/`.

## Results and interpretation

### Simulation and laboratory footage

![Left: analytical-reference simulation with a model ball. Right: laboratory execution without a ball, shown from two cameras.](results/task3/simulation-versus-laboratory.gif)

**Left:** the selected analytical reference in MuJoCo, including a simulated ball
and tee. **Right:** the supplied laboratory video, with its two original camera
views; the physical execution used no ball. Both clips retain their original
playback rates. Their starts are aligned for display, not synchronized by swing
phase; the simulation holds its last frame when it ends first. This is a visual
comparison, not a tracking-error measurement. The supplied video has not been
independently matched to a particular joint-feedback journal. Source hashes and
presentation details are in the [comparison metadata](results/task3/simulation-versus-laboratory.json).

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

### Task outputs and original evidence

Figures and numerical evidence are grouped by task. Figure filenames can be reused
in an external report; no LaTeX source or report archive is required.

| Task | Directory | Main files |
|---|---|---|
| 1 | [results/task1/](results/task1/) | `figures/00-dh-frames.png`, timestamped `fk-*.json`. |
| 2 | [results/task2/](results/task2/) | `reference-dynamics.npz`, `recorded-motion-dynamics.npz`, `robot-dynamics.npz`, `scene.xml`, `summary.json`, `step-refinement.json`, `verification.json`, `task2_metrics.json`, `impact_metrics.json`; figures 01-08, GIF and MP4 videos. |
| 3 | [results/task3/](results/task3/) | `native_sim/`, `physical/`, `analysis/`, `self_clearance/`, `task3_metrics.json`; figures 09-12. |
| 4 | [results/task4/](results/task4/) | `controller-ik.zip`, `task4_metrics.json`, `task4-reconstruction.csv`; figures 13-17. |

The accepted physical journal is
[results/task3/physical/candidato-real-20261112-160404-610.jsonl](results/task3/physical/candidato-real-20261112-160404-610.jsonl),
with 292 actual-joint samples. Its matching final JSON reports 10.582 s. The first
attempt's journal is also retained and explicitly failed the sampled fluidity check.
Both physical attempts were performed without a ball. The native Sim evidence was
recorded on the laboratory controller; the Docker acquisition belongs to Task 4.

[results/evidence.json](results/evidence.json) records the original evidence hashes;
[results/layout.json](results/layout.json) maps previous paths to the current layout.
Historical paths inside original JSON/JSONL files identify the original acquisition
and have not been rewritten. Original command digests and record bytes are retained.

The additional comparison figures are:

- [Figure 11, standalone middle panel](results/task3/figures/11-sdk-joint-path-distance.pdf):
  measured-joint distance to the command polyline and target distance to native Sim.
- [Figure 16, pose comparison PDF](results/task4/figures/16-reference-versus-ik-poses.pdf)
  and [PNG](results/task4/figures/16-reference-versus-ik-poses.png): the selected reference
  above and recorded IK solutions below, at six corresponding timestamps. The two
  samples around the branch switch are consecutive, with no interpolation.
- [Figure 17, Cartesian and joint comparison PDF](results/task4/figures/17-ik-cartesian-and-joint-comparison.pdf)
  and [PNG](results/task4/figures/17-ik-cartesian-and-joint-comparison.png): the requested
  virtual-gripper path and independent DH reconstruction beside all six joint histories.
  The IK lines are split at the recorded branch change. These independent IK
  configurations were not executed on the physical robot.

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
window** to save a `-custom.pdf` and `-custom.png` in `results/task2/figures/`, together
with the selected camera as JSON. Figure 02 contains the ordinary 2D time plots.

To analyse the accepted physical journal offline:

```powershell
python main.py analyze --record results/task3/physical/candidato-real-20261112-160404-610.jsonl
```

Historical filenames containing `candidato` are retained to preserve the original
evidence identity. They do not select a second trajectory. New analyses use new
output directories, leaving the original records intact.

## Controller sessions

### Bench configuration and state inspection

1. Run `python main.py check` offline.
2. On a new PC, copy `data/config.template.json` to `data/config.local.json`.
3. Set its IP, robot identity, firmware, reference frames, TCP, payload/CoG and
   motion limits to the actual bench settings. Check the mounting and workspace
   locally. Keep an existing measured configuration on this PC; authorization
   booleans and review identifiers are not required.
4. Read the connected controller state without moving:

```powershell
python main.py diagnose --connect
```

The software does not silently switch Studio between Real and Sim, clear faults,
change payload/TCP or enable motors. Configuration, queue and feedback checks
remain part of `robot/`. A ready request only handles an empty, fault-free,
correctly configured real controller:

```powershell
python main.py prepare
```

To plan from current controller joints without executing the approach:

```powershell
python main.py plan --connect
```

### Native Sim capture on the laboratory controller

Connect to the laboratory controller and select **Sim** in Studio:

```powershell
python main.py record-sim
```

This prepares the virtual address, executes the same native queue and writes a new
capture under `results/task3/native_sim/`. An accepted capture updates the saved
workflow metadata; a failed acquisition leaves the previous entry unchanged.
Physical execution does not automatically load that capture: `--review` is optional
and must be supplied explicitly. The source and identity fields distinguish native
controller Sim from Docker evidence.

### Physical execution

Select **Real** in Studio and check the physical setup locally:

```powershell
python main.py run --prepare-ready
```

The explicit `run` action authorizes connection and motion. There is no `MOVE`
phrase, double execution flag or mandatory previous Sim capture. `--prepare-ready`
requests Ready only if the real controller is stopped, fault-free and has an empty
queue; preparation itself sends no movement. If already Ready, use `python main.py run`.

The executor rebuilds the approach from actual starting joints, checks the live
configuration, admits all 60 commands during the stationary hold and resumes once.
The initial 12 s hold is outside the swing timebase. No intermediate target-settling
waits are inserted into the swing. Completion and sampled fluidity are checked from
feedback. The JSON result and JSONL journal go to `results/task3/physical/`; failed
attempts retain their journal. There is no automatic retry or fault recovery.

To choose another measured configuration and explicitly compare with a prior capture:

```powershell
python main.py run --prepare-ready --config data/config.local.json --review results/task3/native_sim/candidato-sim-20261112-160027-489.json
```

Without `--review`, the absence of native-capture comparison is recorded. Actual-joint
geometry, controller faults, configured limits, queue admission and endpoint checks
remain active. With `--review`, the existing matching and comparison checks apply.

### Built-in IK without motion

```powershell
# Prepare requests offline.
python main.py ik --samples 501

# Query the existing, verified loopback Docker controller; no robot motion.
python main.py ik --docker --connect

# Analyse a saved genuine acquisition JSON; replace the example record path.
python main.py ik --record path/to/record.json --output results/task4/generated/ik-analysis-new
```

Live Docker acquisition requires Docker Desktop and the configured `uf_software`
container. The application can start the existing container/controller; it does
not install Docker or create its image. `--docker` applies to IK acquisition,
not to the `record-sim` swing command.

[results/task4/controller-ik.zip](results/task4/controller-ik.zip) contains the 510
original responses, stationary readbacks and SHA-256 hashes. Its virtual controller
reported firmware v2.4.0, distinct from v2.7.1 in the physical experiments. The
unseeded IK switches branches once in the follow-through and was not used as the
physical command queue. Saved acquisition analysis and figure reproduction need
neither Docker nor a physical controller.

## Reproducing figures and ball simulation

The delivered `tools/` directory reproduces the figures, ball simulation and media
without connecting to a robot. The mathematical trajectory, original model and
experimental evidence are read as inputs; generated outputs go to **new directories**
under `results/taskN/generated/`. Original figures remain in `results/taskN/figures/`.

From this submission folder:

```powershell
python tools/plots.py --task 2   # figures 01-08 and numerical checks from saved states
python tools/plots.py --task 3   # figures 09-12, middle-panel export and measured-run metrics
python tools/plots.py --task 4   # figures 13-17, IK reconstruction and pose comparisons

python tools/plots.py --task 3 --path-only
python tools/plots.py --task 4 --poses-only
python tools/plots.py --task 4 --comparison-only

python tools/render.py --figure-only  # contact storyboard, figure 07
python tools/render.py --impact-only  # horizontal ball speed, figure 08
python tools/render.py                # storyboard, GIF, two MP4 videos and impact plot
```

For figures 01 and 02 with an interactive camera, keep using `python main.py figures`.
Batch Task 2 plots also accept `--elev` and `--azim`. Reproducing a figure uses saved
simulation states and does not repeat dynamics. Video encoding uses the FFmpeg binary
provided by the pinned `imageio-ffmpeg` dependency.

To **recalculate** both model-ball experiments (analytical motion and replay of the
accepted physical joints):

```powershell
python tools/ball_simulation.py --output results/task2/generated/my-ball-run
python tools/render.py --source results/task2/generated/my-ball-run --output results/task2/generated/my-ball-media
```

Omit `--output` to obtain a timestamped destination. An explicit output directory
must not already exist. The simulation retains the selected trajectory, model-ball
mass, contact parameters, timestep and replay interpolation. It writes fresh states,
scene XML, metrics and provenance without replacing the submitted experiment.
Its force, impulse and ball motion are model predictions; the physical trials
contained no ball. The renderer accepts either the original saved experiment or
a new directory produced by `ball_simulation.py`.

New outputs from `main.py fk`, `simulate`, `plan`, `ik` and `analyze` are routed to
the relevant task. Interactive custom views and camera settings go to
`results/task2/figures/`; the standalone tools use new `results/taskN/generated/`
directories. Existing output directories are not reused by the reproduction tools.

## Self-clearance analysis

Exclusively offline; no SDK connection and no physical commands were sent.
Original evidence files were read without modification and checked against their
SHA-256 manifest. The advanced analysis was produced with the development tool
`research/tools/analyze_selected_self_clearance.py`, retained outside the submission.
Reading the delivered metrics, series and plots does not require that tool. It used
new timestamped output directories to preserve the original evidence.

### Identity and scope

- Reference: `data/swing_reference.json` plus `fast_retiming.json`;
  evaluated by the delivered `core/trajectory.py`, duration 8.346984255 s.
- Saved reference samples: `data/reference_samples.npz`.
- Model: `data/model/lite6_gripper_narrow.xml` and its pinned mesh assets.
- Native commands: `data/controller_plan.json`, 60 commands, digest
  `7e0aa16840f89227e96ed771888c6387036856f1f7a330238aad78c2afb380d8`.
- Accepted physical result and journal:
  `results/task3/physical/candidato-real-20261112-160404-610.json` and `.jsonl`.
  Their command digests match the selected plan and its journaled plan.
  The geometry identity, trajectory manifest and native review hash also match.
- The accepted duration is 10.581945500 s. Only its 292 `continuous_feedback`
  records with `ACTUAL_JOINT_READ_IS_REAL_TRUE` supply physical joint angles.
  Approach and stationary hold samples are excluded. No other trial is used.
- Readbacks span swing times 0.008069800 to 10.560626700 s, including final
  settling. Maximum readback gap: 56.431600 ms. The small uncovered start and
  end intervals are not silently extrapolated or claimed to be observed.

### Policy

`CollisionAudit` enumerates collision-enabled geometry pairs explicitly,
including pairs that the normal MuJoCo contact filters can suppress. This
analysis retains only pairs with two robot bodies, yielding 36 pairs. Same
rigid clusters and explicit direct mechanical joint interfaces remain exempt.
Finger--finger remains checked. Ball, tee, floor and table never enter this
self-clearance minimum.

For a configuration q, self-clearance is the minimum signed `mj_geomDistance`
over these 36 pairs. It uses the collision geometry, including convex mesh
representations, rather than a guarantee about the exact manufactured surfaces.
The gripper slide coordinates are fixed at -0.006 and +0.006 m, as in the
original audit; these are not measured finger positions.

The original `check_actual_geometry` interpolates joints with maximum component
steps of 0.002 rad and checks global clearance, contacts and joint-limit margin.
It does not produce a self-only minimum. The 5 mm margin in policy metadata is
not automatically the executor threshold; execution receives its own configured
clearance threshold. This comparison measures separation without changing any
execution gate or configuration.

### Results

| Quantity | Mathematical reference | Physical linear replay |
|---|---:|---:|
| Refined minimum (mm) | 8.179631938 | 8.163947513 |
| Time in its own swing timebase (s) | 7.197478991 | 8.175583657 |
| Responsible pair | link4_c / link6_c | link4_c / link6_c |
| Finest-grid configurations | 16,704 | 29,252 |
| Nonpositive distances / unwanted self-contacts detected | 0 / 0 | 0 / 0 |

Difference, physical minus mathematical minimum: -0.015684425 mm.
This is a comparison of minimum separation margins, not a positioning error.
The minimum margin is slightly smaller in the replay; it is not identical to
the reference, nor does this establish pointwise dominance along either curve.

Raw readbacks alone give 8.164044447 mm at 8.171127000 s. The interpolated
minimum is between readbacks 217 and 218 (zero-based), at 8.171127000 and
8.209089800 s. The time is relative to the swing, not the full approach/hold
session. Reference and physical time laws differ.

| Maximum temporal step | Reference minimum (mm) | Replay minimum (mm) |
|---|---:|---:|
| 2 ms | 8.179633327 | 8.163948880 |
| 1 ms | 8.179634616 | 8.163947589 |
| 0.5 ms | 8.179631938 | 8.163947589 |

Physical interpolation additionally limits maximum joint increments to 1,
0.5 and 0.25 mrad, respectively. All three resolutions include original physical
readbacks. Local scalar minimization refines candidate fine-grid minima, but
does not supply a certified global or swept-volume bound. Numerical digits
describe the calculation, not measurement accuracy.

### What the earlier 8.18 mm means

Task 2's `results/task2/task2_metrics.json` explicitly reports **self-clearance**
8.179650460 mm over 840 reference configurations. The figure-generation code
computes separate pair-category minima. Its ball gap is -3.284146137 mm and
environment clearance 22.963739363 mm: 8.18 mm is therefore not an unlabeled
global minimum in that ball-strike scene.

Separately, `data/package.json` contains a globally named minimum of
8.179707342 mm from the saved robot dynamic simulation. Re-evaluating its
minimum configuration reproduces that value and identifies link4_c/link6_c:
the global minimum happens to be a self-pair there. This dynamic simulation
quantity is not the mathematical reference or the physical readback series.

### Files

- [metrics.json](results/task3/self_clearance/metrics.json): identities, input hashes, full pair/exemption policy, minima,
  convergence, contact results and explicit limitations.
- [clearance-series.npz](results/task3/self_clearance/clearance-series.npz): fine-grid distances, times and responsible pair indices.
- [self-clearance-comparison.pdf](results/task3/self_clearance/self-clearance-comparison.pdf) /
  [PNG](results/task3/self_clearance/self-clearance-comparison.png): time histories and a normalized-time
  comparison. Normalized elapsed time is not geometric path registration.

All distances are reconstructed in a nominal model. Unknown true motion
between readbacks, fixed gripper opening, nominal geometry and unobserved
boundary intervals prevent interpreting this as a continuous physical guarantee.
