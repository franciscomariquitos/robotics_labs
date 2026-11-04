# Current preparation status ? 4 November 2026

The laboratory preparation and publication request supersedes earlier no-commit/no-push restrictions below. See [README](README.md), [handoff](HANDOFF.md) and [physical guide](docs/PHYSICAL_LAB_GUIDE.md). Mode-0 rehearsal tools have been added; live mode-1 streaming is disabled. Historical local-only paths and session statuses below are retained for provenance.

---

# Lab 2 project context

## Research redesign continuation — 2026-11-04

This section supersedes the historical statuses below. The interrupted session and original user request were recovered before editing. Its last completed numerical state was `high_open` (`research_swing_v3`): four candidates evaluated, final 25.4671 s simulation passed, fresh-state repeat identical, and uncertainty/critical-clearance audit passed. That research and numerical evidence is preserved byte-for-byte; candidate search and final simulation were not restarted.

This continuation fixes unknown-schema rejection in `load_swing` and completes the two actual-state GIFs, matched baseline rerenders, fifteen figures, 59-test regression run, research report and final artifact audit. Plots show the new 8 mm clearance gate and saved instantaneous acceleration. Task 1 code and geometric conventions remain unchanged.

Compared with `diagonal_balanced`, top/finish TCP heights increase from 330.4/355.2 mm to 673.3/701.2 mm, backswing rise from 180.4 to 523.3 mm, and elbow-joint excursion from 6.54 to 69.54 degrees. The distal arm elevates substantially; the elbow origin was already at its geometric ceiling. Duration increases from 11.36 to 25.47 s under retained speed caps. Minimum self gap is 8.1805 mm (new gate 8 mm); assumed uncertainty reduces it to 6.1584 mm. Neither result certifies physical safety.

Task 3: 10,188 dry-run commands, 101.8683 s, 25% speed, no connection. Task 4: 208 simulation-only requests/reconstructions; genuine controller data remains pending. All work stays in simulation, without a club or additional tool. No robot connection, initialization or motion is authorized. Lab 1 and existing Git changes remain protected. No new environment, commit or push.

Current entry points: [HANDOFF.md](HANDOFF.md), [README.md](README.md), [artifact audit](results/final/artifact_audit.json). Pre-resume progress is indexed in `verification/resume_20261104_manifest.json` and checkpointed in `verification/resume_20261104_snapshot.zip`. Historical text below is retained for provenance, not as the current result.

## Current implementation and Task 2 redesign — 2026-11-01

This section supersedes the historical first-stage status below. Work remains inside this repository; online documentation is allowed, but physical robot connection/motion is not authorized in this session. No full filesystem access, new environment, commit or push was requested or used. Lab 1, staged/unstaged Git changes, original course inputs and the vendor model remain preserved.

**Implemented:** independent manufacturer standard-DH and exact pinned-MJCF kinematics; verified geometric Jacobian; continuous swing planning; complete collision geometry and dynamic verification; safe-by-default Task 3 adapter; Task 4 sampling/acquisition/analysis; twelve report figures; two actual-state GIFs; self-contained English Overleaf source. Read README.md and HANDOFF.md for current commands and results.

The original lower_long swing and all its final results, source and figures are archived under results/baseline_previous/ with a hash manifest. Task 1 source was retained. Its repeated audit covers 516 configurations, 1,032 flange/TCP comparisons and multiple finite-difference steps. Matched FK maximum position error is 4.660953740672398e-16 m; nominal DH versus MJCF mismatch reaches about 1.4054 mm.

The redesigned arm-only trajectory is diagonal_balanced. It has no club or attachment beyond the stock narrow gripper. Its inclined plane uses azimuth 0.20 rad and inclination 0.65 rad, radius 0.21 m, address radial reach 0.30 m and height 0.15 m. Back/follow angles are -1.65/+1.80 rad. Explicit C2 quintics have knots [0, 0.6, 4.8, 4.96, 7.56, 10.56, 11.36] s, with nonzero 1.10 rad/s phase rate at ball passage. Orientation follows the plane with gain 0.30 and modest gripper-axis roll. The finishing pose is distinct from address.

Fourteen deterministic concepts were assessed. Six-dimensional pose constraints on six joints leave no general posture null space: bounded IK and predictor/corrector projection preserve pose, while full-branch costs and candidate geometry/orientation selection regulate posture, wrist travel, reversals and smoothness. Both safety gates and explicit motion-design gates must pass. The selected swing rises 180.4 mm in backswing (previously 65.6 mm), spans 415.0 mm between extremes (previously 213.9 mm), and has peak downswing speed 1.493 times backswing speed. All six joints participate.

Final simulation results: maximum position error 0.1370 mm; orientation error 0.01311 deg; maximum joint speed 0.64440 rad/s; maximum TCP speed 0.23104 m/s; minimum self clearance 5.2011 mm, ball clearance 33.6159 mm and environment clearance 149.9196 mm. Zero forbidden contacts and warnings. Final reference checks use <=5 ms spacing; actual-state clearances and speed checks use every 2 ms physics step. Fresh repetitions produce identical stored arrays. These are nominal finite-sampling results, not physical safety certification.

The model's compensated 100 Hz sample-and-hold trial is preserved separately in results/redesign/sample_hold_100hz/. It passes tracking but has velocity ripple (maximum position error 1.0577 mm). The final model servo updates each 2 ms physics step, reducing ripple; this 500 Hz simulation loop is explicitly separate from the future 100 Hz SDK adapter. Hardware acceleration/jerk limits and real controller timing remain unverified.

Task 3 dry-run now generates 4,545 commands over 45.44 s at 25% reference speed; it never constructs the SDK or a socket. Task 4 now has 208 requests, including phases and worst sampled conditioning/clearance. The present reconstruction dataset is SIMULATION_ONLY, never SDK data. Genuine controller IK and real tracking remain pending. Previous-swing hardware records must be reacquired/reviewed for the redesigned reference.

The complete suite passes 49 tests. It retains original tests and adds analytic derivatives, C2 boundaries, no-return timing, whole-arm metrics, unchanged model body count, full-geometry ball/environment gaps, new Task 3/4 references, timestamp integrity, partial failure records and archive hashes. The separate preservation audit checks 99 protected files plus both Git diffs. See results/tests_redesign.log and results/preservation_final.json.

Report: report/main.tex plus report/figures/. No local TeX engine exists; static structure and figure checks pass, but PDF compilation is not claimed. Animations: results/final/swing_three_quarter.gif and swing_side.gif, 20 fps real-time playback. They use recorded simulated joint/finger states with two fixed cameras; the path line is only an overlay.

### Historical first-stage record (retained verbatim below)

Verified on 2026-11-01 (Europe/London). This document records the first analysis/environment stage; it is not a completed controller or a laboratory validation report.

## Scope and preserved state

Repository root: `C:\Users\fmari\OneDrive\Desktop\ist\rob\robotics_labs`.
All commands below start there. Resolve resources relative to `Path(__file__).resolve().parent`; do not encode the former repository location.

The applicable ancestor paths from the drive root to this directory, and the Lab1/Lab2 subtrees, were checked for AGENTS.md; none were found. Before editing, `git status --short`, `git diff`, and `git diff --cached` were inspected. Initial state:

- Unstaged modifications: Lab1 `controlo_corpo.py`, `ferramentas/renderizar.py`, `ferramentas/verificar.py`, `simular.py`, replacing imports of aux with golf_utils.
- Staged rename: `lab1/golf_swing/aux.py -> golf_utils.py`, identical content.
- Untracked: `lab1/golf_swing/lab_1_2026.pdf` and `lab2/`.

No Lab1 file or Git index entry was changed. The reserved Windows basename aux.py is not recreated. No reset, clean, commit, push, supplied-script execution/import, or robot connection was performed.

Original input SHA-256 values (also checked by the environment verifier):

| Input | SHA-256 |
| --- | --- |
| lab_2_2026.pdf | 507e151c6040f7625897a9b431b4c428f6713b78afb4c60b491ca4806c1f29d5 |
| lab2_ufactory_pick_and_place.py | d5a572d88727d3fd7cfb72520b0299474bc49e5a25bf481a20597af615a787da |
| lab2_ufactory_velocity_test.py | 92ac79d176a27984da00ace4ad4d10ecac3bbeda296a46250c70896189407b66 |

## Confirmed assignment requirements

Source: both pages of [the original assignment](lab_2_2026.pdf), read in full as extracted text and as rendered images. Review artifacts: `review/assignment_text.txt`, `review/page_01.png`, `review/page_02.png`. Page 1 contains a photograph of the bare six-axis robot, without labelled frames or dimensions. There are no assignment tables or prescribed DH parameters.

Deadline: **13 November 2026, 23:59:59**, as printed; the assignment does not specify the deadline timezone. Groups have at most three students. One laptop can connect to the robot at a time over Ethernet.

| Task | Pages | Required work and deliverables | Evidence to prepare |
| --- | --- | --- | --- |
| 1 | 1 | Determine forward/direct kinematics; clearly explain the assigned frames and derivation method. | Frame diagram, geometric parameters, joint angle conventions and homogeneous-transform derivation; independent implementation and numerical comparisons. The last items are our validation plan, not additional wording in the assignment. |
| 2 | 1–2 | Design a swing analogous to Lab1, adapted to Lite 6 dimensions, as time functions of gripper position **and orientation**. Choose a fixed ball position within reachable space. Show feasibility with respect to manufacturer velocity specifications, workspace and physical joint limits. Provide clear trajectory plots demonstrating absence of dangerous physical contact. | Position/orientation versus time; 3D path with robot/environment geometry; joints and velocities with limits; reachability/continuity and clearance evidence. |
| 3 | 2 | Develop a Python script that makes the robot follow the Task 2 trajectory using available built-in functions. | A separate, explicitly activated SDK execution program after offline validation; document API mode, timing, units and observed tracking. This stage does not implement or execute it. |
| 4 | 2 | Use built-in robot Python functions to obtain joint variables at a significant number of points spanning the **whole** Task 2 trajectory. Reconstruct position/orientation with Task 1 FK; discuss discrepancies and built-in IK accuracy. | Requested poses, SDK status codes/joint solutions and independent FK reconstructions, distributed over all motion phases; position/orientation error statistics and plots. Do not substitute our own IK for the required SDK IK evidence. |

**Correction to the initial working assumption:** a Lite 6 swing is mandatory in Task 2. Optional extensions are ball impact/flight dynamics, extra swing variants, payload studies and disturbance experiments. MuJoCo simulation, Jacobian finite differences, repeatability, acceleration profiles and detailed tracking metrics are user-requested supporting work. They do not replace Tasks 3–4.

The assignment gives no required duration, swing plane/radius, ball coordinates, tool attachment, sample count, tolerance, SDK mode, report template or file naming scheme. It does not mandate physical ball impact. Interpret the ball as a fixed target initially; clarify intentional impact versus avoiding all contact before a hardware experiment. Plots alone cannot certify continuous collision avoidance.

## Supplied scripts: static inspection only

Both scripts create `XArmAPI('192.168.1.158')` at module scope. Running or importing them opens a connection; neither has a main guard.

- Pick-and-place selects mode 0/state 0 and calls `reset(wait=True)`. It opens/closes the Lite6 gripper and commands [300, 0, 300], [300, 0, 200], [300, -150, 300], [300, -150, 200] with RPY [180, 0, 0], using blocking Cartesian moves. It sets a 0.3 kg TCP payload with centre [0, 0, 30] mm, then removes the payload. **Payload centre is not a TCP offset.** It stops the gripper but does not explicitly disconnect.
- Velocity test enables motion, selects mode 0 then mode 4, and makes six repetitions of J5 commands -10/+10 with two-second sleeps, finishing with zero velocities and disconnect. With SDK defaults these commands are degrees/s. The commented home move explicitly warns about gripper collision.
- Neither checks return codes or guarantees stop/disconnect in a finally block. The velocity command lacks a positive duration watchdog. These are examples of APIs, not a validated swing execution architecture.

## Environment and reproducible setup

The existing root `.venv` was preserved. Its Python runs at the current location, but pyvenv.cfg records an old creation path. Always invoke Python explicitly with `-m pip`; old pip launchers must not be assumed portable.

Root interpreter: CPython **3.12.10**, 64-bit Windows. Imports of mujoco, numpy, scipy, matplotlib, osqp and PIL were executed successfully. Root versions: MuJoCo 3.13.0, NumPy 2.5.4, SciPy 1.18.1, Matplotlib 3.11.2, OSQP 1.1.3, Pillow 13.0.0. Root `python -m pip check` returned **No broken requirements found**.

An independent `lab2/.venv` was created using the installed Python 3.12.10. The existing root ignore rule already excludes nested .venv directories; `git check-ignore lab2/.venv/Scripts/python.exe` confirmed this. A local .gitignore also documents the rule.

Direct runtime dependencies are fixed in `requirements.txt`: mujoco 3.13.0, numpy 2.5.4, scipy 1.18.1, matplotlib 3.11.2. PDF inspection uses PyMuPDF 1.26.7 in `requirements-analysis.txt`. GLFW/OpenGL and Pillow are transitive dependencies. OSQP and xarm-python-sdk are deliberately not installed in Lab2: no constrained optimizer or hardware adapter is required for this stage. Generic kinematics and plotting do not require either.

PowerShell setup/reproduction commands:

```powershell
python -m venv lab2/.venv
& lab2/.venv/Scripts/python.exe -m pip install -r lab2/requirements.txt -r lab2/requirements-analysis.txt
# For an exact replay of all installed dependencies:
# & lab2/.venv/Scripts/python.exe -m pip install -r lab2/requirements-lock.txt
& lab2/.venv/Scripts/python.exe -m pip check
& lab2/.venv/Scripts/python.exe lab2/fetch_model.py
$env:MUJOCO_GL = 'glfw'
& lab2/.venv/Scripts/python.exe lab2/check_environment.py --render
```

The setup command assumes the target venv does not yet exist; do not recreate it routinely. No activation is required.

Installation history is retained in `environment_install*.log`: the sandboxed first attempt failed with WinError 10013 (network socket access). An elevated retry began resolving PyMuPDF 2.0 and its unnecessary OCR dependencies; it was interrupted before installing packages. The final installation pins PyMuPDF 1.26.7 and completed with exit code 0, without updating the root environment or pip. PowerShell also printed pip update notices as NativeCommandError formatting; the native pip exit code was 0.

The verifier records package versions, pip-check results, original hashes, model structure, short simulation runs and rendering in `verification/environment_model_checks.json`; `requirements-lock.txt` captures installed dependencies. See the verification section below for actual outcomes and limits. Run logs are evidence, not laboratory trajectory data.

## Menagerie provenance and integration

Upstream: [google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/b0655057a9df2abe39ea7fc989914ba6f248301c/ufactory_lite6).
Pinned repository revision: **b0655057a9df2abe39ea7fc989914ba6f248301c** (repository HEAD resolved through the GitHub API on 2026-11-01; commit date 2026-10-31). This is the repository revision, not a claim that the Lite6 folder changed on that date.

The upstream model README identifies a simplified MJCF derived from [xarm_ros2 Lite6 URDF](https://github.com/xArm-Developer/xarm_ros2/tree/master/xarm_description/urdf/lite6). The upstream URDF link is provenance, not a separately pinned calibration source. The Menagerie subset, including geometry, is pinned independently here.

The model-specific LICENSE is **BSD-3-Clause**, copyright UFACTORY 2018. The original LICENSE, README and CHANGELOG are retained with the XML and required meshes. Preserve copyright, conditions and disclaimer in redistribution; do not remove notices or imply endorsement.

`model_manifest.json` contains the revision, file sizes and upstream Git blob hashes for 31 files (three robot variants, scene, documentation/license, and meshes needed by those XMLs). Promotional PNGs and unused vacuum meshes are excluded. `fetch_model.py` downloads only this subset into `vendor/mujoco_menagerie/ufactory_lite6/`, verifies Git blob SHA-1 including the blob header, and writes SHA-256 values to `model_checksums.json`. Existing mismatched files fail verification rather than being overwritten. No nested repository was created. Re-running the fetcher on existing verified files needs no network.

Compatibility: upstream requires MuJoCo >=3.1.0; the installed 3.13.0 satisfies it. Keep upstream XML unchanged. Future scenes/adapters belong outside vendor; document all added floor/table/ball/tool geometry, actuator changes and contact parameters.

### Model structure and limitations

- Fixed base `link_base` coincides with world in these XMLs (identity placement); six revolute joints `joint1` through `joint6`. Local joint axes are +Z. Units are metres/radians/seconds; XML quaternions are scalar-first (w, x, y, z), normalized by MuJoCo.
- Parent transforms include rotations as well as translations: link1 [0,0,0.2435]; link2 quaternion [-1,1,1,1]; link3 translation [0.2002,0,0] and its supplied quaternion; link4 [0.087,-0.22761,0] and rotation; link5 rotation; link6 [0,0.0625,0] and rotation. Do not replace these with guessed DH offsets. Full values remain in pinned XML.
- `attachment_site` is identity relative to link6, representing the model attachment/flange reference. The bare model has no gripper TCP site.
- Gripper variants add `gripper_body` at identity relative to link6; `end_effector` is [0,0,0.0811] m in that body, with the same orientation. This is a model tool reference, **not** proof of the real controller's active TCP. Base/work offsets, flange alignment, TCP calibration and joint zero offsets still require confirmation.
- Model arm joint/control ranges in radians are J1/J4/J6 ±6.28319; J2 ±2.61799; J3 [-0.061087,5.23599]; J5 ±2.1642.
- All six arm actuators are **position** servos, kp=2000, kv=200, with joint damping 1 and armature 0.1. Force ranges are ±[50,50,32,32,32,20] N m. These are simulator settings, not validated motor torque capabilities or SDK torque commands.
- The stock home keyframe is [0,0,1.57,0,1.57,0] radians, not the SDK reset/home configuration by assumption.
- Narrow/wide grippers add two slide joints and one motor, with the equality q_left=-q_right. Finger ranges are [-0.0081,-0.00001] and [0.00001,0.0081] m. The home keyframe initializes both to zero, just outside their ranges by 10 micrometres; retain and document this upstream detail.
- The gripper motor has ctrl/force range [-10,10] (force command for a unit-gear slide, not metres). Negative force on the left joint tends to open, positive tends to close; verify actual contacts before using it in a task. There is no gripper position servo. The README describes pneumatic actuation and approximate gripper inertias estimated from CAD, not manufacturer measurements.
- Wide finger collision meshes split bases/tips to avoid an inappropriate convex hull. Contact/friction and compliance differ between variants. Table, payload, fixed ball and a mounted swing tool are not provided by the stock scene.
- Nominal geometry and approximate servo dynamics are insufficient to claim physical tracking fidelity, full workspace feasibility, payload capability, safe clearances, or IK accuracy.

## Manufacturer and SDK evidence

Official [Lite 6 product page](https://www.ufactory.cc/products/ufactory-lite-6) and [technical specification](https://www.ufactory.cc/upfiles/products/202610/06UT34CQJCKS.pdf), retrieved 2026-11-01. The specification is saved under `review/`; both pages were visually inspected because the joint-limit values were absent from text extraction.

Specification page 1: 600 g payload, 440 mm nominal reach, 0.5 m/s maximum TCP speed, 180 degrees/s maximum joint speed, repeatability ±0.5 mm; J1/J4/J6 ±360 degrees, J2 ±150 degrees, J3 -3.5 to +300 degrees, J5 ±124 degrees. These ranges agree with model values to rounding. Page 2 contains reach and mechanical flange/base drawings, **not coordinate-frame assignments**. A 440 mm reach is not a sufficient orientation-dependent reachability test. Repeatability is not absolute pose or inverse-kinematics accuracy. Hardware-specific reduced limits may be lower. Acceleration and jerk limits have not been established from these sources.

SDK source revision: **8a6fa5c22dbcbde1e633c3aa0ad0b5d0764d2455**, resolved on 2026-11-01.

- [API wrapper](https://github.com/xArm-Developer/xArm-Python-SDK/blob/8a6fa5c22dbcbde1e633c3aa0ad0b5d0764d2455/xarm/wrapper/xarm_api.py): default `is_radian=False`, Cartesian translation in mm, angle/velocity defaults in degrees/degrees per second. RPY denotes rotations about X/Y/Z. Set units explicitly; do not infer an Euler multiplication order solely from these labels.
- Modes documented there: 0 position, 1 streaming servo motion, 2 joint teaching, 3 Cartesian teaching marked invalid, 4 joint velocity, 5 Cartesian velocity, 6 joint online trajectory planning, 7 Cartesian online trajectory planning. Availability on the specific robot/firmware is unverified. No arbitrary joint torque mode is established by these sources.
- `set_position` works in base coordinates; linear planning is default. Blocking waypoint execution does not establish adherence to a preassigned time law. `set_servo_angle_j` requires mode 1; its speed/acceleration parameters are reserved. `vc_set_joint_velocity` requires mode 4, firmware >=1.6.9; positive command duration watchdog requires >=1.8.0. Negative/default duration is persistent, not an automatic stop.
- Lite6 open/close/stop gripper functions require firmware >=1.10.0. New sync behavior requires >=2.4.101.
- `get_inverse_kinematics` supplies explicit input/output angle-unit options; branch-reference/limited options require >=2.7.103. Validate return codes and returned vector length; the internal protocol uses seven slots even when the arm has six joints.
- [Implementation of FK/IK](https://github.com/xArm-Developer/xArm-Python-SDK/blob/8a6fa5c22dbcbde1e633c3aa0ad0b5d0764d2455/xarm/x3/xarm.py) forwards to `arm_cmd.get_fk/get_ik` and uses connection checks. It is not an offline Python solver. Installing the SDK cannot complete Task 4 without an authorized controller connection or previously recorded controller outputs.

Proposed architecture: separate a pure kinematics/trajectory library, a MuJoCo adapter, and a future hardware adapter. For offline feasibility, use numerical IK only as an explicitly labelled simulation tool. Select the Task 3 API after comparing the timing behavior of mode 0 built-in trajectory moves, mode 1 streaming targets, and mode 4 velocity control. Do not prematurely require a velocity controller.

If mode 4 is selected, use resolved-rate control with bounded velocities and singularity handling. The stock simulation must then explicitly approximate that interface (e.g. bounded integration of qdot references into position targets), or use a separately documented velocity-actuator variant. Never put rad/s directly into stock position-servo ctrl. Neither approximation establishes equivalence with real embedded control.

## Mathematical conventions to implement and verify

The assignment prescribes no DH convention, axis signs, Euler order or orientation error formula. The following are project proposals, pending Task 1 derivation and SDK frame alignment:

- Column vectors, right-handed frames. `T_A_B` maps coordinates from B to A; concatenate `T_W_TCP = T_W_B T_B_F(q) T_F_TCP`. Derive the six-link FK independently of MuJoCo evaluation, using a documented fixed-transform chain or an explicitly named standard/modified DH convention.
- Internal SI units: m, rad, s; convert mm/degrees only at a future SDK boundary. Explicitly distinguish world, robot base, flange and selected gripper/tool TCP.
- Store orientation as a rotation matrix (or explicitly ordered unit quaternion); use SO(3) interpolation/error rather than subtraction of Euler angles. Proposed SDK RPY mapping `Rz(yaw) Ry(pitch) Rx(roll)` must be verified against SDK convention/source or recorded poses before acceptance.
- Geometric Jacobian ordering [linear; angular], expressed in the same base/world frame. Central differences for position; SO(3) log of `R(q+h) R(q-h)^T / (2h)` for spatial angular derivatives. Match frame and TCP offsets for every comparison.
- Position error `norm(p_actual-p_ref)`; orientation error angle `norm(log(R_ref R_actual^T))`. Report units, maximum/RMS and temporal/distribution plots, and distinguish IK reconstruction residual from dynamic tracking error.

## Concrete reuse from Lab1

The README, requirements, `simular.py`, `controlo_corpo.py`, `golf_utils.py`, `arco_taco.py`, `dados.py` and relevant verification/perturbation/plot/render modules were consulted. Lab1 was not executed.

| Existing component | Reusable idea | Required Lite6 change |
| --- | --- | --- |
| simular.Simulacao, reiniciar/passo | Separate model/data, reset state, resolve paths from source, consistent measurement/control/step order and headless/viewer separation. | Fixed six-axis base, own names/indices/sites; do not inherit human state machine or timestep blindly. |
| golf_utils.rotvec, rot_y/rot_z | Small rotation operations and shortest quaternion sign convention; useful reference for SO(3) errors. | Independently test edge cases near zero/pi; avoid importing the Lab1 tree as a runtime dependency. Visual geometry groups are human-specific. |
| controlo_corpo.jac | Stack MuJoCo translational/angular Jacobians consistently. | Six robot columns and correct flange/TCP point. Independent analytic/geometric Jacobian is still required. |
| dados.Telemetria and output paths | Explicit units in column names, full series plus compact metrics, JSON/NPZ/CSV separation, record physical state separately from commands. | Replace ball/feet/COM-specific schema with reference/measured q, qdot, TCP poses/errors, contacts, mode and simulation/hardware origin. Position ctrl is not torque. |
| ferramentas/verificar.py | Fresh/reset runs, repeatability, limits, contacts and failure-sensitive pass criteria; preserve raw data before plotting. | New thresholds and robot tests. Human elbow/heel/impact criteria do not apply. |
| ferramentas/graficos_swing.py | Matplotlib Agg, units/legends, plots generated from saved results rather than rerunning simulation. | English report labels; joint profiles, position/orientation errors and 3D clearances. |
| ferramentas/renderizar.py | Reconstruct visualization from recorded qpos and separate it from physics evidence. | GLFW on Windows; its EGL default and MakeHuman assets are not portable to Lab2. |
| ferramentas/ensaios_perturbacoes.py | Isolated deterministic cases, failure recording and case summaries. | Optional later robot disturbances; do not copy 39 human DOFs, force magnitudes or parallel process settings. |
| arco_taco.ArcoTaco | Radial/tangential/normal decomposition and swing-plane geometry are useful conceptual references. | New explicit time functions, reach/velocity limits and orientation law; human-relative chest motion, gains and 7.5 m/s scale are unsuitable. |

The human controller is a whole-body inverse-dynamics QP with feet, bilateral grip/contact forces and 33 motor torques. It is not a suitable Lite6 SDK controller. OSQP is therefore not a Lab2 dependency at this stage. The user-reported failure near 4.464 s in FINALIZAR (maximum iterations followed by primal infeasible) remains **unresolved and not an approved trial**; it was not reproduced or fixed here.

## Implementation and validation plan

1. **Task 1 first:** choose and draw base/link/flange/TCP frames; derive the independent six-link transforms, record signs/zero offsets and build pure FK. Validate base and flange first, then the 81.1 mm model TCP offset, using home, deterministic interior samples and near-limit samples. Compare position and rotation against mj_forward in multiple configurations, with seed and model hash recorded. Do not derive the supposed independent output by calling MuJoCo itself.
2. **Differential kinematics:** derive J for that TCP; compare with central finite differences for multiple step sizes and with mj_jacSite. Include near-singular and near-limit configurations; inspect singular values and unit scaling. Proposed initial numerical targets: FK residual <1e-8 m/rad for the same nominal chain, Jacobian max absolute residual <1e-6 with suitable h. These are engineering targets, not assignment grading thresholds or physical accuracy claims; justify/update after conditioning and rounding studies.
3. **Task 2:** choose a conservative, reachable ball target, gripper variant and swing plane; define smooth p(t), R(t), durations and endpoints, with at least continuous velocities and preferably accelerations. Solve a continuous joint branch offline, check all physical ranges, TCP speed <=0.5 m/s and joint speed <=pi rad/s, using conservative margins. Establish acceleration/jerk limits before claiming compliance with them. Sample all phases densely and refine near worst limits/clearances; use conservative motion bounds or swept checks between samples. Avoid unsupported claims of continuous safety from sparse points.
4. **Task 2 simulation/data:** add a local scene with measured/declared table, base, ball and tool geometry. Log references, actual states, velocity/acceleration profiles, tracking errors, contacts/minimum distances, solver/singularity indicators and failures. Choose and document forbidden collision pairs and clearance margins before tests; intended target contact, if any, is a separate classification. Produce English 3D/time plots and tables from saved data. Repeat fresh runs, compare reset runs, and test perturbations only after nominal validation.
5. **Task 3:** after selecting a built-in API mode, implement the adapter with explicit units, timing/latency logging, return-code checks, limits, positive watchdog duration where supported, final zero/stop behavior and exception-safe disconnect. Dry-run command generation and MuJoCo execution first. Hardware execution is outside present authorization; verify firmware, mount, gripper, TCP/work offsets and payload before requesting a later physical session.
6. **Task 4:** predefine sampling across the full trajectory (proposed starting point: >=101 samples, including endpoints, phase boundaries and high-curvature portions; not an assignment-prescribed minimum). Obtain SDK IK outputs/statuses in a separately authorized session or use clearly identified raw controller recordings. Apply Task 1 FK, compare identical frames/units and report maximum/RMS/percentile position and SO(3) errors, branches, failed IK and sample distribution. Separate SDK FK consistency, independent FK reconstruction and measured physical tracking. Simulation IK is not a substitute for controller IK.
7. **Report/reproducibility:** each dataset records source=simulation or hardware, timestamp, code/model/environment revision, seed, timestep/control period, scene/tool transforms, limits, reference trajectory and raw failures. Preserve full arrays and derive report plots deterministically. Never mark a trial passed from animation, a completed function call or an old result.

## Outstanding questions and practical limits

No indispensable information is missing for offline Task 1. Before later physical work, establish the actual gripper mounting (narrow/wide/other), calibrated TCP and world/base offsets, firmware/SDK compatibility, payload including any tool, table/fixture geometry, active reduced limits and controller data access. Clarify whether the fixed ball is a virtual reference or intentional contact and what report/submission format the instructor expects.

Acceleration/jerk hardware limits, acceptable tracking tolerance and required sample count are not specified in the assignment or verified sources. Manufacturer nominal specifications and approximate MuJoCo dynamics must remain distinct from laboratory measurements. A successful model load/render is not a validated swing, safety certification, FK derivation or SDK IK evaluation.

## Executed verification and next action

See `verification/environment_model_checks.json` and `verification_run.log` for the completed environment/model checks.

### Final first-stage results

The completed `check_environment.py --render` invocation returned exit code 0:

- Imports succeeded: mujoco, numpy, scipy, matplotlib, pymupdf, glfw and OpenGL; SciPy Rotation and Matplotlib PNG generation were exercised.
- Lab2 `pip check`: exit 0, No broken requirements found.
- All 31 vendor files passed upstream Git-blob integrity verification; SHA-256 records were written. The four XMLs compiled with their required meshes.
- Bare robot and stock scene: nq=nv=nu=6. Gripper variants: nq=nv=8, nu=7. Compiled timestep: 0.002 s.
- Each XML ran twice from its stock home keyframe for 1,000 steps (2 simulated seconds per run), with finite qpos/qvel, zero MuJoCo warning counters, and exactly equal final qpos between repeats. This is a short fixed-target environment check, not tracking or collision-avoidance validation.
- Each gripper variant had four initial contacts and a 1e-5 m initial violation on each finger, as anticipated from the upstream keyframe. Both had zero contacts at the end of this short test. Contact identities and clearance along a swing have not been validated.
- A 640x480 offscreen render through GLFW succeeded; the resulting `verification/lite6_smoke.png` was visually inspected. The interactive viewer was not launched or tested.
- Original PDF/script hashes match the baseline above. Final Git status/diff summaries preserve the initial Lab1 modifications and staged rename. Root imports and pip check also succeeded, without installing/updating root packages.

There is no blocker to starting offline Task 1. Current deliberate limits: no independent FK/Jacobian implementation, no swing trajectory/controller, no measured hardware data and no built-in IK results yet. SDK-controller access is a later Task 4 dependency, not a failed offline test.

**Next concrete implementation:** implement Task 1 pure forward kinematics and frame documentation for the six arm joints, first at attachment_site and then at an explicitly defined gripper TCP; compare with the pinned MuJoCo models over deterministic multiple configurations before starting trajectory/controller work.
