# Lab 2 — UFACTORY Lite 6 golf swing

Independent forward kinematics, a six-axis golf-inspired arm trajectory, MuJoCo validation, and guarded Python tools for a supervised laboratory session.

**Status, 4 November 2026:** the `high_open` simulation baseline is frozen. Physical connection, motion and controller IK measurements are pending the **5 November** laboratory session. The stock narrow gripper is the only attachment; the ball is a fixed virtual target, with no impact.

![Final high_open swing — recorded simulated states, real-time playback](results/final/swing_three_quarter.gif)

[Laboratory quick start](docs/TOMORROW_QUICKSTART.md) · [Physical guide](docs/PHYSICAL_LAB_GUIDE.md) · [SDK execution](docs/SDK_EXECUTION.md) · [Academic report](report/main.tex)

## Robot and assignment

The Lite 6 is a serial manipulator with six revolute joints, a nominal 440 mm reach and 600 g maximum payload. These ratings are not the operating limits chosen for this experiment. See [official specifications](https://docs.lite6.ufactory.cc/9.technical_specifications.html).

| Task | Implementation | Evidence/status |
| --- | --- | --- |
| 1 — Direct kinematics | Independent standard DH chain, frame assignment and Jacobian | Verified against the pinned MuJoCo model; nominal/model discrepancies reported separately |
| 2 — Swing design | Time functions for gripper position **and orientation**, continuous full-pose IK | Reference, sampled collision/limit checks, dynamic tracking and real-time animations |
| 3 — Built-in SDK motion | `set_servo_angle` mode-0 progressive rehearsals; historical servo-stream dry-run | Mock tested; physical execution pending; timed mode-1 streaming disabled |
| 4 — Built-in IK evaluation | 208 full-trajectory SDK requests, independent Task 1 reconstruction | Simulation-only analysis supplied; genuine controller records pending |

## Kinematics and conventions

Right-handed frames and column vectors are used; `T_A_B` maps B into A. Internal units are metres, radians and seconds. The SDK boundary converts position to millimetres and keeps angles in radians. Roll/pitch/yaw follows `Rz(yaw) Ry(pitch) Rx(roll)`.

The standard DH transform is `Rz(q_i + offset_i) Tz(d_i) Tx(a_i) Rx(alpha_i)`. Multiplying six transforms gives the flange pose; an explicit flange-to-TCP transform gives the gripper TCP.

| Joint | Angle offset (deg) | d (m) | a (m) | alpha (deg) |
| --- | ---: | ---: | ---: | ---: |
| 1 | 0 | 0.2433 | 0 | -90 |
| 2 | -90 | 0 | 0.2000 | 180 |
| 3 | -90 | 0 | 0.0870 | 90 |
| 4 | 0 | 0.2276 | 0 | 90 |
| 5 | 0 | 0 | 0 | -90 |
| 6 | 0 | 0.0615 | 0 | 0 |

The simulation TCP lies 81.1 mm along flange z. This is a model definition, not an assumed laboratory calibration. The nominal DH implementation and independent exact-MJCF chain are distinct. The report contains the frame diagram, derivation and numerical comparison. Task 1 source is unchanged by laboratory preparation.

## Frozen swing and simulation

The 25.4671 s reference moves through address, rising backswing, elevated transition, faster downswing, noncontact ball passage, broad follow-through and a stable elevated finish. All six joints participate. Geometry, time scaling and saved simulated states were preserved during preparation.

![Final swing, fixed side camera](results/final/swing_side.gif)

![Nine phases of the saved simulated swing](report/figures/07_configurations.png)

![Previous and current swing at matching cameras and scale](report/figures/11_visual_comparison.png)

The scene adds a nominal support surface and fixed ball marker to the pinned narrow-gripper Lite 6 model. Collision geometry is checked with explicit exclusions for mechanical interfaces. The model runs at 2 ms steps with simulation-only gravity/velocity compensation. That compensation is never sent to hardware.

| Verified simulated measure | Result |
| --- | ---: |
| TCP tracking error, maximum / RMS | 0.12653 / 0.06535 mm |
| Orientation tracking error, maximum | 0.02059 deg |
| Joint / TCP speed, maximum | 0.59155 rad/s / 0.23156 m/s |
| Instantaneous simulated joint acceleration, maximum | 0.78094 rad/s² |
| Minimum self / ball / environment gap | 8.1805 / 27.1740 / 143.0696 mm |
| Forbidden contacts / simulator warnings | 0 / 0 |
| TCP height at top / finish | 673.3 / 701.2 mm |

[Numerical metrics](results/final/simulation_metrics.json) · [Uncertainty audit](results/final/research_audit.json) · [Candidate comparison](results/research/candidate_comparison.json) · [Before/after metrics](results/final/comparison.md)

The self gap is only slightly above the 8 mm project gate. Assumed uncertainty gives 6.1584 mm; neither number establishes physical clearance.

## Project structure

```text
lab2/
  lite6lab/                 FK, trajectory, simulation, SDK, logging and analysis
  tests/                   Kinematics, trajectory and hardware-fault regressions
  docs/                    Physical guide, quick start, API review and verification
  report/main.tex          Academic report; figures/ contains original plots/renders
  results/final/           Frozen reference, numerical evidence and final GIFs
  results/research/        Candidate data for reproduction
  results/baseline_*/      Historical comparisons with integrity manifests
  robot_lab.py             Diagnostics, progressive motion, IK and export CLI
  run_lab.py               Simulation/research pipeline and servo dry-run
  prepare_lab.py           Offline laptop readiness check
  setup_lab.ps1            Reproducible Windows setup
  fetch_model.py           Checksum-verified upstream model retrieval
  *.template.json          Intentionally incomplete measured configuration
```

## Install and check (Windows PowerShell)

Open the repository root, **robotics_labs**, in VS Code. Use CPython **3.12** and the separate Lab 2 environment. Existing users can run the readiness check immediately.

For a **new Windows clone**, use sparse checkout to avoid Lab 1's historical `aux.py` filename (reserved on Windows; Lab 1 history is preserved):

```powershell
git clone --no-checkout https://github.com/franciscomariquitos/robotics_labs.git
Set-Location robotics_labs
git -c core.protectNTFS=false sparse-checkout set lab2
git -c core.protectNTFS=false checkout main
```

The command-scoped setting lets Git read the historical index entry; sparse checkout keeps Lab 1 out of the Windows working tree. No global Git setting is changed.

```powershell
# New clone or dependency repair; creates lab2/.venv only when missing.
powershell -ExecutionPolicy Bypass -File .\lab2\setup_lab.ps1

# Existing laptop: offline checks.
& .\lab2\.venv\Scripts\python.exe .\lab2\prepare_lab.py --render
& .\lab2\.venv\Scripts\python.exe -m unittest discover -s lab2/tests -v
```

The dependency lock includes `xarm-python-sdk==1.18.4`. Assets are fetched at a pinned revision and verified. Environments, caches, local measurements and supplied reference media are excluded from Git. See [publication and provenance](docs/PROVENANCE.md).

## Reproduce and inspect

```powershell
# Validate existing numerical evidence and animations.
& .\lab2\.venv\Scripts\python.exe .\lab2\verify_outputs.py

# Offline hardware planning; choose a new output filename each time.
& .\lab2\.venv\Scripts\python.exe .\lab2\robot_lab.py swing --end-s 2 --output .\lab2\results\physical\segment-plan.json
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py dry-run

# Optional reproduction: overwrites derived simulation outputs.
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py simulate
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py figures --animation
& .\lab2\.venv\Scripts\python.exe .\lab2\run_lab.py report
```

Use the saved evidence for tomorrow. `search` and `all --animation` repeat research selection and are unnecessary for preparation. `simulate` reruns the selected reference without optimization. A deliberate new numerical run can invalidate frozen hashes and requires a new reviewed baseline. GIFs use actual simulated states and real-time playback.

## Physical integration

`robot_lab.py diagnose` is offline by default. With `--connect --ip ...` it only reads identity, firmware, angles, TCP pose, state, mode and faults, then disconnects. It cannot enable motors, clear errors, set mode/state or move.

Motion requires measured configuration, model/path checks, fresh preflight, `--connect --execute`, and typed `MOVE <serial>` confirmation. Initial jogs also require the actual reviewed starting angles and an approved displacement. There is no automatic home, approach, return, fault clearance or restart. Logs survive partial failures.

Mode-0 rehearsals use built-in joint movements with bounded speed/acceleration, no blending, and one outstanding command. They stop at waypoints and **do not reproduce the baseline time law**. The historical 100 Hz servo plan remains available for study; live streaming is disabled because timing, firmware behavior and independent stopping are unqualified. [UFACTORY's servo guide](https://docs.supportarticle.ufactory.cc/support_articles/developer/ufactory-servo-mode-guide.html) advises a real-time Linux setup and discourages Windows for this mode.

Task 4 queries do not move the arm. Records contain raw return codes, poses, solutions, timestamps, calibration and stationary measurements. Analysis exports JSON, CSV and a labelled error plot. A controller IK solution is not a physical tracking measurement.

Follow the [physical laboratory guide](docs/PHYSICAL_LAB_GUIDE.md) and [quick start](docs/TOMORROW_QUICKSTART.md), including the instructor's emergency-stop procedure.

## Limits and remaining work

- Displayed motion and tracking results are simulated. No physical test was performed during preparation.
- Actual frames, payload, gripper, mounting and obstacles must match the reviewed configuration. Differences block rehearsal pending revalidation.
- Collision checks sample nominal geometry; they do not prove continuous collision avoidance. No club, grasped payload or ball impact is modelled.
- Mode-0 interpolation and reduced limits need controller verification. Exact timed execution needs separate servo commissioning; Windows/WSL is not presumed real time.
- Controller IK, physical tracking and report measurement placeholders are pending. Self-contained Overleaf source and figures are supplied; local PDF compilation needs a LaTeX toolchain.

## References

- [Lite 6 manual](https://docs.lite6.ufactory.cc/) and [safety instructions](https://docs.lite6.ufactory.cc/1.safety.html).
- [Official Python SDK](https://github.com/xArm-Developer/xArm-Python-SDK), [API documentation](https://github.com/xArm-Developer/xArm-Python-SDK/blob/master/doc/api/xarm_api.md) and [return codes](https://github.com/xArm-Developer/xArm-Python-SDK/blob/master/doc/api/xarm_api_code.md).
- [Controller states and modes](https://docs.supportarticle.ufactory.cc/support_articles/developer/robot-state-and-mode-explanation.html).
- [Pinned Menagerie model](https://github.com/google-deepmind/mujoco_menagerie/tree/b0655057a9df2abe39ea7fc989914ba6f248301c/ufactory_lite6); its BSD-3-Clause licence is fetched with the assets.
- [Research attribution](REFERENCE_ANALYSIS.md); source videos and extracted imagery remain local.
