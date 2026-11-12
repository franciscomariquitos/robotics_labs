# SDK execution review

**Positive-acceleration correction, 11 November 2026:** the nearly constant
19.837 s candidate was rejected. Use the
[current bench guide](../ENSAIO_20261112.md): the saved-cap candidate is now
16.040 s; a conditional higher-joint-limit study completed dynamics in 7.667 s
with 0.4860 m/s peak TCP and positive measured model downswing acceleration.
The fast study does not fit the saved 0.64 rad/s / 1 rad/s² configuration.
Both adapters reject incompatible candidates before connecting. Linux servo
may validate reviewed joint limits within manufacturer ranges, with mandatory
live controller/reduced-mode readback; mode-0 defaults are preserved. No limit
or operator flag is changed automatically. Native review now also requires
positive tangential acceleration, rather than merely no speed drop.

The following paragraphs describe earlier workflows and results.

**Earlier golf workflow, 11 November 2026:** use the
[two-option bench guide](../ENSAIO_20261112.md). The current 19.837 s reference
has increasing TCP speed throughout the downswing, peaking at virtual-ball
passage. Saved dynamics passed. `buffered_golf_session.py` provides the mode-0
Windows path; its Docker rehearsal completed but failed the new phase criterion.
`linux_golf_session.py` provides a separate conditional Linux PREEMPT_RT mode-1
path with timing qualification, exact-table review and actual feedback guards.
It has mock tests, not hardware commissioning. Physical execution requires a
fresh matching assigned-controller review and the existing operator/preflight
checks. The 12.703 s candidate below is historical and fails the requested
no-braking downswing. The Docker-only worker still refuses physical controllers;
it is not the Linux RT entry point.

**Latest Docker-only continuous candidate, 11 November 2026:** a monotonic C2
time change preserves the approved path and reduces the modeled duration to
12.703 s within 0.64 rad/s, 1 rad/s² and 0.5 m/s TCP. A fresh dynamics run
passed with 0.37965 m/s TCP and 0.2311 mm maximum tracking error. A Linux worker
inside the isolated Docker controller sent 1,272 mode-1 targets and recorded
12.666 s of detectable motion. Raw target dynamic spikes still fail review.
That completed trial also contained a 1.365 ms command interval; a stricter
5–20 ms interval guard was added. The subsequent trial aborted after 9 sends
on a >10 ms deadline miss. Mode-1 physical execution remains uncommissioned;
the new worker refuses physical controllers. See the
[current evidence and timing limitations](../experiments/docker_virtual/20261111-continuous-timing/README.md).
The older mode-0 experiments below are historical comparisons.

**Docker review, 11 November 2026:** absence of intermediate stops did not
establish uniform speed. The 28.54 s profile had 48 pronounced interior speed
peaks. The experimental `continuous_smooth_adaptive` profile uses wider native
blends and lower command velocity/acceleration; its 34.24 s capture reduced
that count to 3. **TCP limit correction:** Lite6's maximum is 0.5 m/s, not
0.25 m/s. The saved 34.24 s trace passes TCP at that limit (0.2973 m/s from
target velocities; 0.4794 m/s from position differences). Joint speed,
joint acceleration and sampling still fail. See the
[corrected evaluation](../experiments/docker_virtual/20261111-tcp-limit-correction/README.md),
the [evidence and videos](../experiments/docker_virtual/20261111-smooth/README.md)
and [current bench guide](../ENSAIO_20261112.md). Mode-1 streaming remains uncommissioned.

**Current continuous workflow, 6 November 2026:**
[CONTINUOUS_EXECUTION.md](CONTINUOUS_EXECUTION.md) supersedes the stopped
rehearsal as the normal swing executor. It uses positive-radius native joint
blends, preloads the complete queue during an owned stationary pause, and
resumes once after all acknowledgements. Native trace review and measured
fluidity acceptance are required. The mode-1 streaming restriction below
remains unchanged; this is a separate buffered mode-0 implementation.

The statements below about never issuing state 0 describe the historical
stopped tools. The new workflow uses it only to resume its own fault-free
pause; it does not recover preexisting pauses/stops/faults.

Reviewed 4 November 2026 against the installed **xarm-python-sdk 1.18.4** wrapper/core source and the [official API](https://github.com/xArm-Developer/xArm-Python-SDK/blob/master/doc/api/xarm_api.md). Firmware version is unknown until the first diagnostic. Import and disconnected construction were checked with sockets blocked.

**Connection side effect found and guarded:** SDK 1.18.4's `Base._check_version(is_first=True)` can call `clean_warn()` automatically. `sdk_guard.py` replaces fault-clear methods on that one disconnected SDK instance before connection, returning non-success codes without transmitting a clear command. The guard stays installed through the session and logs suppressed calls. It uses the SDK implementation handle, so it enforces the exact inspected SDK version. A regression invokes the installed version-check code with an active warning and a fake transport, proving the warning remains and no transport command is sent. The version-handshake loop is also bounded at query boundaries, including repeated empty responses. SDK socket timeouts are separate; none of this is a hardware watchdog.

| Use | API and mode | Timing and queue behavior |
| --- | --- | --- |
| First joint test / rehearsal | `set_servo_angle(angle=[six radians], speed=..., mvacc=..., is_radian=True, relative=False, radius=-1, wait=False)` in mode 0 | Built-in controller joint interpolation; explicit rad/s and rad/s²; negative radius disables blending |
| Historical timed draft | `set_servo_angle_j(angles, is_radian=True)` in mode 1 | Latest target wins; speed/acceleration arguments are reserved; external cadence supplies trajectory timing |
| Task 4 | `get_inverse_kinematics(pose, input_is_radian=True, return_is_radian=True)` | Query only; XYZ in mm, orientation/joints in radians; result valid only for code zero |
| Secondary stop | `set_state(4)` | Stop request; network/SDK may fail to deliver it; physical E-stop is primary |

## Mode 0 workflow

`lab.cmd` (backed by `golf.py`) is the single supported laboratory entry point. It samples the frozen reference (or the reviewed genuine controller-IK interpolation), subdividing to <=1 degree between consecutive targets. Offline checks cover all nominal interpolated segments at <=0.001 rad sampling, joint bounds, an 8 mm collision margin and a conservative Jacobian TCP speed bound. A simple rest-to-rest triangular/trapezoidal estimate is reported; real jerk constraints, controller scheduling, 50 ms feedback polling and settling add time.

The code sends one unblended command and polls until state 2, queue count zero and <=0.001 rad target error persist for three samples. Only then is the next target submitted. There is no command backlog and no catch-up burst. This intentionally produces a stopped **rehearsal**, not Task 2's continuous timing. All intermediate points are visited as targets; sampled joint interpolation is still a modelling assumption to verify physically.

Live preflight checks serial, six-axis type 9, simulation flag, exact firmware and SDK version, active TCP/world offset/payload, ready mode/state, empty queue, actual joint/TCP pose, start mismatch, controller minimum/maximum limits and reduced-mode readback. A 5 mm / 2 degree nominal-FK sanity bound detects gross frame errors; it is not a calibrated accuracy claim. The actual scene and firmware/API compatibility need instructor review IDs. No function automatically changes frame/payload/reduced settings or clears faults.

The user must opt in with `--connect --execute`, then type the connected serial in a separate confirmation. `--enable` permits a motor-enable call only after that confirmation and a second preflight. No automatic mode selection, `set_state(0)`, home, reset or approach occurs. Ready feedback is **2**, not 0. States 3/4/5 block initiation. The instructor handles readiness and recovery, even between successful stopped experiments.

All nonzero returns abort. Motion polling rejects faults, warnings, mode changes, unexpected states, disconnection, deviation from the reviewed joint-segment envelope and timeout. It catches Ctrl+C and requests stop. A successful final movement also requests stop. No return, retry or motor re-enable follows a failure. Telemetry is supervisory and cannot replace independent safety hardware or detect every between-sample event.

## Timed mode 1 remains uncommissioned

The archived academic baseline lasts **25.4671 s**. Its former 100 Hz dry-run schedule and runner were removed from the active project. Simulation compensation is never exported to the controller.

The [manufacturer servo guide](https://docs.supportarticle.ufactory.cc/support_articles/developer/ufactory-servo-mode-guide.html) specifies regularly interpolated targets and recommends 50–200 Hz operation on real-time Linux. Windows scheduling and round-trip reads do not establish those guarantees. `hardware.run_motion(..., execute=True)` therefore rejects live streaming before connection. The legacy `stream` function is retained for mock regression, not a supported laboratory command.

Exact timed execution needs: measured firmware behavior; approved reduced/acceleration/jerk constraints; a qualified host/network; validated interpolation and tracking at the selected rate; start and full-path reviews; and an independent response to host/network failure. Re-enabling that path requires a separately reviewed implementation and physical qualification. No flag in the quick start bypasses this limitation. WSL is not presumed to supply real-time scheduling.

## Task 4 interpretation

The acquisition uses the basic IK signature so it does not depend on `limited` or `ref_angles` features introduced for firmware >=2.7.103. Branch continuity is assessed afterward; a discontinuous result blocks motion rather than being silently unwrapped/repaired. The 208 full-pose requests cover the complete current reference. Each request logs raw codes, returned protocol slots, validated six-joint values and stationary measured feedback. A failed request remains visible; a transport/interrupt failure retains partial data.

Nominal-DH FK reconstructs each valid solution using explicitly recorded base/tool transforms. Position errors are Euclidean norms; orientation errors are principal rotation-vector norms. Do not merge simulation-only and controller records. Requested pose vs reconstructed controller IK is an algorithm/model comparison; requested pose vs measured physical TCP during motion is a different experiment.

Official references: [SDK code table](https://github.com/xArm-Developer/xArm-Python-SDK/blob/master/doc/api/xarm_api_code.md), [states/modes](https://docs.supportarticle.ufactory.cc/support_articles/developer/robot-state-and-mode-explanation.html), [report transport](https://docs.supportarticle.ufactory.cc/support_articles/developer/firmware/data-description-of-tcp-port.html).
