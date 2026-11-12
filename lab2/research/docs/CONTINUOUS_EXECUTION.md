# Mandatory continuous physical swing

`golf.py plan/run` routes to the internal continuous-swing command. There is no
fallback to the stopped executor. The selected 11.85 s MuJoCo configuration is
unchanged. A uniformly stretched 25 s reference respects the existing local
joint/TCP/acceleration caps and retains the relative phase rhythm. Native
controller execution is an approximation with its own measured timing.

## Native queue

**Controller finding, 10 November 2026:** on the observed Lite6 firmware 2.7.1,
commands acknowledged in an empty state-3 pause did not increase the cache
count. An active non-motion sleep task before the pause did permit admission.
When that task expired during pause, the cache count returned to zero. The
current protocol therefore starts a 12 s non-motion hold, confirms active state
1 and a stationary pose, then pauses. Admission and the single resume must
finish within 10 s of starting the hold. Every cache count is still checked;
the host never resumes an unverified or expired queue.

After resume the controller completes the remaining non-motion hold. Its
feedback is saved separately, before the swing time base begins. Stationary
startup time is excluded from the motion budget, as is stationary preloading.
The hold duration and admission protocol are included in the command digest;
older native reviews must be captured again. Simulation compatibility findings
alone do not qualify a physical swing.

The planner retains the authored phase knots and 257 uniformly spaced times,
removing exact duplicate targets. The current profile produces 265 commands.
Every intermediate target uses `wait=False` and a positive blending radius;
only the final target uses a negative radius to settle. Radius is in mm even
with `is_radian=True`. It is capped at 0.5 mm and one quarter of adjacent TCP
chords. This is a candidate setting, not a bound on the whole robot's departure
from the nominal path.

The executor finishes its checked approach before the swing. Starting from
ready state 2 and an empty queue, it creates a stationary pause (state 3),
submits the whole swing and verifies every acknowledgement/queue count. It
then checks the stationary start, pause ownership and faults before a single
resume (state 0). The guarded connector already disables SDK pause/queue waits;
our admission loop is bounded. Queue rejection, state changes or timeout
discard the queue without starting. Existing stops/faults are not recovered.

This removes host per-target settling and queue starvation from normal swing
execution. It does not prove that an untested firmware has the expected
interpolation, queue semantics or timing. A controller experiment is required.
The host remains a supervisory monitor, not an independent safety watchdog.

## Reproduce the native path

Follow [START_HERE.md](../START_HERE.md). `record-studio` checks for a simulated
Lite6 on the reviewed controller, requires the simulated arm already at address,
and runs the same native queue. It never selects simulation mode or enables
motors. The command refuses physical mode, faults, changed starts and missing
queue acknowledgements. Settings in Studio can affect the real robot, so this
workflow leaves configuration untouched.

The recording is JSON with `source=UFACTORY_STUDIO_SIMULATION`, `robot_serial`,
`firmware_version`, `command_sha256`, `t_s` and `q_rad` (N by 6, SI units).
The companion JSONL records receiver timing windows and state/queue feedback.
The recorded times are host receive estimates, explicitly labelled; controller
timestamps are not invented. Poor timestamps, gaps or numerical derivatives
can cause rejection and require a better controller/Studio export.

Timing uses `time.perf_counter` because the validated Windows Python 3.12
`monotonic` clock has a 15.625 ms tick. Any failed capture with measurements
also saves an explicitly unqualified `.partial.json` after requesting STOP.
Simulation-only `--diagnostic --capture-timeout-s 90` collects a longer trace
with a distinct source that the native-review loader rejects. It does not
extend physical execution or the normal review's duration limits. See
[next-session instructions](physical_lab/NEXT_SESSION.md) for the observed
timeout, offline report and diagnostic procedure.

`--review` also accepts a genuine trace labelled
`PHYSICAL_CONTROLLER_FEEDBACK`. MuJoCo output and synthetic fixtures are not
accepted as native-controller evidence. Software can verify contents and hashes,
but cannot authenticate a hand-labelled file's origin.

The review must match the exact native command digest, firmware and robot
identity. The digest includes all six-axis targets, speed/acceleration settings,
radii, source times, address, duration and ball. It remains constant across
different safe approaches because the swing duration is never shortened to
fit an approach. An explicit insufficient total budget is rejected.

Review checks require at least 101 samples, <=20 ms gaps, both endpoints,
ordered traversal near the reference, configured joint/TCP speed and joint
acceleration limits, >=5 degree joint margins, no forbidden contact and >=8 mm
nominal model clearance. Joint interpolants between trace samples are also
checked at <=0.002 rad increments. These remain sampled nominal geometry checks.

## Mandatory acceptance

The measured motion is checked against both the nominal path tube and reviewed
native trace. The cache count excludes the active command: zero cached targets
while state 1 is still executing is monitored until the active target finishes.
An idle empty queue before the final pose, unexpected idle state or fault
aborts the run. Final arrival is followed by a separate sampled fluidity test:
an interior standstill of >=150 ms at joint-speed norm below 0.005 rad/s fails.
The first/last 5 percent are excluded for start/stop ramps; instantaneous
reversals are allowed. Feedback gaps above 100 ms also fail the runtime test.
These are explicit project acceptance thresholds, not manufacturer guarantees.

`completed_continuous_swing` is recorded only after that acceptance passes.
No physical execution, native trace or hardware fluidity success has been
obtained in this development session. Unit tests use clearly scoped synthetic
protocol fixtures; they are not exported as real controller evidence.

## Primary references

- [UFACTORY motion characteristics](https://github.com/xArm-Developer/ufactory_docs/blob/main/en/user_manual/ufactoryStudio/8.motion_characteristics.md): continuous joint motion uses buffered commands with `wait=False` and `radius>=0`; positive radius provides an arc transition, while a negative radius stops at the point.
- [Controller states](https://docs.ufactory.cc/user_manual/ufactoryStudio/10.motion_mode_and_state.html) and [buffer state protocol](https://docs.api.ufactory.cc/private_modbus_tcp/p08-system-state-11-20.html): pause/resume and buffer-count semantics.
- [Studio real/simulation selection](https://docs.ufactory.cc/user_manual/ufactoryStudio/4.live_control.html): simulated motion leaves the physical robot stationary, but settings still apply to the real controller.
- [Manufacturer servo guide](https://docs.supportarticle.ufactory.cc/support_articles/developer/ufactory-servo-mode-guide.html): mode 1 is unbuffered and needs regular high-rate targets. The historical live mode-1 path remains disabled; this implementation uses native buffered mode 0.

Installed SDK 1.18.4 was also inspected: `set_servo_angle` dispatches nonnegative
radii to `move_jointb` without converting the radius with the angle units.
Firmware below 1.5.20 is explicitly rejected: the SDK would otherwise fall
back to ordinary stopped joint motion. The original 167-test suite is retained;
the academic task interface has additional tests recorded in validation.json.
