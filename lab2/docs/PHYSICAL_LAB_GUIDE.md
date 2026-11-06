# Physical laboratory guide — 5 November 2026

**Baseline commissioning procedure.** For the selected continuous swing,
follow [START_HERE.md](../START_HERE.md) and the
[continuous executor procedure](CONTINUOUS_EXECUTION.md). The stopped
rehearsals below document the earlier workflow. Its physical result is
recorded in the [5 November session summary](../results/hardware_session_20261105.json).

Use native Windows PowerShell in the repository root. **No controller connection or physical test was performed during preparation.** The instructor controls authorization, the work area and emergency recovery.

| Evidence level | What it covers |
| --- | --- |
| Verified offline | Pinned imports, disconnected SDK construction, numeric checks, model rendering, CLI parsing and saved trajectory integrity |
| Mocks only | Diagnostics, live preflight, motion confirmation, fault/timeout/disconnection/interrupt handling and data export |
| Requires robot | Network, exact firmware behavior, readback, reduced settings, IK frame semantics, interpolation and measured accuracy |
| Requires instructor | Power/enable, TCP/payload/safety settings, any motion, approach, return and recovery after a stop |

## 1. Laptop and robot preparation

Open `C:\Users\fmari\OneDrive\Desktop\ist\rob\robotics_labs` in VS Code. Keep another process from controlling the robot: the assignment allows one laptop at a time.

```powershell
. .\lab2\.venv\Scripts\Activate.ps1
python .\lab2\prepare_lab.py --render
python -m unittest discover -s lab2/tests -v
```

If activation is blocked by local PowerShell policy, call `& .\lab2\.venv\Scripts\python.exe` instead of `python`. For a new clone, run `powershell -ExecutionPolicy Bypass -File .\lab2\setup_lab.ps1` while internet access is available. This installs the pinned lock and retrieves checksum-verified model assets. Do not reuse Lab 1's WSL environment.

Ask the instructor to inspect mounting, power supply, connectors, gripper and emergency-stop wiring before power-on. Follow the manufacturer's sequence and local procedure; do not plug/unplug arm power cables while energized. Enabling motors is a separate authorized operation. See [installation](https://docs.lite6.ufactory.cc/2.hardware_installation.html).

## 2. Establish the network, then perform the first read-only test

Obtain the robot's current IP, subnet mask/prefix and an unused laptop address from the instructor or approved controller configuration. Confirm the physical serial label. Do not assume an address from old example scripts or reset the robot network.

Connect Ethernet to the robot LAN interface. Inspect Windows adapters:

```powershell
Get-NetAdapter
Get-NetIPConfiguration
ipconfig /all
```

Open Windows **Settings → Network & internet → Ethernet → IP assignment → Edit**. If the lab uses static addressing, enter the assigned laptop IPv4 address and subnet mask; use a gateway/DNS only if supplied by the lab. The laptop and robot need distinct addresses on the same subnet. Record the previous adapter settings and restore them afterward. Prefer this visible setup to scripts that replace adapter addresses. Resolve conflicting VPN/routes with lab staff; do not disable firewalls globally.

```powershell
$env:LITE6_IP = Read-Host 'Instructor-confirmed robot IPv4 address'
Test-Connection -ComputerName $env:LITE6_IP -Count 3
Test-NetConnection -ComputerName $env:LITE6_IP -Port 502
Test-NetConnection -ComputerName $env:LITE6_IP -Port 30002
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
python .\lab2\robot_lab.py diagnose --connect --ip $env:LITE6_IP --output ".\lab2\results\physical\$stamp-diagnostic.jsonl"
```

These checks and this diagnostic are the **first physical-laboratory software test**. Port 502 is the installed SDK's control transport; 30002 supplies the rich report. Ping may be blocked while TCP is available. No broad network scanning is needed.

The diagnostic prints SDK/firmware versions, serial, axis/type, connection state, measured joints in radians, measured TCP in mm/radians, operating mode/state, warnings/errors, TCP/world offsets, payload and advertised joint speed/acceleration ranges. It only calls getters and disconnects in `finally`. Failed reads return a nonzero exit status with a log. `--connect` is required; `diagnose` alone creates no socket.

Use this guarded entry point: the installed SDK can otherwise clear a warning during connection. The project prevents that automatic clear and records any suppressed attempt. A disconnected or stale rich report also blocks further operation. See the [SDK guard review](SDK_EXECUTION.md).

Compare serial and device type (Lite 6 is six axes, SDK device type 9). A successful connection does not authorize motion. Preserve warning/error codes for the instructor; the diagnostic never clears them.

## 3. Measure and review configuration

```powershell
Copy-Item .\lab2\session_config.template.json .\lab2\session_config.local.json
```

Copy once; do not overwrite a completed local configuration. Edit the local file using diagnostic readback and instructor measurements. Templates deliberately fail until completed.

| Fields | Required evidence |
| --- | --- |
| `robot_ip`, `robot_serial`, `firmware_version`, `sdk_version` | Exact IP/identity/version; prepared SDK is 1.18.4 |
| `calibration_id`, `frame_validation_id`, `firmware_compatibility_review_id` | Dated notes identifying who verified calibration, units, firmware/API support |
| `T_world_base`, `T_flange_tcp` | Measured homogeneous transforms, translation in metres; never infer TCP from payload centre |
| `controller_world_offset_mm_rad` | Controller readback; current adapter requires reviewed zero offset and never resets it |
| `ik_pose_frame`, `ik_frame_verified` | Determine whether controller IK expects flange or active TCP; verify using controller FK/known poses without motion |
| `gripper_variant`, `payload_kg`, `payload_cog_mm` | Actual narrow gripper, tool-inclusive mass and centre of gravity; no extra club/payload |
| Review booleans, `physical_review_id` | Complete the checklist below, with instructor identification and date |
| Speed/acceleration/timeout | Instructor-approved values, within returned controller ranges; suggested software caps are not manufacturer certification |

The nominal scene assumes identity world/base, a TCP translation `[0,0,0.0811]` m with no rotation, open fingers at the model opening, a horizontal support at base z=0, and a fixed virtual ball. Motion fails if the recorded transforms differ. **Do not write assumed values merely to pass checks.** A different real tool/scene requires model and path revalidation. Diagnostics and Task 4 can still provide useful read-only evidence.

The proposed initial values are 0.01 rad/s joint speed (about 0.573 deg/s), 0.02 rad/s² joint acceleration, 0.025 m/s TCP cap and a 30 s movement timeout. Have the instructor validate these against actual firmware, current pose and lab rules. If the controller's minimum exceeds a proposed value, the code rejects the command instead of silently accepting clamping. It does not raise limits automatically.

Before motion, the instructor must establish mode 0, feedback state 2, an empty command queue and suitable reduced mode in Studio. Reduced speed readback must be no higher than the approved local limits. Configuration changes and stopped-state recovery remain manual. The program never clears faults or calls `set_state(0)`.

## 4. Manual checklist before every motion authorization

- [ ] Correct physical arm/serial, mounting stable, cables clear throughout the **whole** path.
- [ ] Correct gripper, opening, TCP, payload and world/base frames; no held object or unmodelled attachment.
- [ ] Actual table, fixtures, people and obstacles assessed; model clearance alone is insufficient.
- [ ] Physical emergency-stop location and operator agreed; reach does not require entering the envelope.
- [ ] Everyone outside the assessed work envelope; another control program cannot issue commands.
- [ ] Instructor approves the actual start pose, direction, increment, speed, acceleration and stopping behavior.
- [ ] Initial single-joint or subsequent two-joint test justified; zero/home is **not** presumed safe.
- [ ] Controller firmware, reduced settings and mode-0 interpolation reviewed; configuration records the approval.

Manufacturer [safety instructions](https://docs.lite6.ufactory.cc/1.safety.html) apply. A checkbox is a record of a completed physical review, not a substitute for it.

## 5. First movement: one small joint increment

Read the current configuration again with `diagnose`. Convert the reported six `q_measured_rad` values to degrees or use Studio's degree display. Supply the **actual** reviewed start, not the simulated address. The six entries below are obtained interactively; enter decimals separated by spaces.

```powershell
$start = (Read-Host 'Six measured joint angles in degrees').Split(' ', [System.StringSplitOptions]::RemoveEmptyEntries)
$delta = (Read-Host 'Six instructor-approved increments in degrees; initially only one nonzero').Split(' ', [System.StringSplitOptions]::RemoveEmptyEntries)
$cfg = '.\lab2\session_config.local.json'
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
python .\lab2\robot_lab.py jog --config $cfg --start-deg $start --delta-deg $delta --output ".\lab2\results\physical\$stamp-jog-plan.json"
python .\lab2\robot_lab.py jog --config $cfg --start-deg $start --delta-deg $delta --connect --execute --enable --output ".\lab2\results\physical\$stamp-jog.jsonl"
```

The first command is offline. The second repeats checks against the connected robot, displays its serial and intended movement, and asks for **`MOVE <actual serial>`**. Only then can `--enable` call `motion_enable(True)`. Omit `--enable` if the instructor has already enabled the robot. Feedback state 4/5, faults, a start mismatch over 0.002 rad, nonempty queue or unverified reduced settings block execution before any enable/move.

The software accepts at most one degree per joint and at most two changed joints, but these are upper software bounds, **not an approved physical displacement**. Start with a smaller instructor-chosen value and one joint. Nominal intermediate configurations are checked at <=0.001 rad increments against an 8 mm clearance gate.

The SDK receives a full six-angle absolute target with explicit radians, speed, acceleration and no blending. The program polls feedback, verifies settled angles, records TCP and independently checks Task 1 FK in preflight. It requests software stop (state 4) at the end. Observe the actual result before further work. Each subsequent attempt requires instructor-reviewed recovery to ready state and a fresh start reading/confirmation. There is no automatic return. An approved return is a **new** jog with newly measured start and reversed displacement after reviewing the return path. Repeat another joint only when justified; then consider a small two-joint test with the same process.

## 6. Task 4: query controller IK without motion

This can precede motion once identity, frames, payload and IK semantics are validated. It does not require enabling motors. Keep the arm stationary and fault-free during acquisition.

```powershell
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
python .\lab2\robot_lab.py ik --connect --config $cfg --output ".\lab2\results\physical\$stamp-ik.json"
python .\lab2\robot_lab.py analyze-ik --record ".\lab2\results\physical\$stamp-ik.json" --output ".\lab2\results\physical\$stamp-ik-analysis"
```

The 208 requested full poses span all phases, including critical sampled times. Each IK call returns a code and joint solution; no motion call is used. Failed/unreachable solutions remain recorded and are excluded from error statistics, with missing/failed counts visible. Transport interruptions preserve partial records. An unsuccessful request is not retried with an unreviewed pose. Older firmware uses the basic IK signature; this workflow does not rely on the newer `ref_angles`/`limited` features.

Outputs are `analysis.json`, `errors.csv` and `errors.png`. Errors compare `T_world_base × FK_nominal(q) × T_flange_tcp` with each requested world TCP pose. Orientation error uses the SO(3) rotation-vector norm, not componentwise Euler subtraction. Separate nominal model/calibration errors, active TCP/base errors, joint offsets, branch changes and numerical precision in the report. Do not label a reconstruction discrepancy as measured physical positioning accuracy.

## 7. Progressive swing rehearsal

1. Review both final GIFs and numeric clearance evidence. Run `verify_outputs.py` offline. Complete the single/two-joint checks first.
2. Acquire and analyze genuine controller IK for the current reference. Any failure, missing point, branch jump or pose/geometry violation blocks rehearsal.
3. Plan and physically review an approach from the **actual** pose to the segment start with the instructor. No automatic approach is supplied; the entire approach needs separate verification. Never use home/reset as a shortcut.
4. Dry-run a short initial segment (example reference interval 0–2 s; confirm the actual amount of movement in the output):

```powershell
$ik = '.\lab2\results\physical\REPLACE-WITH-GENUINE-ik.json'
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
python .\lab2\robot_lab.py swing --record $ik --config $cfg --start-s 0 --end-s 2 --output ".\lab2\results\physical\$stamp-swing-plan.json"
python .\lab2\robot_lab.py preflight --record $ik --config $cfg --start-s 0 --end-s 2 --connect --output ".\lab2\results\physical\$stamp-preflight.jsonl"
python .\lab2\robot_lab.py swing --record $ik --config $cfg --start-s 0 --end-s 2 --connect --execute --output ".\lab2\results\physical\$stamp-segment.jsonl"
```

5. Stop and inspect logs and observed motion. Review the whole next segment, its interpolation and its start; change `--start-s`/`--end-s` only after approval. A paused/failed experiment never resumes automatically.
6. After all portions and transitions have been assessed, omit `--end-s` for a complete **mode-0 low-speed rehearsal**, starting at reference time zero. The connected execution still requires genuine IK, preflight and typed confirmation. An endpoint alone does not certify the intervening path.
7. The original timed swing remains frozen at 25.4671 s in simulation. Mode-0 rehearsals stop at intermediate waypoints and have controller-defined timing. Exact timed mode-1 streaming is disabled until a separately commissioned host/controller/watchdog arrangement exists; do not use WSL as an assumed real-time fix. See [SDK review](SDK_EXECUTION.md).

## 8. Stop, recover and save evidence

**Use the physical emergency stop immediately for unexpected motion or danger.** Ctrl+C is a secondary request: the motion loop catches interruption, attempts `set_state(4)`, records the outcome and disconnects. A disconnected network cannot deliver a software stop. Closing a terminal or unplugging Ethernet is not a stopping method.

Every nonzero SDK return, controller warning/error, mode/state change, lost connection, segment-envelope violation or timeout aborts without retry/return. Stop failure is logged prominently. The physical E-stop remains the primary independent action. A final `disconnect` closes sockets; it does not certify that the robot stopped.

After a fault, timeout or stop: keep people clear, tell the instructor, preserve logs, identify the cause, read current state again, and review a new safe recovery. Only the instructor may reset the physical stop, clear a fault or restore readiness. These scripts do not do so. Shut down using the manufacturer's and lab's procedure; do not improvise power removal.

```powershell
# Select a completed or partial JSONL log; export without overwriting files.
python .\lab2\robot_lab.py export-log --record ".\lab2\results\physical\$stamp-segment.jsonl" --output ".\lab2\results\physical\$stamp-segment.csv"
```

JSONL records UTC timestamps, test identifier/mode, versions, commanded/measured joints, commanded FK TCP/measured TCP, elapsed time, codes and outcome. `null` means unavailable; it is never fabricated. Keep original JSON/JSONL, configuration, notes and any authorized lab photos together. Physical files and local addresses are ignored by Git; review and anonymize a selected evidence set before publishing later.

## Troubleshooting

| Symptom | Action |
| --- | --- |
| Import/readiness failure | Use Lab 2 Python; run `setup_lab.ps1`; inspect `pip check`; no motion until fixed |
| No connection/rich report | Verify supplied IP/subnet, cable, correct Ethernet adapter and ports; ask instructor before changing controller settings |
| SDK codes 1/2, negative code, state 3/4/5 | Preserve exact code and consult [SDK code table](https://github.com/xArm-Developer/xArm-Python-SDK/blob/master/doc/api/xarm_api_code.md); no automatic clear/reset |
| Ready-state error | Feedback 2 means ready; feedback 0 is not required. Instructor reviews mode/state and enabling |
| Start mismatch | Re-read actual joints and review approach; never increase tolerance to bypass |
| FK/TCP or payload mismatch | Check mm/radians, TCP vs flange, frame offsets, calibration and actual load |
| Clearance/reduced limit rejection | Reassess actual scene and manufacturer settings; do not bypass gates |
| Existing output file | Choose a new timestamp/name; original experiment evidence is protected |
| Mode-1 execution rejected | Expected: live servo streaming is uncommissioned; only documented progressive mode-0 tests are prepared |
