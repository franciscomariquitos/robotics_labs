# Fast mode-0 swing and automatic approach

**Historical stopped rehearsal only.** Mandatory physical fluency is now
handled by [continuous buffered execution](CONTINUOUS_EXECUTION.md) through
`lab.cmd plan/run`; the launcher does not use this stopped executor. Follow
[START_HERE.md](../START_HERE.md). The low-level `swing-fast` command remains
available for explicitly selected historical rehearsal work.

The approved reference retains every authored phase knot plus five uniform
reference samples. If a direct approach fails only the clearance gate, it
may first move J5 halfway toward its address angle and then approach the
address. Both complete segments must pass the unchanged checks and total
budget; otherwise the plan remains rejected. The original direct audit,
selected route and actual approach targets are logged and shown before
operator confirmation. The historical reference keeps its direct approach.

`robot_lab.py swing-fast` reads the real joint angles, plans the approach to
the address posture, checks every nominal approach/swing segment, completes
the approach, and then runs a sparse approximation of the frozen swing. It
uses a small number of native controller joint moves, with no one-degree
rehearsal subdivision, home/reset, blending or Windows servo stream.

The desired swing duration defaults to 25 seconds. Approach and swing share
a 30-second software execution budget, including a one-second planning
reserve. The swing target can shorten to 20 seconds to accommodate the
approach. A plan that cannot fit under the configured limits is rejected;
the program does not silently raise those limits. Trapezoidal times are
ideal estimates: controller jerk/dwell and communication add time. Timing
is not physically qualified. Expiry requests a software stop; it is not
an independent real-time stopping guarantee.

The path differs from the full continuous simulation reference. Each sparse
joint segment is checked against the 8 mm nominal clearance gate, joint
limits and a directional TCP speed bound for synchronized joint interpolation.
Controller interpolation, mounting, tool, scene, payload and stopping behavior
still need on-site review. An unsafe initial pose is rejected; automatic
approach cannot guarantee a route from every possible configuration.

Offline, supply the actual six angles in degrees:

```powershell
& .\lab2\.venv\Scripts\python.exe .\lab2\robot_lab.py swing-fast --start-deg 11.46 13.18 28.46 0 -35 0 --duration 25 --max-total-s 30 --output .\lab2\results\physical\fast-plan.json
```

Read-only planning from fresh controller feedback:

```powershell
& .\lab2\.venv\Scripts\python.exe .\lab2\robot_lab.py swing-fast --connect --ip 192.168.1.158 --output .\lab2\results\physical\fast-live-plan.jsonl
```

For motion, use a reviewed copy of `fast_session_config.template.json` with
real controller identity, TCP, payload and world-offset readback. The person
operating the robot supplies `operator_authorized`; a second person or
instructor is not required by this profile. Actual mounting, workspace,
E-stop, open-gripper and interpolation confirmations remain required. The
active controller TCP can be flange (identity transform) or the nominal
gripper point. Original narrow, open fingers are still assumed for geometry.
`T_flange_tcp` records the active SDK feedback frame, not a guessed payload
centre. The default candidate limits are 0.65 rad/s, 1 rad/s² and 0.25 m/s;
they require physical review and compatible reduced-mode readback. The slow
session profile and its limits are unchanged.

The fast profile uses joint commands in the robot base frame. Its
`reference_frame=robot_base` and identity `T_world_base` define that coordinate
choice; they do not claim a measured external-world calibration. It does not
require `calibration_id`, IK-frame verification or named review IDs, since no
controller IK or external target frame is used. The controller readback,
independent FK comparison and collision/limit checks remain active.

```powershell
& .\lab2\.venv\Scripts\python.exe .\lab2\robot_lab.py swing-fast --connect --execute --config .\lab2\fast_session_config.local.json --duration 25 --max-total-s 30 --output .\lab2\results\physical\fast-execution.jsonl
```

Connected execution ignores offline starting angles and always rebuilds from
fresh feedback. It verifies the start again after the existing `MOVE <serial>`
confirmation. The approach must settle before the first swing command. A
changed start, rejected path, fault, timeout, stale report or interrupted run
cannot automatically restart. No return is added after the finish; a later
invocation plans a new approach from the then-current measured pose.

After successful completion, the final target is settled in state 2 with an
empty queue. The program leaves that ready state unchanged so a later,
separately confirmed invocation can approach the address again. Errors,
interruptions and timeouts still request state 4 and never recover it
automatically. If an earlier version stopped after a successful run, prepare
the robot manually in UFACTORY Studio before retrying; this update does not
clear an existing stop or fault.
