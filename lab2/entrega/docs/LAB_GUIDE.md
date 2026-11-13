# Lab guide

Run commands from the submission folder using CPython 3.12. On the current
workspace, replace `python` with `& ..\.venv\Scripts\python.exe` if the shared
environment is not activated.

## Before a controller session

1. Run `python main.py check` offline.
2. Copy `data/config.template.json` to `data/config.local.json` on a new PC.
3. Confirm its IP, robot identity, firmware, mounting, TCP, payload/CoG and
   configured limits against the actual bench. The template is not a live
   authorization. Keep a verified existing local configuration on this PC.
4. Read state without movement:

```powershell
python main.py diagnose --connect
```

The software does not silently switch Studio between Real and Sim, clear
faults, change payload/TCP or enable motors. Its ready preparation only handles
an empty, fault-free, correctly configured real controller.

## Native Sim capture

Select **Sim** in Studio, then:

```powershell
python main.py record-sim --connect --execute
```

This prepares the simulated address, captures the same native queue and saves
the result under `results/docker/`. A newly accepted capture becomes the
default review. The existing review remains selected if acquisition fails.
`docker/` also contains the reported native controller Sim evidence; this
directory does not imply that every file came from a local Docker container.
The original `source` and robot identity fields distinguish their provenance.

## Physical execution

Select **Real** in Studio and check the physical setup locally. To repeat the
selected queue with its matching review:

```powershell
python main.py run --connect --execute --prepare-ready
```

`--prepare-ready` requests Ready only when the real controller is stopped,
fault-free and has an empty queue. It sends no motion during preparation.
The executor then rebuilds the approach from actual starting joints, verifies
the matching review, admits the 60 commands during the stationary hold and
resumes once. The initial 12 s stationary hold is outside the swing timebase.
There are no added intermediate settling waits between swing targets.

Results and the JSONL journal go to `results/physical/`. Failed attempts retain
their journal. No automatic retry or fault recovery follows a rejected run.

To override a measured configuration or review explicitly:

```powershell
python main.py run --connect --execute --prepare-ready --config data/config.local.json --review results/docker/candidato-sim-20261112-160027-489.json
```

## Analysis and figures

```powershell
python main.py figures
python main.py figures --elev 30 --azim -80
python main.py analyze --record results/physical/candidato-real-20261112-160404-610.jsonl --output results/physical/analysis
```

Close old figure windows before reopening an updated viewer. The 3D window is
figure 01; figure 02 contains ordinary 2D time plots. Use the Camera 3D sliders
if dragging is captured by the toolbar. Press S in the graph to export the
current view without overwriting the report originals.

## Built-in IK

```powershell
# Prepare requests offline.
python main.py ik --output results/ik/requests.json

# Acquire from the verified loopback virtual Docker controller; no motion.
python main.py ik --docker --connect --output results/docker/ik-new

# Analyze a saved genuine acquisition offline.
python main.py ik --record path/to/record.json --output results/ik/analysis
```

`results/ik/controller-ik.zip` contains the 510 genuine responses used in Task 4,
their stationary readbacks and SHA-256 hashes. Its source is a Docker virtual
controller running firmware v2.4.0, distinct from the v2.7.1 physical trials.
Unseeded IK solutions switch branches once in the follow-through and are not
used as the physical command queue.

## Submission verification

The delivered acceptance check is intentionally short. It checks the selected
data/model integrity, saved joint values and derivatives, native command digest
and independent Jacobian. It does not connect or certify a physical setup.
The extensive old test suite, alternative trajectories and research entry
points are outside the submission.
