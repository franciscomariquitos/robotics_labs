# Robotics Lab 2 — Lite6 golf swing

One selected swing connects independent kinematics, trajectory design, MuJoCo
simulation, native SDK execution and built-in inverse-kinematics analysis.
The physical trials were performed without a ball; simulated impact and flight
are identified separately from measured robot joints.

**Read the [project overview and Mermaid diagram](entrega/README.md#project-map)
for the architecture, the four tasks and the main results.**

| Directory | Purpose |
|---|---|
| [entrega/](entrega/README.md) | Compact professor submission: runnable code, one selected trajectory, evidence and report. |
| `research/` | Studies, figure-generation tools and archived development code outside the submission. |
| `.venv/` | Existing shared local Python environment. |

From `entrega/`, run the short offline check or open the interactive figures:

```powershell
& ..\.venv\Scripts\python.exe main.py check
& ..\.venv\Scripts\python.exe main.py figures
```

For the experiment, see the [report](entrega/report/README.md). For controller
sessions, use the [lab guide](entrega/docs/LAB_GUIDE.md). The single mathematical
path, selected time law and 60-command native plan are under `entrega/data/`.
