# Robotics Lab 2

The compact professor submission is [entrega/](entrega/README.md).
Its entry point is `entrega/main.py`; the single selected path, time law and
60-command controller plan are under `entrega/data/`.

- `entrega/`: runnable submission, selected evidence and report.
- `research/`: historical code/tests, studies and figure-generation tools, outside the submission.
- `.venv/`: existing shared local Python environment.

From `entrega/`, use `& ..\.venv\Scripts\python.exe main.py check` for the short offline check,
or `main.py figures` for the rotatable view. See [the lab guide](entrega/docs/LAB_GUIDE.md)
for controller commands. The cleanup preserves the selected trajectory and native command identity.
