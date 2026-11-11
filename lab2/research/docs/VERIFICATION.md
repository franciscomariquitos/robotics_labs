# Verification

Run from the repository root:

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
.\lab.cmd check --tests
& $py .\scripts\verify_outputs.py
```

Readiness checks validate CPython 3.12, pinned dependencies, all 31 model files,
disconnected SDK construction, selected-reference integrity, continuous planning
and offscreen rendering. Tests cover kinematics, curve continuity, approach
checks, queue admission, review binding, faults and standstill detection.
Mock results do not establish physical controller behavior.

`scripts/verify_outputs.py` checks the selected recorded states against the current
curve and independent FK, saved tracking/clearance metrics, GIF timing, every
archived report file, LaTeX citations/figures, public links and read-only diagnosis.
`--simulate` additionally repeats the selected simulation in memory and compares
all saved arrays without replacing any evidence. Reports stay in the ignored
`verification/` directory. Local PDF compilation requires a LaTeX toolchain.

The current nominal queue has 265 commands and zero intermediate settling
waits. Native-controller capture and the selected physical trial remain pending:
follow [the current procedure](../START_HERE.md) and
[continuous execution](CONTINUOUS_EXECUTION.md).
