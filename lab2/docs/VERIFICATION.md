# Offline verification

Publication check, 6 November 2026: **220 regression tests passed**. Pinned
packages, 31 model files, disconnected SDK construction, offscreen rendering,
the selected-reference manifest and continuous planning also passed.

The selected simulation, academic baseline and historical comparison inputs
have separate integrity checks. Run from the repository root:

```powershell
.\lab2\lab.cmd check --tests
& .\lab2\.venv\Scripts\python.exe .\lab2\verify_preparation.py
& .\lab2\.venv\Scripts\python.exe .\lab2\verify_outputs.py
```

The readiness check validates CPython 3.12, pinned packages, model hashes,
disconnected SDK construction, the selected reference, continuous planning
and offscreen rendering. `--tests` runs the numerical and mock-controller
regressions. Reports and test output are written to the ignored
`verification/` directory.

Regressions cover independent FK/Jacobian checks, trajectory continuity,
stored simulation metrics, approved-reference integrity, native queue
admission, review binding, simulated-only capture, faults and standstill
detection. Mock tests do not establish firmware behavior or physical accuracy.

`verify_preparation.py` checks current public Markdown links, LaTeX
citations/references/figures, read-only diagnosis and frozen evidence.
`verify_outputs.py` reconstructs saved numerical states and compares the
academic baseline GIFs with actual simulation states and camera framing.
Optional `verify_preparation.py --simulate` reruns the academic simulation in
memory and compares arrays without replacing the frozen outputs.

The current nominal continuous plan has 265 commands, zero intermediate
settling waits and a 25 s reference. Studio/controller capture and the selected
physical trial remain pending. See [continuous execution](CONTINUOUS_EXECUTION.md),
[the current laboratory procedure](../START_HERE.md) and
[the earlier measured session](../results/hardware_session_20261105.json).

The academic report remains supplied as LaTeX source. Local PDF compilation
requires a LaTeX toolchain; source/figure checks do not constitute compilation.
