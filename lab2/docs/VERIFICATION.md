# Offline verification — 4 November 2026

No physical robot was connected, enabled or moved. Controller IK data remain pending.

[Machine-readable verification](offline_verification.json) records the checks and package versions.

- **83 regression tests passed**, including original Task 1/Task 2 tests and strict fake-controller cases. [Complete test output](test_results.txt).
- A fresh Windows sparse checkout passed the documented `setup_lab.ps1` installation with its own newly created CPython 3.12 environment, then all 83 tests. All 31 model assets were downloaded afresh and verified; package consistency, rendering, document/hash checks and disconnected diagnostic/IK/swing commands passed. The command-scoped Windows workaround is in the [installation instructions](../README.md#install-and-check-windows-powershell).
- CPython 3.12.10, pinned dependencies and SDK 1.18.4 pass readiness checks; `pip check` reports no broken requirements.
- SDK import and disconnected construction are verified with sockets blocked. Dry-run/diagnostic/IK defaults create no socket.
- MuJoCo stepping, offscreen rendering and all 31 pinned model files pass checks.
- The installed SDK version-check routine was exercised with a fake transport and an active warning: the per-instance guard preserves the warning and sends no clear command.
- Mock tests cover confirmation refusal, invalid identity/configuration, start mismatch, nonempty queue, reduced-mode mismatch, SDK clamping, faults/warnings, unexpected mode/state, disconnection, stale reports, socket/movement timeouts, keyboard interruption and failed software stop.
- The full simulation-reference rehearsal dry-run contains 1,020 unblended moves. Its 7,513 nominal segment samples have minimum clearance 8.180505 mm. Ideal stopped-motion estimate: 983.17 s, **before** feedback/settling, controller jerk and communication overhead. These are offline planning numbers, not controller measurements.

Current documentation links, GIF metadata, LaTeX citations/figure references and the read-only source allowlist are checked by `verify_preparation.py`. `verify_outputs.py` additionally audits rendered GIF frames against actual saved simulation states. A fresh full simulation was run in memory: every saved result array matched exactly, with no frozen outputs overwritten. Both current GIFs and the matched previous GIFs passed actual-state/pixel/framing checks. To reproduce these checks:

```powershell
& .\lab2\.venv\Scripts\python.exe .\lab2\prepare_lab.py --render
& .\lab2\.venv\Scripts\python.exe -m unittest discover -s lab2/tests -v
& .\lab2\.venv\Scripts\python.exe .\lab2\verify_preparation.py --simulate
& .\lab2\.venv\Scripts\python.exe .\lab2\verify_outputs.py
```

[Frozen baseline hashes](frozen_baseline.json) preserve Task 1, trajectory/simulation source and numerical/visual evidence. Historical baseline manifests are independently tested. Lab 1's local files and staged/unstaged diffs are checked against the pre-preparation snapshot when it exists; a fresh clone uses the public frozen manifest.

No local `pdflatex`, `latexmk` or `tectonic` toolchain was found. Static TeX checks do not claim PDF compilation. Upload `report/main.tex` and `report/figures/` to Overleaf with pdfLaTeX.

Physical firmware compatibility, calibration, collision environment, controller interpolation, real tracking, emergency behavior and IK accuracy require supervised laboratory validation. Exact timed servo streaming remains disabled.
