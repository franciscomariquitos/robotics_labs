# Verification

Run from `entrega` in Windows PowerShell:

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
.\lab.cmd check --tests
& $py .\scripts\verify_outputs.py --simulate
```

Readiness checks validate CPython 3.12, pinned dependencies, all 31 model files,
disconnected SDK construction, selected-reference integrity, continuous planning
and offscreen rendering. Tests cover kinematics, curve continuity, approach
checks, queue admission, review binding, faults and standstill detection.
Mock results do not establish physical controller behavior.

`scripts/verify_outputs.py` checks the selected recorded states against the current
curve and independent FK, saved tracking/clearance metrics, GIF timing, every
retained historical input, current report figures/PDF, public links and read-only diagnosis.
`--simulate` additionally repeats the selected simulation in memory and compares
all saved arrays without replacing any evidence. Reports stay in the ignored
`verification/` directory. Local PDF compilation requires a LaTeX toolchain.

The current nominal queue has 265 commands and zero intermediate settling
waits. Native-controller capture and the selected physical trial remain pending:
follow [the lab-day quickstart](../LAB_DAY_QUICKSTART.md),
[the detailed procedure](physical_lab/GUIDE.md) and
[continuous execution](CONTINUOUS_EXECUTION.md).

The research suite passed **167 tests** again before simplification. The academic
suite passed **176 tests**, retaining those tests and adding current-task
frame/identity/coverage and execution-comparison checks. Its final result and
log hashes are recorded with the delivery audit. No tests contact hardware.

[equivalence.json](../experiments/simulation/equivalence.json) contains a
cross-process comparison: nominal DH/XML FK and frames at 131 configurations;
joint/Cartesian position and orientation across 2001+ time samples and phase
knots; velocity/acceleration/twist; fresh MuJoCo arrays and nominal contact/clearance;
and both address/finish SDK command plans. Full dictionaries are compared, not
only summary maxima. That first audit predates the folder reorganization and
Portuguese comments. Profile, model and motion bytes remain unchanged; source
hashes were refreshed after documenting the same executable mathematics.
Current results are in [organization-validation.json](../experiments/simulation/organization-validation.json).
Accepted reference reconstruction tolerance is 1e-12; fresh simulation arrays
must be bitwise equal to the frozen original. Exact measured differences appear
in the JSON, including the command hashes and historical IK-analysis comparison.

The same 5 November physical telemetry is reconstructed independently with both
versions as an additional private FK regression. It is earlier-trajectory FK
feedback, not a built-in IK dataset. The only full-trajectory IK-shaped record
available for software regression is historical `SIMULATION_ONLY`; genuine
current-swing controller IK remains a required physical measurement.

To reproduce the cross-version export with a preserved research checkout,
use new empty output directories and the same Python environment:

```powershell
$py = '.\.venv\Scripts\python.exe'
if (Test-Path '..\.venv\Scripts\python.exe') { $py = '..\.venv\Scripts\python.exe' }
& $py scripts\export_equivalence.py <research-lab2-root> <new-original-export>
& $py scripts\export_equivalence.py . <new-academic-export>
& $py scripts\compare_exports.py <new-original-export> <new-academic-export>
```

The optional `--private <physical-records.local.zip>` input must be supplied to
both exports, or neither. It adds the earlier physical FK regression without
exporting raw identifiers. Exporting does not allow network sockets.
