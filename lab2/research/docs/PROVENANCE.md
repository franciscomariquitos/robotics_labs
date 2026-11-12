# Publication and provenance

The current selected reference is in `approved/`. Its manifest checks the
trajectory, recorded simulation, curve-building code and pinned model inputs
before preview or planning. No selected trajectory or recorded state was changed
by repository cleanup. Hardware qualification remains pending.

The complete original `report.zip`, its 16 historical figures and all 40 original
manifested files remain in `lab2/full-research:lab2/report.zip` (research commit
`64d7d7463237194a6310bce8ba1b65cb877db1b8`). The academic
[historical bundle](../experiments/historical.zip) retains eight exact-byte inputs
needed by existing regressions and preliminary evidence. Each input retains its
original SHA-256; the bundle has its own [checksum](../experiments/historical.zip.sha256).
[The member-by-member audit](historical_artifact_audit.json) lists every retained
or excluded original report member and its recovery location.
`lite6lab/analysis/evidence.py` reads the compact inputs without extraction.
The historical `SIMULATION_ONLY` IK records belong to `high_open`, not the current
selected swing. The current report is [report/main.tex](../report/main.tex),
with a separately generated [portable PDF](../report/academic.pdf).

Earlier cleanup predates this academic branch; earlier source material remains
in Git history and the preserved local archives. No numerical engine or safety
adapter was simplified in the academic version. Layered curve dependencies and
the complete original regression suite are retained deliberately. The report's
historical physical evidence remains distinct from the current 11.85 s simulation.

The MuJoCo Menagerie model is fetched at the pinned revision, with its upstream
BSD-3-Clause licence, and verified against `config/model_manifest.json` and
`config/model_checksums.json`. Vendor installations are local. Lab 2 disables newline
conversion because source manifests hash exact bytes.

Course source media, private physical logs, measured configurations, virtual
environments and temporary files are excluded from the submission. The provided
assignment PDF remains in the lab root as requested. Published robot
animations and figures come from this project's simulation or numerical results.
The selected GIF is a 20 fps conversion of its original frozen MP4.

[Research attribution](../REFERENCE_ANALYSIS.md) records the consulted sources.
Lab 1 is outside this cleanup.
