# Publication and provenance

The current selected reference is in `approved/`. Its manifest checks the
trajectory, recorded simulation, curve-building code and pinned model inputs
before preview or planning. No selected trajectory or recorded state was changed
by repository cleanup. Hardware qualification remains pending.

[report.zip](../report.zip) packages the academic LaTeX report, its 16 figures
and the numerical evidence behind its historical baseline. All 40 files retain
their exact bytes from Git commit `c50828b`; the ZIP contains an individual-file
manifest and has a [published SHA-256 checksum](../report.zip.sha256).
`lite6lab/evidence.py` reads baseline data directly from the ZIP, without creating
extracted copies. The original 220-test result in that historical report belongs
to its original snapshot; current tests cover the retained implementation.

Obsolete candidate arrays, duplicate exports, four old animations, historical
comparison directories, report-generation code and superseded guides were
deleted. Their previous versions remain in Git history. The report's model and
physical evidence remain distinct from the current 11.85 s selected simulation.

The MuJoCo Menagerie model is fetched at the pinned revision, with its upstream
BSD-3-Clause licence, and verified against `model_manifest.json` and
`model_checksums.json`. Vendor installations are local. Lab 2 disables newline
conversion because source manifests hash exact bytes.

Course originals, source media, physical logs, measured configurations, virtual
environments and temporary files are excluded from publication. Published robot
animations and figures come from this project's simulation or numerical results.
The selected GIF is a 20 fps conversion of its original frozen MP4.

[Research attribution](../REFERENCE_ANALYSIS.md) records the consulted sources.
Lab 1 is outside this cleanup.
