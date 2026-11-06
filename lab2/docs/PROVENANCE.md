# Publication and reproducibility

The [selected reference](../approved/README.md) and the academic `high_open`
baseline in `results/final/` are separate datasets. Their numerical evidence
and the original Task 1/Task 2 source bytes are preserved. The selected
manifest checks the trajectory, simulation, curve-building code and model
before preview or planning. Hardware qualification remains pending.

The pinned MuJoCo Menagerie model is retrieved by `fetch_model.py` using
`model_manifest.json`, verified against Git blob hashes and checked against
`model_checksums.json`. Its upstream BSD-3-Clause licence is downloaded with
the assets. Vendor installations are excluded from Git.

Lab 2's `.gitattributes` disables newline conversion because integrity checks
hash exact bytes. This setting is scoped to Lab 2.

## Publication cleanup — 6 November 2026

Duplicate historical code, report copies, figures, animations and session
notes were removed from `results/baseline_previous/` and
`results/baseline_diagonal/`. These folders retain the four numerical inputs
used by the comparison pipeline: parameters, joint plan, simulated states and
simulation metrics. Each retained file keeps its original hash. Historical
manifest indexes and `frozen_baseline.json` now list the published subset;
the numerical data were not regenerated. Full earlier snapshots remain in
Git history at commit `29c0be1`.

Superseded editor/experiment launchers, handoff notes, local-input inspection
and stale verification logs are excluded from the current project. The
selected preview now lives in `lite6lab/preview.py`; numerical regressions
import the trajectory builder directly. Current entry points are
[README](../README.md) and [START_HERE](../START_HERE.md).

Local archives, configurations, robot identifiers, raw physical logs,
environments and generated temporary files are excluded from publication.
The reviewed [physical session summary](../results/hardware_session_20261105.json)
is kept as report evidence and identifies its raw records by hash.

The supplied course PDF, instructor examples, source videos and extracted
reference imagery are not redistributed. [Research attribution](../REFERENCE_ANALYSIS.md)
records the sources. Published robot animations, storyboards and plots come
from this project's simulation or numerical results. `approved/swing.gif`
is a display conversion of the frozen `approved/swing.mp4` at 20 fps;
the original video, states and hashes remain unchanged.

Run `verify_preparation.py` for documentation, report and preservation checks,
and `verify_outputs.py` for saved-state/GIF consistency. New simulation runs
can change numerical results or container bytes and need a separately
reviewed baseline. Lab 1 is outside this cleanup.
