# Publication and reproducibility

The final `high_open` Task 2 parameters, reference/joint plans, simulated states, metrics and final GIFs are preserved. Task 1 source is unchanged. `baseline_previous` and `baseline_diagonal` retain historical source, evidence and manifests. Candidate arrays are retained where the existing figure-generation pipeline consumes them; environments, temporary renders and third-party installations are not committed.

The pinned MuJoCo Menagerie assets are retrieved by `fetch_model.py` using `model_manifest.json` and verified against upstream Git blob hashes. `model_checksums.json` supplies SHA-256 checks. The upstream BSD-3-Clause licence is retrieved with the model. A clone needs the one-time setup before simulation.

Lab 2's `.gitattributes` disables newline conversion so byte-hashed historical CRLF snapshots remain valid on fresh checkouts. This is scoped to Lab 2 and does not change Lab 1's Git settings.

The supplied course PDF and original examples remain local and unchanged. Those examples contain a fixed laboratory IP and connect at module scope; they are excluded from publication and are **not operational entry points**. `check_environment.py` is a historical local-input audit; use `prepare_lab.py` for the reproducible public readiness check. The four assignment tasks are summarized in the README and report without distributing the assignment PDF.

The supplied golf video, extracted frames, copied reference figures and source-file archives are not redistributed. [Research attribution](../REFERENCE_ANALYSIS.md) records observations and source links. Locally retained reference media are evidence of inspection, not assets licensed for this repository. All published current swing GIFs, storyboards and plots are renders of this project's simulated robot or original numerical figures.

Historical `PROJECT_CONTEXT.md`, archived README files and original artifact metadata describe earlier sessions. Their old local-only filenames and no-publication statements are historical, not current instructions. Current entry points are [README](../README.md), [quick start](TOMORROW_QUICKSTART.md), [physical guide](PHYSICAL_LAB_GUIDE.md) and [SDK review](SDK_EXECUTION.md).

`frozen_baseline.json` fingerprints Task 1/Task 2 source and essential current evidence; `verify_outputs.py` checks it. Deliberately recomputing outputs can change ZIP container timestamps or numerical/platform details even for equivalent arrays; compare the results and establish a new reviewed baseline rather than silently updating hashes. `verify_preparation.py` runs a fresh full simulation into memory and checks numerical equality without replacing the frozen outputs.

Lab 1 and the user's pre-existing staged/unstaged work are excluded from the Lab 2 commit. A globally dirty working tree after publication is expected if those changes remain. Local physical experiment logs and configurations are ignored and should be reviewed before any later publication.
