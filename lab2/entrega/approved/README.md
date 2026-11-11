# Selected outward swing

This folder freezes the motion selected on 6 November 2026. `trajectory.json`
is the exact selected configuration. `simulation_metrics.json`, `motion.npz`
and `swing.mp4` are copies of the already verified MuJoCo evidence; they are
not a new hardware trial. No candidate search or simulation was repeated.

`manifest.json` records the file hashes, curve-building dependencies and
pinned model inputs. `golf.py` verifies these before preview/planning. Native
mode-0 motion now uses a buffered blended queue, with a separate native-trace
review. It does not impose the 11.85-second simulation time law on the controller.

Use [START_HERE.md](../START_HERE.md) for the current laboratory entry point.

`swing.gif` is a 20 fps display conversion of the original `swing.mp4` for the
Lab 2 README. It is derived presentation media; the frozen video and recorded
states remain the original evidence checked by `manifest.json`.
