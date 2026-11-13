# Selected swing self-clearance comparison

Exclusively offline; no SDK connection and no physical commands were sent.
Original evidence files were read without modification and checked against their
SHA-256 manifest. The reproducible tool is
`research/tools/analyze_selected_self_clearance.py`. It creates this dated
directory only when it does not already exist, to avoid overwriting results.

## Identity and scope

- Reference: `entrega/data/swing_reference.json` plus `fast_retiming.json`;
  evaluated by the delivered `core/trajectory.py`, duration 8.346984255 s.
- Saved reference samples: `entrega/data/reference_samples.npz`.
- Model: `entrega/data/model/lite6_gripper_narrow.xml` and its pinned mesh assets.
- Native commands: `entrega/data/controller_plan.json`, 60 commands, digest
  `7e0aa16840f89227e96ed771888c6387036856f1f7a330238aad78c2afb380d8`.
- Accepted physical result and journal:
  `entrega/results/physical/candidato-real-20261112-160404-610.json` and `.jsonl`.
  Their command digests match the selected plan and its journaled plan.
  The geometry identity, trajectory manifest and native review hash also match.
- The accepted duration is 10.581945500 s. Only its 292 `continuous_feedback`
  records with `ACTUAL_JOINT_READ_IS_REAL_TRUE` supply physical joint angles.
  Approach and stationary hold samples are excluded. No other trial is used.
- Readbacks span swing times 0.008069800 to 10.560626700 s, including final
  settling. Maximum readback gap: 56.431600 ms. The small uncovered start and
  end intervals are not silently extrapolated or claimed to be observed.

## Policy

`CollisionAudit` enumerates collision-enabled geometry pairs explicitly,
including pairs that the normal MuJoCo contact filters can suppress. This
analysis retains only pairs with two robot bodies, yielding 36 pairs. Same
rigid clusters and explicit direct mechanical joint interfaces remain exempt.
Finger--finger remains checked. Ball, tee, floor and table never enter this
self-clearance minimum.

For a configuration q, self-clearance is the minimum signed `mj_geomDistance`
over these 36 pairs. It uses the collision geometry, including convex mesh
representations, rather than a guarantee about the exact manufactured surfaces.
The gripper slide coordinates are fixed at -0.006 and +0.006 m, as in the
original audit; these are not measured finger positions.

The original `check_actual_geometry` interpolates joints with maximum component
steps of 0.002 rad and checks global clearance, contacts and joint-limit margin.
It does not produce a self-only minimum. The 5 mm margin in policy metadata is
not automatically the executor threshold; execution receives its own configured
clearance threshold. This comparison measures separation without changing any
execution gate or configuration.

## Results

| Quantity | Mathematical reference | Physical linear replay |
|---|---:|---:|
| Refined minimum (mm) | 8.179631938 | 8.163947513 |
| Time in its own swing timebase (s) | 7.197478991 | 8.175583657 |
| Responsible pair | link4_c / link6_c | link4_c / link6_c |
| Finest-grid configurations | 16,704 | 29,252 |
| Nonpositive distances / unwanted self-contacts detected | 0 / 0 | 0 / 0 |

Difference, physical minus mathematical minimum: -0.015684425 mm.
This is a comparison of minimum separation margins, not a positioning error.
The minimum margin is slightly smaller in the replay; it is not identical to
the reference, nor does this establish pointwise dominance along either curve.

Raw readbacks alone give 8.164044447 mm at 8.171127000 s. The interpolated
minimum is between readbacks 217 and 218 (zero-based), at 8.171127000 and
8.209089800 s. The time is relative to the swing, not the full approach/hold
session. Reference and physical time laws differ.

| Maximum temporal step | Reference minimum (mm) | Replay minimum (mm) |
|---|---:|---:|
| 2 ms | 8.179633327 | 8.163948880 |
| 1 ms | 8.179634616 | 8.163947589 |
| 0.5 ms | 8.179631938 | 8.163947589 |

Physical interpolation additionally limits maximum joint increments to 1,
0.5 and 0.25 mrad, respectively. All three resolutions include original physical
readbacks. Local scalar minimization refines candidate fine-grid minima, but
does not supply a certified global or swept-volume bound. Numerical digits
describe the calculation, not measurement accuracy.

## What the earlier 8.18 mm means

Task 2's `report/task2_metrics.json` explicitly reports **self-clearance**
8.179650460 mm over 840 reference configurations. The figure-generation code
computes separate pair-category minima. Its ball gap is -3.284146137 mm and
environment clearance 22.963739363 mm: 8.18 mm is therefore not an unlabeled
global minimum in that ball-strike scene.

Separately, `data/package.json` contains a globally named minimum of
8.179707342 mm from the saved robot dynamic simulation. Re-evaluating its
minimum configuration reproduces that value and identifies link4_c/link6_c:
the global minimum happens to be a self-pair there. This dynamic simulation
quantity is not the mathematical reference or the physical readback series.

## Files

- `metrics.json`: identities, input hashes, full pair/exemption policy, minima,
  convergence, contact results and explicit limitations.
- `clearance-series.npz`: fine-grid distances, times and responsible pair indices.
- `self-clearance-comparison.pdf` / `.png`: time histories and a normalized-time
  comparison. Normalized elapsed time is not geometric path registration.
- `comparison.tex`: short academic paragraph, ready to copy into Overleaf.

All distances are reconstructed in a nominal model. Unknown true motion
between readbacks, fixed gripper opening, nominal geometry and unobserved
boundary intervals prevent interpreting this as a continuous physical guarantee.
