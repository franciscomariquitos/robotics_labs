# Selected swing geometry

`parameters.json` and the constructor inputs pinned in `manifest.json` define
the joint-space path `q_g(s)`. The interval `s in [0, 11.85]` labels positions
along that path; it is not the execution duration of another baseline.

The positive time map in `../retiming.json` produces the selected trajectory
`q(t) = q_g(s(t))`, whose mathematical duration is approximately 8.347 s.
`../native-plan.json` contains its controller queue. These are components of
one operational trajectory, not selectable alternatives.

The loader verifies the parameter, constructor and model hashes. Archived
videos and prior simulation runs are not runtime dependencies. Recorded
identity fields retain their values for compatibility with the original
controller evidence. The original construction evidence is preserved under
`research/archive/geometric-construction/` for historical inspection.
