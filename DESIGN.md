# SkyRoute Bench: packages and design choices

## Packages and why

| Package | Used for | Why this one |
| --- | --- | --- |
| numpy | geometry, grids, paths | standard array maths |
| numba | every search and sampling kernel (A*, Lazy Theta*, Theta*, ARA*, JPS-3D, Field D*, informed RRT*, D* Lite, map-free agents, collision tests) | compiled loops in Python; makes own-code planners fast enough to compare fairly |
| scipy | Wilcoxon tests, L-BFGS-B edge refinement of the visibility-graph reference, statistics | well-tested numerical routines |
| pandas | every result row, merging, all tables | tabular data with one row per run |
| matplotlib | every figure | standard plotting, headless (Agg) |
| scikit-learn | tail-risk decision tree and its scores | standard tree and metrics |
| pyyaml | `config.yaml` | one readable configuration for every experiment |
| pytest | the test suite | standard test runner |
| ompl 1.7.0 (optional) | OMPL planners (RRT*, Informed RRT*, BIT*, ABIT*, AIT*, EIT*, FMT*, PRM*, LazyPRM*, RRT) | reference implementations; needs a separate Python 3.12 (no 3.13 wheels, no Windows build) |
| ompl 2.x (optional) | cross-version check only | the version `pip install ompl` gives |
| drake (optional) | GCS shortest path over a box decomposition | maintained GCS implementation with an open-source solver (Clarabel); Linux / WSL only (no Windows build) |
| uv (OMPL experiments only) | creating the separate Python 3.12 environment OMPL 1.7 needs | fast, reproducible environment creation |

Python 3.10 to 3.13 is supported (`from __future__ import annotations`, no `match`).

## Design choices

**Fairness first.** Every planner runs on the same 54 maps and 1,620 queries; an identical-query guard
stops any comparison that would mix query sets. Every returned path is validated on the exact box
geometry, not on the voxel grid. Every planner is reported raw and after the same exact shortcut pass,
and raw is only ever compared with raw, shortcut with shortcut.

**Near-optimal reference.** Length ratios use a reference built from a refined 3D visibility graph,
EIT*/BIT* at 60 s and every planner's best path, checked against an independent 0.5 m graph. The weaker
best-found reference is kept only as a comparison column.

**Effort, not time, across implementations.** OMPL runs in C++ behind Python callbacks; own planners run
in numba. They are compared by collision checks (state-validity calls at one shared 0.19 m edge
resolution), using an iteration-capped replay of our informed RRT* that rebuilds the identical tree and
counts OMPL-equivalent checks. Wall-clock is only compared within one implementation.

**Matched clearance.** Grid paths keep more distance from buildings than sampling paths, so the headline
Lazy Theta* vs RRT* comparison reruns RRT* with an inflation calibrated to the same median clearance.

**Determinism.** Cities, queries and planner seeds are derived from string ids, so any run can be
repeated exactly; time-budgeted planners are the only exception and are never run alongside other timed
work. The shared 10 s search cap is wall-clock time; `skyroute run --no-time-cap` lifts it so a slower
machine still reproduces the deterministic results exactly.

**Robust long runs.** Experiments are sharded by map, write each map (or each OMPL query) atomically,
resume where they stopped, retry crashed items once and record failures as explicit rows, never dropping
them.

**One project layout.** One config, one CLI (`skyroute run / merge / analyse / list /
check-env`), one notebook that runs every experiment, and `skyroute analyse` regenerates every table, figure and check from
`results/data` alone.
