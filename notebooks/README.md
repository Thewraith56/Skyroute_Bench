# Running SkyRoute Bench

Everything runs from one notebook, `skyroute_run_all.ipynb`: every experiment in dependency order, then the
merge and the analysis. Open it from this folder inside the repository; it installs the package itself and
writes all output to `runs/` (git-ignored), so the published `results/` are never overwritten.

## Where each experiment can run

| Experiment | Any OS | Linux / WSL only | Notes |
| --- | --- | --- | --- |
| full_map_grid, full_map_field_dstar, full_map_rrt_connect, grid_resolution | yes | | deterministic (Field D\* has a 10 s wall-clock cap; `NO_TIME_CAP = True` on a slow machine) |
| full_map_informed_rrt_star, clearance_matched | yes | | time-budgeted: nothing else timed on the machine |
| visibility_graph_reference | yes | | reference and 0.5 m check; reads `results/data/reference_lengths.csv.gz` for pruning |
| informed_rrt_star_replay | yes | | reads `results/data/full_map_informed_rrt_star.csv.gz` |
| map_free_agents, map_free_dstar_check | yes | | RRT-Connect replanning is time-budgeted |
| ompl_cross_version | | yes | OMPL 2.x (`pip install ompl`) |
| ompl_reference, ompl_planners, ompl_prm_amortised | | yes | OMPL 1.7.0 in a separate Python 3.12 (made with uv) |
| gcs | | yes | Drake; about 1-1.4 GB of memory per worker |

`skyroute list` prints the same with the expected row count of every experiment.

## Steps

1. Install Python 3.10-3.13 and open `skyroute_run_all.ipynb` (Jupyter or VS Code). On Windows, run it under
   WSL to include the OMPL and GCS experiments; otherwise those sections are skipped with a message.
2. Set the parameters in the first code cell: `EXPERIMENTS`, `SHARD`, `NUM_SHARDS`, `WORKERS`,
   `NO_TIME_CAP`, `CALIBRATE_CLEARANCE`, `MERGE_AND_ANALYSE`.
3. Run all cells. The environment cell prints the Python version and runs `skyroute check-env`, failing
   clearly on a version problem; the OMPL cell creates its Python 3.12 environment in `~/.skyroute/py312`.
4. To split the work across machines, give each machine the same `NUM_SHARDS` and its own `SHARD`
   (maps are split round-robin; the OMPL 1.7 experiments balance by expected cost) and set
   `MERGE_AND_ANALYSE = False` on all but one. Copy every machine's `runs/raw/` (or the zips from cell 4) to
   the collecting machine and run the last cell there.

Published runtimes on 4 workers (`results/data/ompl_run_logs.json`): ompl_reference 15.4 h, ompl_planners
38.2 h, ompl_prm_amortised 3.7 h; gcs takes about 1-4 minutes per query; the other experiments take minutes to
a few hours. On WSL, keep a terminal attached during long runs (WSL stops its VM when no Windows program is
connected) and keep the machine awake.

## Command line instead

Every cell is a thin layer over the CLI:

```
skyroute run <experiment> --root runs [--shard K --num-shards N] [--workers W] [--no-time-cap]
skyroute merge --root runs [--from-zips FOLDER]
skyroute analyse --data runs/data --out runs
```
