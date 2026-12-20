# SkyRoute Bench: benchmarking 3D path planners for drones in cities

25+ path planners (grid, any-angle, sampling, OMPL, GCS and map-free agents) on 54 procedurally generated
cities and 1,620 start/goal queries, with exact collision checking, one shared shortcut pass and a
near-optimal reference for every query. Full results: [RESULTS.md](RESULTS.md); every check:
[results/CHECKS.md](results/CHECKS.md); design and packages: [DESIGN.md](DESIGN.md).



## Top results

Length ratios are median length / near-optimal reference (refined visibility graph plus 60 s EIT*/BIT*).

* **Any-angle search pays off.** Lazy Theta* is 6.3% shorter than A* (1.029 vs 1.104) and as short as Theta*;
  3D Field D* lands between them (1.042).
* **Lazy Theta* vs RRT* is a tie once clearance is matched.** At the standard inflation our informed RRT*
  (5 s) is the shortest own-code planner in all 18 city types (1.016 raw, 1.003 shortcut), but it keeps
  much less clearance; with matched clearance the two differ by at most 0.15%.
* **The shortcut pass narrows every gap**: grid planners reach 1.01-1.03 after it.
* **OMPL's BIT* family is more check-efficient than our RRT***: at equal state checks BIT*, ABIT* and EIT*
  are 1-3.4% shorter (0.991, 0.980, 0.966). OMPL time budgets are dominated by Python-binding overhead and
  are not used for timing comparisons.
* **GCS** (Drake, open-source Clarabel, greedy boxes) is valid everywhere, good on short queries (1.017)
  but the worst of its group on long ones (1.117).
* **Flying without a map costs little.** D* Lite adds a median 0.6-1.1% to the full-map A* length, with
  1.7-3.0% of flights above 1.2x; real-time search (RTAA*, L=100) cuts the worst planning step about 45x
  for about 4% longer paths (1.169 vs 1.126).
* **Caveats**: a point drone without dynamics; OMPL compared by checks, not time; the matched-clearance
  result rests on 18 maps; JPS-3D's slowness is a property of this implementation. The shared 10 s cap
  (grid searches, Field D*) is wall-clock time: on a slower machine some Field D* queries time out (about 9% in
  the reproduction check); `skyroute run --no-time-cap` lifts it and reproduces the stored results exactly.

## Quick start

```bash
python -m venv .venv             # then activate it; or keep the venv outside the repo (.venv/ is git-ignored)
pip install -e ".[test]"         # Python 3.10-3.13
skyroute list                     # experiments, config sections, expected rows, where each can run
skyroute analyse                  # regenerate every table, figure and results/CHECKS.md from results/data
skyroute run full_map_grid --maps d0.2_h30_cv0.0_s0 --root runs   # one map; add --no-time-cap on a slow machine
skyroute merge --root runs        # writes runs/data; the published results/ stay untouched
pytest -q
```

OMPL experiments need `pip install -r requirements-ompl.txt` in a Python 3.12 environment (OMPL 1.7.0 has
no 3.13 wheels). GCS needs `pip install -r requirements-gcs.txt` (Drake; Linux or WSL).

## Layout

```
config.yaml           every parameter of every experiment
skyroute/             world (cities, queries, collision), planners, online (map-free agents),
                      reference, experiments, analysis, utils, cli
scripts/              reproduce_check.py (re-runs planners and compares with results/data)
notebooks/            one notebook that runs every experiment, then merges and analyses
tests/                pytest suite
results/data/         final merged data of every experiment (see its README)
results/tables/       every table (.csv and .md); results/figures/ every figure
results/CHECKS.md     every check; results/checks/ holds the reproduction checks and COVERAGE.md
```

## Running every experiment

`notebooks/skyroute_run_all.ipynb` runs the whole benchmark in dependency order (full-map planners,
reference, map-free agents, OMPL, GCS), then merges and analyses, writing everything to `runs/`. Set
`SHARD` / `NUM_SHARDS` in its first cell to split the work across machines. Steps, runtimes and which
experiments need Linux/WSL: [notebooks/README.md](notebooks/README.md).

## Platform notes

Windows, Linux and macOS run everything except OMPL 1.7 (Linux/macOS wheels; on Windows use WSL) and GCS
(Drake has no Windows build; use WSL). Time-budgeted experiments should not share the machine with
other timed work; use at most one worker per physical core.

## Citations

Hart, Nilsson, Raphael 1968 (A*); Pohl 1970 (weighted A*); Nash, Koenig, Tovey 2010 (Lazy Theta*); Daniel,
Nash, Koenig, Felner 2010 (Theta*); Likhachev, Gordon, Thrun 2003 (ARA*); Harabor, Grastien 2011 (JPS);
Carsten, Ferguson, Stentz 2006 (3D Field D*); Kuffner, LaValle 2000 (RRT-Connect); Karaman, Frazzoli 2011
(RRT*, PRM*); Gammell, Srinivasa, Barfoot 2014 (Informed RRT*) and 2015 (BIT*); Strub, Gammell 2020 (ABIT*,
AIT*) and 2022 (EIT*); Janson et al. 2015 (FMT*); Bohlin, Kavraki 2000 (Lazy PRM); Sucan, Moll, Kavraki 2012
(OMPL); Marcucci et al. 2023/2024 (GCS); Koenig, Likhachev 2002 (D* Lite); Koenig, Likhachev 2006 (RTAA*);
Koenig, Sun 2009 (LSS-LRTA*); Borenstein, Koren 1991 (VFH); Tedrake et al. (Drake); Goulart, Chen 2024
(Clarabel).

MIT licence.
