# SkyRoute Bench: results

One study of 3D path planning for a point drone in procedurally generated cities: 25+ planners, 54 cities,
1,620 queries, both full-map planning and map-free flight with a range sensor. Every number below comes from
a file in `results/` (the source table is cited after each table; all checks are in
[results/CHECKS.md](results/CHECKS.md)). `skyroute analyse` regenerates every table and figure from
`results/data`.

## 1. Setup

**Cities.** A 300 m x 300 m area between a 5 m floor and a 120 m ceiling, a street grid of 30-40 m blocks
and 15-20 m streets, 1-4 lots per block, building heights log-normal and clipped to [5, 250] m. The sweep
crosses density (share of lots built: 0.2, 0.4, 0.6), mean height (30, 60 m) and height spread (CV 0.0,
0.5, 1.0): 18 city types x 3 seeds = 54 maps. Heights are resampled per map until the realised CV is within
0.08 and the realised mean within 8% of the target.
Target vs realised statistics of the 18 city types (mean over 3 seeds).

| density | mean_h | cv | maps | realised_density | realised_mean_h | realised_cv | realised_cv_eff | frac_above_ceiling | n_buildings | height_target_met |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.2 | 30 | 0 | 3 | 0.196 | 30.000 | 0.000 | 0.000 | 0.000 | 10.000 | 3 |
| 0.2 | 30 | 0.5 | 3 | 0.189 | 30.295 | 0.481 | 0.481 | 0.000 | 17.333 | 3 |
| 0.2 | 30 | 1 | 3 | 0.201 | 28.900 | 0.996 | 0.979 | 0.018 | 12.000 | 3 |
| 0.2 | 60 | 0 | 3 | 0.211 | 60.000 | 0.000 | 0.000 | 0.000 | 13.667 | 3 |
| 0.2 | 60 | 0.5 | 3 | 0.204 | 59.106 | 0.441 | 0.441 | 0.048 | 10.667 | 3 |
| 0.2 | 60 | 1 | 3 | 0.148 | 59.712 | 1.026 | 0.755 | 0.151 | 12.333 | 3 |
| 0.4 | 30 | 0 | 3 | 0.423 | 30.000 | 0.000 | 0.000 | 0.000 | 29.667 | 3 |
| 0.4 | 30 | 0.5 | 3 | 0.376 | 30.479 | 0.502 | 0.502 | 0.000 | 25.667 | 3 |
| 0.4 | 30 | 1 | 3 | 0.436 | 30.128 | 0.963 | 0.946 | 0.011 | 28.667 | 3 |
| 0.4 | 60 | 0 | 3 | 0.407 | 60.000 | 0.000 | 0.000 | 0.000 | 28.667 | 3 |
| 0.4 | 60 | 0.5 | 3 | 0.485 | 58.401 | 0.519 | 0.492 | 0.042 | 31.333 | 3 |
| 0.4 | 60 | 1 | 3 | 0.406 | 59.681 | 0.987 | 0.681 | 0.107 | 24.333 | 3 |
| 0.6 | 30 | 0 | 3 | 0.591 | 30.000 | 0.000 | 0.000 | 0.000 | 43.667 | 3 |
| 0.6 | 30 | 0.5 | 3 | 0.549 | 29.016 | 0.483 | 0.483 | 0.000 | 38.333 | 3 |
| 0.6 | 30 | 1 | 3 | 0.629 | 29.623 | 1.008 | 0.950 | 0.028 | 36.667 | 3 |
| 0.6 | 60 | 0 | 3 | 0.652 | 60.000 | 0.000 | 0.000 | 0.000 | 42.667 | 3 |
| 0.6 | 60 | 0.5 | 3 | 0.639 | 57.112 | 0.469 | 0.441 | 0.042 | 45.667 | 3 |
| 0.6 | 60 | 1 | 3 | 0.617 | 60.035 | 0.981 | 0.722 | 0.115 | 46.333 | 3 |

*Source: `results/tables/city_types.csv`*

**Queries.** 30 per map: 10 short (50-120 m straight-line distance), 10 medium (120-250 m) and 10 long
(250-1000 m); half of the start/goal points lie at street level (5-20 m), the rest at random free
altitude. 1,620 queries in total, identical for every planner.

**Representation.** Buildings are inflated by 2 m (clearance). Grid planners use a 3 m voxel grid with
conservative rasterisation (a voxel is blocked if any part of it touches an inflated box); voxels below
6 m are blocked. Every returned path, from every planner, is validated on the exact inflated boxes
(segment-box slab test); a path that fails is a failure, never repaired.

**Planners and parameters** (`config.yaml`):
* Grid (26-connected, 3 m): A*, weighted A* (w = 1.5), 2.5D A* (column climb with climb weight 2,
  descent weight 1), Lazy Theta* (Nash, Koenig, Tovey 2010), Theta* (Daniel et al. 2010), ARA* (Likhachev,
  Gordon, Thrun 2003; epsilon 3.0 to 1.0 in steps of 0.5), JPS-3D (optimality-preserving 3D jump point
  search), 3D Field D* (Carsten, Ferguson, Stentz 2006; plain and climb cost). Shared caps: 10 s and 2
  million expansions.
* Sampling (own): RRT-Connect (Kuffner, LaValle 2000; 10 m range, 5 seeds) and informed RRT* (Gammell,
  Srinivasa, Barfoot 2014; k-nearest rewiring, sample rejection and pruning as in OMPL; 3 seeds,
  snapshots at 0.5 / 2 / 5 s).
* OMPL 1.7.0: RRT*, Informed RRT*, BIT*, ABIT*, AIT*, EIT*, RRT, FMT* (sample ladder), PRM*, LazyPRM*
  (3 seeds, 0.5 / 2 / 5 s); PRM* amortised roadmaps; EIT* and BIT* at 60 s as reference candidates; OMPL
  2.0.3 BIT* and Informed RRT* for a cross-version check.
* GCS (Marcucci et al. 2024) through Drake with Clarabel over a greedy box decomposition.
* Map-free: D* Lite (Koenig, Likhachev 2002), repeated A*, RTAA* and LSS-LRTA* (lookahead 10 / 100 /
  1000), repeated Lazy Theta*, VFH, RRT-Connect replanning (0.1 s per replan, 3 seeds); a 512-ray range
  sensor at 20 / 40 / 80 m with an optimistic known map; a run fails if the executed path exceeds 3x the
  full-map A* length.

**Metrics.** Length, climb, descent, turning and minimum clearance to the real buildings; effort as node
expansions, voxel look-ups, exact segment checks (own code) and state-validity checks (OMPL, at one shared
0.19 m edge resolution); wall-clock only within one implementation.

**Fairness rules.** Identical queries for every planner (a hard guard stops any comparison that would mix
query sets); every planner reported raw and after the same exact shortcut pass, compared raw with raw and
shortcut with shortcut; OMPL compared with our code by collision checks, not time; the headline Lazy Theta*
vs RRT* comparison repeated at matched clearance.

## 2. The near-optimal reference

Every length ratio is length / `ref_length_nearopt`: the shortest valid candidate among the refined 2 m
visibility-graph path (edge nodes every 2 m on every inflated box edge, lazy A*, then each waypoint slides
along its edge with L-BFGS-B and the exact shortcut pass; if refinement breaks validity the unrefined path
is used), OMPL EIT* and BIT* at 60 s, and the raw and shortcut paths of A*, weighted A*, Lazy Theta*, 2.5D
A*, RRT-Connect and informed RRT*. The visibility graph won 1,617 of 1,620 queries, informed RRT* the
other 3. The reference is a median 0.83% shorter than the best path the earlier runs had found (up to
3.4%), so every ratio rose (table below).

Checks: the 0.5 m visibility graph on the 540 seed-0 queries agrees to a median of 1.00000 (95th
percentile 1.00009); 2 queries exceed 1.001 (max 1.00326), both of them refinement fallbacks (FLAG). The
two extra EIT* seeds on 178 queries would not move the reference at all; EIT* itself varies by a median
0.75% across seeds. Refinement improves the plain 2 m graph by a median 0.0035% (max 0.12%) and made 98
paths invalid (fallbacks). After the reference was fixed, no later planner found a shorter valid raw path;
one OMPL shortcut path is shorter (see CHECKS).
Median raw length ratio against the near-optimal reference vs against the best-found reference of the earlier runs: the upgrade raised every ratio.

| planner | ratio_nearopt_median | ratio_bestfound_median | change |
|---|---|---|---|
| ara | 1.104 | 1.094 | 0.01042 |
| astar | 1.104 | 1.094 | 0.01042 |
| astar25 | 1.159 | 1.148 | 0.01114 |
| jps3d | 1.104 | 1.094 | 0.01042 |
| lazy_theta | 1.029 | 1.019 | 0.009525 |
| theta | 1.028 | 1.019 | 0.009478 |
| wastar | 1.117 | 1.108 | 0.00898 |
| rrt_connect | 1.192 | 1.179 | 0.01268 |
| informed_rrt_star 0.5 s | 1.024 | 1.015 | 0.008651 |
| informed_rrt_star 2 s | 1.018 | 1.009 | 0.009297 |
| informed_rrt_star 5 s | 1.016 | 1.007 | 0.00967 |

*Source: `results/tables/reference_effect.csv`*

EIT* and BIT* at 60 s stay 2.5-3.3% above the reference raw (0.5-0.8% after the shortcut):

OMPL 1.7 EIT* and BIT* at 60 s (seed 0) against ref_length_nearopt: a finding about how far 60 s runs stay from the near-optimal reference.

| planner | variant | queries | median | p95 | short | medium | long |
|---|---|---|---|---|---|---|---|
| EIT* 60 s | raw | 1620 | 1.033 | 1.055 | 1.035 | 1.032 | 1.032 |
| EIT* 60 s | shortcut | 1620 | 1.008 | 1.032 | 1.008 | 1.008 | 1.008 |
| BIT* 60 s | raw | 1620 | 1.025 | 1.04 | 1.026 | 1.024 | 1.024 |
| BIT* 60 s | shortcut | 1620 | 1.005 | 1.02 | 1.005 | 1.005 | 1.005 |

*Source: `results/tables/reference_ompl_60s.csv`*

## 3. Full-map results

### 3.1 Every planner (T1)

Median length / ref_length_nearopt, raw and after the shortcut pass, by stratum; sampling planners median
over seeds per query. OMPL time-budgeted rows carry the binding-overhead caveat of section 3.9.
T1. Every full-map planner against ref_length_nearopt; raw and shortcut (the exact shortcut pass) as separate columns; sampling planners: median over seeds per query.

| planner | family | queries | success | raw_median | raw_iqr | shortcut_median | shortcut_iqr | raw_short | raw_medium | raw_long | shortcut_short | shortcut_medium | shortcut_long |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Theta* | own_grid | 1620 | 1 | 1.028 | 1.0173-1.0489 | 1.011 | 1.0047-1.0241 | 1.055 | 1.027 | 1.018 | 1.024 | 1.009 | 1.007 |
| Lazy Theta* | own_grid | 1620 | 1 | 1.029 | 1.0175-1.0491 | 1.011 | 1.0048-1.0239 | 1.056 | 1.028 | 1.018 | 1.023 | 1.009 | 1.007 |
| Field D* | own_grid | 1620 | 0.9975 | 1.042 | 1.0289-1.0621 | 1.009 | 1.0042-1.0185 | 1.07 | 1.04 | 1.03 | 1.017 | 1.008 | 1.006 |
| Field D* (climb cost) | own_grid | 1620 | 1 | 1.046 | 1.0308-1.0688 | 1.011 | 1.0047-1.0232 | 1.072 | 1.044 | 1.032 | 1.018 | 1.01 | 1.007 |
| A* | own_grid | 1620 | 1 | 1.104 | 1.0819-1.1298 | 1.021 | 1.0105-1.0387 | 1.132 | 1.102 | 1.087 | 1.028 | 1.018 | 1.018 |
| ARA* | own_grid | 1620 | 1 | 1.104 | 1.0819-1.1298 | 1.021 | 1.0105-1.0389 | 1.132 | 1.102 | 1.087 | 1.028 | 1.018 | 1.018 |
| JPS-3D | own_grid | 1620 | 1 | 1.104 | 1.0819-1.1298 | 1.034 | 1.0157-1.0573 | 1.132 | 1.102 | 1.087 | 1.043 | 1.031 | 1.029 |
| Weighted A* | own_grid | 1620 | 1 | 1.117 | 1.0918-1.1442 | 1.02 | 1.0092-1.0395 | 1.14 | 1.114 | 1.1 | 1.029 | 1.017 | 1.015 |
| 2.5D A* | own_grid | 1620 | 1 | 1.159 | 1.1081-1.2548 | 1.031 | 1.0142-1.0605 | 1.218 | 1.148 | 1.119 | 1.041 | 1.028 | 1.025 |
| GCS (Drake, Clarabel, greedy box decomposition) | gcs | 1620 | 1 | 1.045 | 1.0147-1.1210 | 1.016 | 1.0057-1.0441 | 1.017 | 1.045 | 1.117 | 1.012 | 1.015 | 1.028 |
| Our informed RRT* 5 s | own_sampling | 1620 | 1 | 1.016 | 1.0139-1.0191 | 1.003 | 1.0016-1.0047 | 1.017 | 1.016 | 1.016 | 1.003 | 1.003 | 1.003 |
| Our informed RRT* 2 s | own_sampling | 1620 | 1 | 1.018 | 1.0153-1.0218 | 1.004 | 1.0020-1.0063 | 1.019 | 1.018 | 1.018 | 1.004 | 1.003 | 1.003 |
| Our informed RRT* 0.5 s | own_sampling | 1620 | 0.999 | 1.024 | 1.0185-1.0301 | 1.007 | 1.0033-1.0119 | 1.023 | 1.024 | 1.024 | 1.007 | 1.006 | 1.006 |
| RRT-Connect | own_sampling | 1620 | 1 | 1.192 | 1.1065-1.3283 | 1.036 | 1.0120-1.0919 | 1.302 | 1.186 | 1.139 | 1.073 | 1.03 | 1.021 |
| OMPL PRM* amortised 5 s | ompl | 1620 | 0.9994 | 1.018 | 1.0147-1.0236 | 1.006 | 1.0029-1.0108 | 1.024 | 1.018 | 1.016 | 1.011 | 1.005 | 1.004 |
| OMPL PRM* amortised 2 s | ompl | 1620 | 1 | 1.022 | 1.0173-1.0294 | 1.008 | 1.0039-1.0152 | 1.03 | 1.021 | 1.018 | 1.015 | 1.007 | 1.005 |
| OMPL BIT* 60 s | ompl | 1620 | 1 | 1.025 | 1.0205-1.0296 | 1.005 | 1.0025-1.0094 | 1.026 | 1.024 | 1.024 | 1.005 | 1.005 | 1.005 |
| OMPL ABIT* 5 s | ompl | 1620 | 1 | 1.03 | 1.0250-1.0370 | 1.007 | 1.0039-1.0143 | 1.031 | 1.029 | 1.028 | 1.008 | 1.007 | 1.007 |
| OMPL PRM* amortised 0.5 s | ompl | 1620 | 1 | 1.03 | 1.0227-1.0417 | 1.013 | 1.0061-1.0245 | 1.043 | 1.028 | 1.024 | 1.025 | 1.011 | 1.008 |
| OMPL FMT* 5 s | ompl | 1620 | 0.9809 | 1.031 | 1.0234-1.0444 | 1.015 | 1.0075-1.0299 | 1.038 | 1.031 | 1.027 | 1.023 | 1.013 | 1.011 |
| OMPL BIT* 5 s | ompl | 1620 | 1 | 1.031 | 1.0263-1.0385 | 1.008 | 1.0042-1.0140 | 1.033 | 1.031 | 1.031 | 1.008 | 1.008 | 1.008 |
| OMPL LazyPRM* roadmap reuse 5 s | ompl | 1620 | 0.7947 | 1.033 | 1.0245-1.0504 | 1.011 | 1.0053-1.0241 | 1.054 | 1.03 | 1.023 | 1.027 | 1.009 | 1.005 |
| OMPL EIT* 60 s | ompl | 1620 | 1 | 1.033 | 1.0273-1.0397 | 1.008 | 1.0039-1.0141 | 1.035 | 1.032 | 1.032 | 1.008 | 1.008 | 1.008 |
| OMPL ABIT* 2 s | ompl | 1620 | 1 | 1.034 | 1.0281-1.0429 | 1.01 | 1.0049-1.0177 | 1.037 | 1.033 | 1.033 | 1.01 | 1.009 | 1.009 |
| OMPL BIT* 2 s | ompl | 1620 | 1 | 1.036 | 1.0297-1.0442 | 1.01 | 1.0053-1.0174 | 1.038 | 1.035 | 1.035 | 1.01 | 1.009 | 1.01 |
| OMPL LazyPRM* roadmap reuse 2 s | ompl | 1620 | 0.7683 | 1.036 | 1.0267-1.0577 | 1.012 | 1.0062-1.0295 | 1.062 | 1.035 | 1.025 | 1.032 | 1.01 | 1.006 |
| OMPL FMT* 2 s | ompl | 1620 | 1 | 1.039 | 1.0273-1.0572 | 1.021 | 1.0108-1.0408 | 1.049 | 1.038 | 1.032 | 1.035 | 1.02 | 1.014 |
| OMPL EIT* 5 s | ompl | 1620 | 1 | 1.04 | 1.0335-1.0492 | 1.011 | 1.0061-1.0186 | 1.042 | 1.039 | 1.039 | 1.012 | 1.011 | 1.011 |
| OMPL LazyPRM* 5 s | ompl | 1620 | 1 | 1.042 | 1.0282-1.0663 | 1.025 | 1.0129-1.0480 | 1.054 | 1.039 | 1.035 | 1.04 | 1.023 | 1.019 |
| OMPL PRM* 5 s | ompl | 1620 | 1 | 1.043 | 1.0296-1.0659 | 1.025 | 1.0132-1.0476 | 1.064 | 1.042 | 1.034 | 1.047 | 1.022 | 1.016 |
| OMPL LazyPRM* roadmap reuse 0.5 s | ompl | 1620 | 0.7389 | 1.044 | 1.0313-1.0737 | 1.018 | 1.0083-1.0433 | 1.082 | 1.04 | 1.029 | 1.049 | 1.013 | 1.007 |
| OMPL EIT* 2 s | ompl | 1620 | 1 | 1.044 | 1.0365-1.0554 | 1.013 | 1.0071-1.0234 | 1.047 | 1.042 | 1.044 | 1.014 | 1.012 | 1.013 |
| OMPL ABIT* 0.5 s | ompl | 1620 | 1 | 1.045 | 1.0359-1.0572 | 1.015 | 1.0078-1.0272 | 1.048 | 1.043 | 1.043 | 1.015 | 1.014 | 1.016 |
| OMPL BIT* 0.5 s | ompl | 1620 | 1 | 1.046 | 1.0375-1.0583 | 1.015 | 1.0080-1.0267 | 1.05 | 1.045 | 1.045 | 1.014 | 1.014 | 1.016 |
| OMPL AIT* 5 s | ompl | 1620 | 1 | 1.049 | 1.0402-1.0592 | 1.014 | 1.0075-1.0238 | 1.05 | 1.048 | 1.048 | 1.014 | 1.013 | 1.014 |
| OMPL LazyPRM* 2 s | ompl | 1620 | 1 | 1.051 | 1.0321-1.0816 | 1.033 | 1.0164-1.0612 | 1.066 | 1.047 | 1.044 | 1.052 | 1.028 | 1.024 |
| OMPL EIT* 0.5 s | ompl | 1620 | 1 | 1.055 | 1.0435-1.0721 | 1.018 | 1.0096-1.0341 | 1.056 | 1.052 | 1.057 | 1.02 | 1.017 | 1.019 |
| OMPL AIT* 2 s | ompl | 1620 | 1 | 1.055 | 1.0450-1.0695 | 1.018 | 1.0096-1.0310 | 1.056 | 1.055 | 1.056 | 1.018 | 1.017 | 1.019 |
| OMPL PRM* 2 s | ompl | 1620 | 1 | 1.056 | 1.0375-1.0882 | 1.035 | 1.0185-1.0675 | 1.084 | 1.055 | 1.042 | 1.067 | 1.032 | 1.021 |
| OMPL FMT* 0.5 s | ompl | 1620 | 1 | 1.059 | 1.0378-1.0945 | 1.041 | 1.0185-1.0767 | 1.08 | 1.056 | 1.047 | 1.066 | 1.036 | 1.025 |
| OMPL LazyPRM* 0.5 s | ompl | 1620 | 1 | 1.065 | 1.0411-1.1154 | 1.049 | 1.0245-1.0982 | 1.095 | 1.057 | 1.052 | 1.078 | 1.041 | 1.033 |
| OMPL AIT* 0.5 s | ompl | 1620 | 0.9981 | 1.073 | 1.0579-1.0989 | 1.027 | 1.0144-1.0498 | 1.074 | 1.071 | 1.074 | 1.027 | 1.025 | 1.028 |
| OMPL PRM* 0.5 s | ompl | 1620 | 1 | 1.083 | 1.0503-1.1453 | 1.062 | 1.0314-1.1309 | 1.147 | 1.077 | 1.058 | 1.138 | 1.052 | 1.036 |
| OMPL Informed RRT* 5 s | ompl | 1620 | 0.9724 | 1.381 | 1.2625-1.5092 | 1.059 | 1.0227-1.1311 | 1.157 | 1.461 | 1.381 | 1.032 | 1.09 | 1.055 |
| OMPL Informed RRT* 2 s | ompl | 1620 | 0.9364 | 1.42 | 1.3208-1.5540 | 1.075 | 1.0332-1.1574 | 1.444 | 1.468 | 1.382 | 1.098 | 1.091 | 1.055 |
| OMPL Informed RRT* 0.5 s | ompl | 1620 | 0.8475 | 1.435 | 1.3433-1.5763 | 1.081 | 1.0395-1.1690 | 1.526 | 1.472 | 1.375 | 1.132 | 1.09 | 1.053 |
| OMPL RRT* 0.5 s | ompl | 1620 | 0.8368 | 1.453 | 1.3616-1.5947 | 1.088 | 1.0417-1.1745 | 1.548 | 1.476 | 1.369 | 1.156 | 1.094 | 1.052 |
| OMPL RRT* 5 s | ompl | 1620 | 0.9689 | 1.457 | 1.3633-1.6162 | 1.09 | 1.0430-1.1783 | 1.551 | 1.487 | 1.372 | 1.158 | 1.094 | 1.055 |
| OMPL RRT* 2 s | ompl | 1620 | 0.929 | 1.458 | 1.3663-1.6141 | 1.09 | 1.0431-1.1766 | 1.553 | 1.487 | 1.373 | 1.157 | 1.094 | 1.055 |
| OMPL RRT 0.5 s | ompl | 1620 | 0.994 | 1.469 | 1.3692-1.6341 | 1.089 | 1.0410-1.1770 | 1.609 | 1.485 | 1.398 | 1.161 | 1.09 | 1.054 |
| OMPL RRT 2 s | ompl | 1620 | 0.9996 | 1.47 | 1.3692-1.6339 | 1.089 | 1.0410-1.1767 | 1.609 | 1.486 | 1.398 | 1.161 | 1.09 | 1.054 |
| OMPL RRT 5 s | ompl | 1620 | 1 | 1.47 | 1.3692-1.6339 | 1.089 | 1.0410-1.1765 | 1.609 | 1.486 | 1.398 | 1.161 | 1.09 | 1.054 |

*Source: `results/tables/t1_all_planners.csv`*

By city type (raw, then shortcut):

| planner | d0.2 h30 cv0.0 | d0.2 h30 cv0.5 | d0.2 h30 cv1.0 | d0.2 h60 cv0.0 | d0.2 h60 cv0.5 | d0.2 h60 cv1.0 | d0.4 h30 cv0.0 | d0.4 h30 cv0.5 | d0.4 h30 cv1.0 | d0.4 h60 cv0.0 | d0.4 h60 cv0.5 | d0.4 h60 cv1.0 | d0.6 h30 cv0.0 | d0.6 h30 cv0.5 | d0.6 h30 cv1.0 | d0.6 h60 cv0.0 | d0.6 h60 cv0.5 | d0.6 h60 cv1.0 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Theta* | 1.025 | 1.024 | 1.022 | 1.026 | 1.025 | 1.026 | 1.028 | 1.023 | 1.025 | 1.035 | 1.027 | 1.029 | 1.031 | 1.029 | 1.026 | 1.045 | 1.037 | 1.038 |
| Lazy Theta* | 1.025 | 1.024 | 1.022 | 1.027 | 1.025 | 1.026 | 1.028 | 1.023 | 1.026 | 1.034 | 1.027 | 1.029 | 1.032 | 1.029 | 1.026 | 1.046 | 1.038 | 1.039 |
| Field D* | 1.038 | 1.037 | 1.035 | 1.04 | 1.039 | 1.04 | 1.041 | 1.035 | 1.039 | 1.044 | 1.044 | 1.039 | 1.05 | 1.045 | 1.038 | 1.054 | 1.051 | 1.053 |
| Field D* (climb cost) | 1.04 | 1.038 | 1.043 | 1.042 | 1.04 | 1.042 | 1.045 | 1.038 | 1.045 | 1.047 | 1.048 | 1.04 | 1.059 | 1.053 | 1.047 | 1.058 | 1.054 | 1.066 |
| A* | 1.099 | 1.097 | 1.101 | 1.095 | 1.097 | 1.104 | 1.105 | 1.104 | 1.106 | 1.106 | 1.104 | 1.096 | 1.117 | 1.113 | 1.097 | 1.111 | 1.107 | 1.11 |
| ARA* | 1.099 | 1.097 | 1.101 | 1.095 | 1.097 | 1.104 | 1.105 | 1.104 | 1.106 | 1.106 | 1.104 | 1.096 | 1.117 | 1.113 | 1.097 | 1.111 | 1.107 | 1.11 |
| JPS-3D | 1.099 | 1.097 | 1.101 | 1.095 | 1.097 | 1.104 | 1.105 | 1.104 | 1.106 | 1.106 | 1.104 | 1.096 | 1.117 | 1.113 | 1.097 | 1.111 | 1.107 | 1.11 |
| Weighted A* | 1.111 | 1.105 | 1.113 | 1.107 | 1.107 | 1.111 | 1.113 | 1.116 | 1.113 | 1.116 | 1.127 | 1.11 | 1.134 | 1.132 | 1.116 | 1.131 | 1.126 | 1.133 |
| 2.5D A* | 1.148 | 1.143 | 1.141 | 1.156 | 1.16 | 1.147 | 1.158 | 1.176 | 1.155 | 1.173 | 1.162 | 1.148 | 1.194 | 1.193 | 1.153 | 1.163 | 1.153 | 1.157 |
| GCS (Drake, Clarabel, greedy box decomposition) | 1.023 | 1.04 | 1.033 | 1.045 | 1.052 | 1.026 | 1.05 | 1.049 | 1.052 | 1.068 | 1.037 | 1.041 | 1.047 | 1.064 | 1.039 | 1.091 | 1.072 | 1.072 |
| Our informed RRT* 5 s | 1.016 | 1.015 | 1.016 | 1.016 | 1.016 | 1.016 | 1.016 | 1.016 | 1.014 | 1.016 | 1.016 | 1.017 | 1.018 | 1.017 | 1.016 | 1.019 | 1.018 | 1.018 |
| Our informed RRT* 2 s | 1.018 | 1.017 | 1.018 | 1.019 | 1.018 | 1.018 | 1.018 | 1.018 | 1.016 | 1.018 | 1.018 | 1.019 | 1.02 | 1.018 | 1.018 | 1.022 | 1.02 | 1.02 |
| Our informed RRT* 0.5 s | 1.021 | 1.022 | 1.023 | 1.023 | 1.024 | 1.025 | 1.025 | 1.024 | 1.019 | 1.024 | 1.022 | 1.024 | 1.027 | 1.024 | 1.024 | 1.03 | 1.026 | 1.027 |
| RRT-Connect | 1.143 | 1.112 | 1.147 | 1.164 | 1.198 | 1.137 | 1.18 | 1.179 | 1.154 | 1.261 | 1.208 | 1.185 | 1.216 | 1.205 | 1.158 | 1.279 | 1.237 | 1.262 |
| OMPL PRM* amortised 5 s | 1.017 | 1.016 | 1.017 | 1.018 | 1.018 | 1.016 | 1.016 | 1.017 | 1.018 | 1.018 | 1.018 | 1.017 | 1.02 | 1.019 | 1.017 | 1.022 | 1.022 | 1.023 |
| OMPL PRM* amortised 2 s | 1.021 | 1.018 | 1.02 | 1.022 | 1.021 | 1.018 | 1.019 | 1.02 | 1.021 | 1.022 | 1.022 | 1.021 | 1.024 | 1.022 | 1.02 | 1.026 | 1.027 | 1.027 |
| OMPL BIT* 60 s | 1.024 | 1.022 | 1.023 | 1.024 | 1.023 | 1.023 | 1.025 | 1.024 | 1.023 | 1.026 | 1.026 | 1.025 | 1.027 | 1.025 | 1.025 | 1.028 | 1.027 | 1.026 |
| OMPL ABIT* 5 s | 1.028 | 1.027 | 1.028 | 1.029 | 1.028 | 1.029 | 1.027 | 1.029 | 1.028 | 1.031 | 1.03 | 1.029 | 1.033 | 1.031 | 1.029 | 1.035 | 1.035 | 1.036 |
| OMPL PRM* amortised 0.5 s | 1.027 | 1.026 | 1.027 | 1.03 | 1.033 | 1.025 | 1.026 | 1.028 | 1.029 | 1.033 | 1.03 | 1.029 | 1.034 | 1.031 | 1.026 | 1.037 | 1.038 | 1.038 |
| OMPL FMT* 5 s | 1.029 | 1.026 | 1.026 | 1.029 | 1.029 | 1.027 | 1.03 | 1.029 | 1.029 | 1.031 | 1.032 | 1.032 | 1.036 | 1.033 | 1.032 | 1.04 | 1.04 | 1.035 |
| OMPL BIT* 5 s | 1.03 | 1.028 | 1.031 | 1.03 | 1.03 | 1.029 | 1.031 | 1.032 | 1.03 | 1.033 | 1.031 | 1.03 | 1.035 | 1.033 | 1.031 | 1.036 | 1.037 | 1.036 |
| OMPL LazyPRM* roadmap reuse 5 s | 1.03 | 1.029 | 1.03 | 1.034 | 1.03 | 1.029 | 1.032 | 1.031 | 1.03 | 1.038 | 1.031 | 1.03 | 1.038 | 1.035 | 1.032 | 1.043 | 1.041 | 1.041 |
| OMPL EIT* 60 s | 1.031 | 1.03 | 1.033 | 1.031 | 1.032 | 1.029 | 1.032 | 1.032 | 1.032 | 1.034 | 1.033 | 1.033 | 1.036 | 1.035 | 1.033 | 1.034 | 1.036 | 1.036 |
| OMPL ABIT* 2 s | 1.032 | 1.031 | 1.032 | 1.034 | 1.031 | 1.033 | 1.033 | 1.034 | 1.032 | 1.035 | 1.034 | 1.034 | 1.04 | 1.038 | 1.033 | 1.04 | 1.041 | 1.039 |
| OMPL BIT* 2 s | 1.034 | 1.032 | 1.034 | 1.034 | 1.034 | 1.033 | 1.035 | 1.035 | 1.033 | 1.038 | 1.037 | 1.035 | 1.039 | 1.039 | 1.036 | 1.042 | 1.042 | 1.04 |
| OMPL LazyPRM* roadmap reuse 2 s | 1.035 | 1.032 | 1.034 | 1.036 | 1.035 | 1.034 | 1.034 | 1.035 | 1.031 | 1.04 | 1.036 | 1.034 | 1.039 | 1.036 | 1.034 | 1.052 | 1.052 | 1.045 |
| OMPL FMT* 2 s | 1.034 | 1.032 | 1.034 | 1.034 | 1.034 | 1.034 | 1.04 | 1.035 | 1.034 | 1.042 | 1.039 | 1.038 | 1.045 | 1.043 | 1.041 | 1.052 | 1.051 | 1.048 |
| OMPL EIT* 5 s | 1.039 | 1.035 | 1.038 | 1.038 | 1.039 | 1.038 | 1.041 | 1.039 | 1.037 | 1.041 | 1.043 | 1.041 | 1.047 | 1.04 | 1.039 | 1.048 | 1.045 | 1.046 |
| OMPL LazyPRM* 5 s | 1.034 | 1.031 | 1.033 | 1.04 | 1.037 | 1.036 | 1.042 | 1.041 | 1.037 | 1.049 | 1.045 | 1.042 | 1.052 | 1.049 | 1.038 | 1.07 | 1.06 | 1.057 |
| OMPL PRM* 5 s | 1.044 | 1.036 | 1.039 | 1.037 | 1.039 | 1.035 | 1.041 | 1.041 | 1.038 | 1.045 | 1.043 | 1.044 | 1.052 | 1.052 | 1.042 | 1.056 | 1.056 | 1.052 |
| OMPL LazyPRM* roadmap reuse 0.5 s | 1.038 | 1.037 | 1.038 | 1.049 | 1.043 | 1.041 | 1.039 | 1.042 | 1.041 | 1.047 | 1.043 | 1.046 | 1.049 | 1.051 | 1.038 | 1.073 | 1.059 | 1.061 |
| OMPL EIT* 2 s | 1.042 | 1.039 | 1.042 | 1.042 | 1.043 | 1.042 | 1.043 | 1.044 | 1.041 | 1.048 | 1.047 | 1.044 | 1.052 | 1.045 | 1.043 | 1.052 | 1.051 | 1.051 |
| OMPL ABIT* 0.5 s | 1.041 | 1.04 | 1.042 | 1.043 | 1.042 | 1.042 | 1.045 | 1.044 | 1.04 | 1.048 | 1.046 | 1.046 | 1.051 | 1.046 | 1.045 | 1.056 | 1.055 | 1.048 |
| OMPL BIT* 0.5 s | 1.044 | 1.042 | 1.044 | 1.044 | 1.044 | 1.043 | 1.045 | 1.046 | 1.044 | 1.048 | 1.048 | 1.045 | 1.053 | 1.051 | 1.045 | 1.054 | 1.055 | 1.052 |
| OMPL AIT* 5 s | 1.046 | 1.045 | 1.046 | 1.049 | 1.046 | 1.046 | 1.048 | 1.05 | 1.049 | 1.051 | 1.05 | 1.049 | 1.051 | 1.05 | 1.045 | 1.055 | 1.056 | 1.053 |
| OMPL LazyPRM* 2 s | 1.04 | 1.036 | 1.04 | 1.047 | 1.044 | 1.044 | 1.052 | 1.047 | 1.043 | 1.068 | 1.057 | 1.049 | 1.063 | 1.057 | 1.045 | 1.088 | 1.072 | 1.064 |
| OMPL EIT* 0.5 s | 1.052 | 1.047 | 1.051 | 1.052 | 1.05 | 1.05 | 1.055 | 1.052 | 1.051 | 1.059 | 1.058 | 1.058 | 1.063 | 1.056 | 1.054 | 1.067 | 1.065 | 1.065 |
| OMPL AIT* 2 s | 1.056 | 1.051 | 1.054 | 1.056 | 1.052 | 1.052 | 1.056 | 1.056 | 1.054 | 1.06 | 1.057 | 1.055 | 1.058 | 1.055 | 1.053 | 1.067 | 1.067 | 1.059 |
| OMPL PRM* 2 s | 1.054 | 1.044 | 1.048 | 1.047 | 1.046 | 1.049 | 1.056 | 1.056 | 1.052 | 1.06 | 1.053 | 1.056 | 1.065 | 1.061 | 1.056 | 1.084 | 1.077 | 1.071 |
| OMPL FMT* 0.5 s | 1.056 | 1.048 | 1.047 | 1.055 | 1.049 | 1.047 | 1.052 | 1.049 | 1.048 | 1.068 | 1.067 | 1.057 | 1.073 | 1.061 | 1.057 | 1.091 | 1.079 | 1.07 |
| OMPL LazyPRM* 0.5 s | 1.053 | 1.048 | 1.047 | 1.069 | 1.051 | 1.048 | 1.058 | 1.061 | 1.054 | 1.081 | 1.074 | 1.065 | 1.086 | 1.076 | 1.064 | 1.141 | 1.105 | 1.088 |
| OMPL AIT* 0.5 s | 1.069 | 1.069 | 1.067 | 1.075 | 1.067 | 1.063 | 1.07 | 1.071 | 1.069 | 1.083 | 1.078 | 1.074 | 1.079 | 1.078 | 1.068 | 1.101 | 1.098 | 1.081 |
| OMPL PRM* 0.5 s | 1.071 | 1.057 | 1.063 | 1.076 | 1.07 | 1.064 | 1.082 | 1.068 | 1.063 | 1.113 | 1.089 | 1.082 | 1.1 | 1.091 | 1.073 | 1.146 | 1.111 | 1.113 |
| OMPL Informed RRT* 5 s | 1.379 | 1.33 | 1.393 | 1.368 | 1.389 | 1.347 | 1.399 | 1.345 | 1.362 | 1.415 | 1.409 | 1.406 | 1.359 | 1.369 | 1.388 | 1.404 | 1.434 | 1.402 |
| OMPL Informed RRT* 2 s | 1.395 | 1.386 | 1.432 | 1.403 | 1.436 | 1.406 | 1.452 | 1.395 | 1.386 | 1.481 | 1.448 | 1.447 | 1.398 | 1.406 | 1.414 | 1.427 | 1.47 | 1.437 |
| OMPL Informed RRT* 0.5 s | 1.404 | 1.395 | 1.45 | 1.403 | 1.446 | 1.435 | 1.441 | 1.406 | 1.415 | 1.475 | 1.451 | 1.421 | 1.41 | 1.443 | 1.414 | 1.43 | 1.466 | 1.469 |
| OMPL RRT* 0.5 s | 1.441 | 1.41 | 1.451 | 1.481 | 1.413 | 1.46 | 1.425 | 1.453 | 1.432 | 1.476 | 1.439 | 1.452 | 1.433 | 1.49 | 1.43 | 1.522 | 1.495 | 1.479 |
| OMPL RRT* 5 s | 1.44 | 1.416 | 1.448 | 1.5 | 1.422 | 1.465 | 1.438 | 1.442 | 1.436 | 1.473 | 1.458 | 1.481 | 1.43 | 1.488 | 1.441 | 1.519 | 1.516 | 1.48 |
| OMPL RRT* 2 s | 1.439 | 1.414 | 1.448 | 1.484 | 1.417 | 1.462 | 1.438 | 1.445 | 1.449 | 1.469 | 1.458 | 1.481 | 1.435 | 1.488 | 1.442 | 1.516 | 1.516 | 1.488 |
| OMPL RRT 0.5 s | 1.464 | 1.401 | 1.467 | 1.479 | 1.465 | 1.478 | 1.432 | 1.461 | 1.429 | 1.556 | 1.458 | 1.501 | 1.451 | 1.488 | 1.453 | 1.543 | 1.514 | 1.467 |
| OMPL RRT 2 s | 1.464 | 1.401 | 1.467 | 1.479 | 1.465 | 1.478 | 1.432 | 1.461 | 1.429 | 1.556 | 1.458 | 1.501 | 1.455 | 1.482 | 1.453 | 1.543 | 1.514 | 1.467 |
| OMPL RRT 5 s | 1.464 | 1.401 | 1.467 | 1.479 | 1.465 | 1.478 | 1.432 | 1.461 | 1.429 | 1.556 | 1.458 | 1.501 | 1.455 | 1.482 | 1.453 | 1.543 | 1.514 | 1.467 |

*Source: `results/tables/t1_by_city_raw.csv`*

| planner | d0.2 h30 cv0.0 | d0.2 h30 cv0.5 | d0.2 h30 cv1.0 | d0.2 h60 cv0.0 | d0.2 h60 cv0.5 | d0.2 h60 cv1.0 | d0.4 h30 cv0.0 | d0.4 h30 cv0.5 | d0.4 h30 cv1.0 | d0.4 h60 cv0.0 | d0.4 h60 cv0.5 | d0.4 h60 cv1.0 | d0.6 h30 cv0.0 | d0.6 h30 cv0.5 | d0.6 h30 cv1.0 | d0.6 h60 cv0.0 | d0.6 h60 cv0.5 | d0.6 h60 cv1.0 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Theta* | 1.009 | 1.008 | 1.008 | 1.008 | 1.008 | 1.007 | 1.008 | 1.009 | 1.008 | 1.014 | 1.012 | 1.011 | 1.014 | 1.012 | 1.01 | 1.028 | 1.018 | 1.021 |
| Lazy Theta* | 1.008 | 1.008 | 1.008 | 1.008 | 1.008 | 1.007 | 1.009 | 1.01 | 1.008 | 1.013 | 1.012 | 1.012 | 1.014 | 1.013 | 1.01 | 1.029 | 1.018 | 1.021 |
| Field D* | 1.008 | 1.006 | 1.007 | 1.008 | 1.007 | 1.006 | 1.009 | 1.008 | 1.008 | 1.011 | 1.012 | 1.011 | 1.012 | 1.009 | 1.008 | 1.021 | 1.014 | 1.015 |
| Field D* (climb cost) | 1.008 | 1.006 | 1.009 | 1.009 | 1.007 | 1.006 | 1.01 | 1.01 | 1.011 | 1.011 | 1.013 | 1.011 | 1.016 | 1.013 | 1.01 | 1.022 | 1.015 | 1.024 |
| A* | 1.019 | 1.017 | 1.015 | 1.018 | 1.017 | 1.02 | 1.02 | 1.019 | 1.019 | 1.024 | 1.024 | 1.02 | 1.028 | 1.021 | 1.019 | 1.034 | 1.03 | 1.034 |
| ARA* | 1.019 | 1.017 | 1.015 | 1.018 | 1.018 | 1.02 | 1.02 | 1.019 | 1.019 | 1.024 | 1.024 | 1.02 | 1.028 | 1.021 | 1.019 | 1.034 | 1.03 | 1.035 |
| JPS-3D | 1.022 | 1.028 | 1.029 | 1.028 | 1.024 | 1.035 | 1.035 | 1.03 | 1.03 | 1.033 | 1.034 | 1.038 | 1.04 | 1.037 | 1.033 | 1.05 | 1.043 | 1.046 |
| Weighted A* | 1.013 | 1.014 | 1.013 | 1.017 | 1.016 | 1.013 | 1.021 | 1.018 | 1.015 | 1.026 | 1.024 | 1.018 | 1.024 | 1.021 | 1.02 | 1.04 | 1.033 | 1.035 |
| 2.5D A* | 1.023 | 1.024 | 1.025 | 1.023 | 1.024 | 1.027 | 1.026 | 1.026 | 1.022 | 1.032 | 1.035 | 1.032 | 1.042 | 1.037 | 1.037 | 1.049 | 1.041 | 1.05 |
| GCS (Drake, Clarabel, greedy box decomposition) | 1.011 | 1.013 | 1.011 | 1.014 | 1.015 | 1.01 | 1.017 | 1.012 | 1.016 | 1.027 | 1.019 | 1.017 | 1.018 | 1.024 | 1.014 | 1.041 | 1.038 | 1.027 |
| Our informed RRT* 5 s | 1.002 | 1.002 | 1.002 | 1.003 | 1.002 | 1.003 | 1.002 | 1.002 | 1.002 | 1.003 | 1.003 | 1.003 | 1.004 | 1.003 | 1.003 | 1.005 | 1.005 | 1.004 |
| Our informed RRT* 2 s | 1.003 | 1.003 | 1.003 | 1.004 | 1.003 | 1.003 | 1.003 | 1.003 | 1.002 | 1.004 | 1.004 | 1.004 | 1.005 | 1.004 | 1.003 | 1.007 | 1.006 | 1.006 |
| Our informed RRT* 0.5 s | 1.006 | 1.005 | 1.006 | 1.006 | 1.006 | 1.006 | 1.006 | 1.006 | 1.004 | 1.006 | 1.005 | 1.007 | 1.01 | 1.007 | 1.006 | 1.012 | 1.01 | 1.01 |
| RRT-Connect | 1.022 | 1.014 | 1.023 | 1.029 | 1.031 | 1.023 | 1.032 | 1.03 | 1.019 | 1.069 | 1.046 | 1.032 | 1.052 | 1.043 | 1.025 | 1.087 | 1.059 | 1.066 |
| OMPL PRM* amortised 5 s | 1.006 | 1.004 | 1.005 | 1.004 | 1.004 | 1.004 | 1.005 | 1.006 | 1.005 | 1.007 | 1.006 | 1.006 | 1.007 | 1.006 | 1.005 | 1.009 | 1.009 | 1.01 |
| OMPL PRM* amortised 2 s | 1.007 | 1.005 | 1.007 | 1.007 | 1.007 | 1.005 | 1.007 | 1.007 | 1.006 | 1.009 | 1.008 | 1.008 | 1.01 | 1.008 | 1.008 | 1.012 | 1.014 | 1.013 |
| OMPL BIT* 60 s | 1.005 | 1.004 | 1.004 | 1.004 | 1.005 | 1.004 | 1.004 | 1.005 | 1.004 | 1.007 | 1.005 | 1.006 | 1.007 | 1.006 | 1.004 | 1.008 | 1.008 | 1.008 |
| OMPL ABIT* 5 s | 1.006 | 1.005 | 1.006 | 1.006 | 1.006 | 1.006 | 1.007 | 1.007 | 1.006 | 1.009 | 1.008 | 1.009 | 1.011 | 1.008 | 1.006 | 1.014 | 1.014 | 1.011 |
| OMPL PRM* amortised 0.5 s | 1.011 | 1.008 | 1.011 | 1.011 | 1.013 | 1.008 | 1.01 | 1.011 | 1.01 | 1.015 | 1.014 | 1.013 | 1.017 | 1.012 | 1.011 | 1.021 | 1.02 | 1.02 |
| OMPL FMT* 5 s | 1.013 | 1.01 | 1.012 | 1.012 | 1.012 | 1.011 | 1.013 | 1.013 | 1.013 | 1.018 | 1.015 | 1.018 | 1.021 | 1.017 | 1.014 | 1.026 | 1.023 | 1.021 |
| OMPL BIT* 5 s | 1.007 | 1.006 | 1.006 | 1.007 | 1.007 | 1.006 | 1.007 | 1.007 | 1.006 | 1.009 | 1.009 | 1.008 | 1.012 | 1.009 | 1.007 | 1.013 | 1.013 | 1.011 |
| OMPL LazyPRM* roadmap reuse 5 s | 1.01 | 1.008 | 1.008 | 1.012 | 1.009 | 1.009 | 1.01 | 1.011 | 1.008 | 1.013 | 1.01 | 1.011 | 1.015 | 1.012 | 1.011 | 1.021 | 1.016 | 1.016 |
| OMPL EIT* 60 s | 1.008 | 1.006 | 1.007 | 1.005 | 1.007 | 1.006 | 1.006 | 1.008 | 1.006 | 1.009 | 1.008 | 1.008 | 1.009 | 1.01 | 1.007 | 1.013 | 1.009 | 1.013 |
| OMPL ABIT* 2 s | 1.007 | 1.006 | 1.008 | 1.007 | 1.007 | 1.008 | 1.008 | 1.01 | 1.008 | 1.011 | 1.01 | 1.01 | 1.013 | 1.01 | 1.008 | 1.017 | 1.016 | 1.016 |
| OMPL BIT* 2 s | 1.007 | 1.006 | 1.008 | 1.009 | 1.008 | 1.008 | 1.009 | 1.009 | 1.008 | 1.011 | 1.011 | 1.009 | 1.013 | 1.012 | 1.009 | 1.017 | 1.016 | 1.013 |
| OMPL LazyPRM* roadmap reuse 2 s | 1.014 | 1.008 | 1.01 | 1.011 | 1.01 | 1.009 | 1.01 | 1.012 | 1.011 | 1.017 | 1.012 | 1.013 | 1.017 | 1.014 | 1.01 | 1.024 | 1.019 | 1.021 |
| OMPL FMT* 2 s | 1.018 | 1.014 | 1.018 | 1.016 | 1.018 | 1.016 | 1.019 | 1.018 | 1.015 | 1.026 | 1.022 | 1.024 | 1.028 | 1.026 | 1.02 | 1.036 | 1.037 | 1.031 |
| OMPL EIT* 5 s | 1.008 | 1.008 | 1.01 | 1.009 | 1.01 | 1.009 | 1.011 | 1.011 | 1.008 | 1.015 | 1.013 | 1.011 | 1.013 | 1.011 | 1.01 | 1.017 | 1.016 | 1.017 |
| OMPL LazyPRM* 5 s | 1.017 | 1.015 | 1.019 | 1.024 | 1.022 | 1.02 | 1.027 | 1.024 | 1.02 | 1.032 | 1.029 | 1.028 | 1.035 | 1.027 | 1.021 | 1.058 | 1.044 | 1.039 |
| OMPL PRM* 5 s | 1.02 | 1.019 | 1.016 | 1.018 | 1.021 | 1.02 | 1.024 | 1.024 | 1.02 | 1.028 | 1.028 | 1.026 | 1.031 | 1.031 | 1.022 | 1.043 | 1.041 | 1.034 |
| OMPL LazyPRM* roadmap reuse 0.5 s | 1.013 | 1.014 | 1.014 | 1.022 | 1.015 | 1.013 | 1.017 | 1.014 | 1.014 | 1.019 | 1.014 | 1.019 | 1.026 | 1.021 | 1.017 | 1.041 | 1.035 | 1.028 |
| OMPL EIT* 2 s | 1.011 | 1.008 | 1.012 | 1.012 | 1.012 | 1.01 | 1.012 | 1.014 | 1.01 | 1.017 | 1.016 | 1.015 | 1.016 | 1.012 | 1.011 | 1.021 | 1.022 | 1.02 |
| OMPL ABIT* 0.5 s | 1.013 | 1.01 | 1.012 | 1.013 | 1.012 | 1.012 | 1.013 | 1.013 | 1.012 | 1.02 | 1.016 | 1.017 | 1.021 | 1.017 | 1.016 | 1.027 | 1.027 | 1.02 |
| OMPL BIT* 0.5 s | 1.011 | 1.01 | 1.013 | 1.012 | 1.013 | 1.011 | 1.015 | 1.013 | 1.012 | 1.02 | 1.013 | 1.016 | 1.02 | 1.018 | 1.012 | 1.026 | 1.022 | 1.02 |
| OMPL AIT* 5 s | 1.012 | 1.009 | 1.01 | 1.012 | 1.011 | 1.011 | 1.015 | 1.014 | 1.012 | 1.018 | 1.014 | 1.015 | 1.017 | 1.015 | 1.014 | 1.024 | 1.022 | 1.02 |
| OMPL LazyPRM* 2 s | 1.026 | 1.022 | 1.025 | 1.024 | 1.025 | 1.025 | 1.033 | 1.025 | 1.027 | 1.047 | 1.042 | 1.035 | 1.043 | 1.037 | 1.028 | 1.07 | 1.058 | 1.048 |
| OMPL EIT* 0.5 s | 1.015 | 1.011 | 1.014 | 1.015 | 1.016 | 1.014 | 1.018 | 1.018 | 1.012 | 1.024 | 1.021 | 1.024 | 1.026 | 1.02 | 1.016 | 1.03 | 1.032 | 1.027 |
| OMPL AIT* 2 s | 1.016 | 1.011 | 1.013 | 1.015 | 1.014 | 1.014 | 1.018 | 1.018 | 1.016 | 1.021 | 1.02 | 1.019 | 1.022 | 1.02 | 1.016 | 1.03 | 1.032 | 1.027 |
| OMPL PRM* 2 s | 1.029 | 1.024 | 1.029 | 1.029 | 1.027 | 1.028 | 1.032 | 1.034 | 1.031 | 1.043 | 1.036 | 1.036 | 1.043 | 1.039 | 1.036 | 1.067 | 1.048 | 1.048 |
| OMPL FMT* 0.5 s | 1.037 | 1.022 | 1.027 | 1.036 | 1.031 | 1.029 | 1.04 | 1.034 | 1.032 | 1.056 | 1.048 | 1.039 | 1.051 | 1.043 | 1.038 | 1.067 | 1.065 | 1.054 |
| OMPL LazyPRM* 0.5 s | 1.041 | 1.028 | 1.037 | 1.049 | 1.034 | 1.033 | 1.042 | 1.046 | 1.036 | 1.074 | 1.051 | 1.043 | 1.07 | 1.055 | 1.043 | 1.119 | 1.086 | 1.071 |
| OMPL AIT* 0.5 s | 1.023 | 1.018 | 1.017 | 1.026 | 1.026 | 1.021 | 1.024 | 1.025 | 1.023 | 1.036 | 1.032 | 1.031 | 1.035 | 1.027 | 1.024 | 1.051 | 1.054 | 1.038 |
| OMPL PRM* 0.5 s | 1.047 | 1.037 | 1.048 | 1.049 | 1.056 | 1.042 | 1.057 | 1.05 | 1.043 | 1.085 | 1.066 | 1.061 | 1.085 | 1.072 | 1.054 | 1.132 | 1.107 | 1.096 |
| OMPL Informed RRT* 5 s | 1.056 | 1.046 | 1.048 | 1.049 | 1.065 | 1.051 | 1.056 | 1.039 | 1.037 | 1.092 | 1.074 | 1.077 | 1.06 | 1.052 | 1.064 | 1.102 | 1.085 | 1.099 |
| OMPL Informed RRT* 2 s | 1.066 | 1.051 | 1.053 | 1.06 | 1.09 | 1.077 | 1.069 | 1.064 | 1.052 | 1.132 | 1.096 | 1.091 | 1.067 | 1.077 | 1.071 | 1.129 | 1.104 | 1.107 |
| OMPL Informed RRT* 0.5 s | 1.07 | 1.057 | 1.059 | 1.07 | 1.096 | 1.082 | 1.07 | 1.08 | 1.057 | 1.131 | 1.103 | 1.104 | 1.067 | 1.086 | 1.072 | 1.132 | 1.106 | 1.116 |
| OMPL RRT* 0.5 s | 1.068 | 1.06 | 1.069 | 1.092 | 1.098 | 1.068 | 1.072 | 1.069 | 1.056 | 1.155 | 1.086 | 1.094 | 1.084 | 1.087 | 1.083 | 1.138 | 1.118 | 1.14 |
| OMPL RRT* 5 s | 1.06 | 1.065 | 1.065 | 1.093 | 1.104 | 1.065 | 1.072 | 1.069 | 1.056 | 1.155 | 1.085 | 1.099 | 1.088 | 1.09 | 1.086 | 1.135 | 1.119 | 1.139 |
| OMPL RRT* 2 s | 1.061 | 1.064 | 1.065 | 1.094 | 1.103 | 1.065 | 1.072 | 1.068 | 1.056 | 1.149 | 1.086 | 1.098 | 1.089 | 1.09 | 1.082 | 1.139 | 1.123 | 1.138 |
| OMPL RRT 0.5 s | 1.08 | 1.056 | 1.063 | 1.069 | 1.088 | 1.067 | 1.069 | 1.081 | 1.062 | 1.16 | 1.103 | 1.1 | 1.085 | 1.093 | 1.082 | 1.135 | 1.118 | 1.131 |
| OMPL RRT 2 s | 1.08 | 1.056 | 1.062 | 1.069 | 1.088 | 1.067 | 1.069 | 1.081 | 1.062 | 1.16 | 1.103 | 1.1 | 1.085 | 1.096 | 1.082 | 1.135 | 1.118 | 1.132 |
| OMPL RRT 5 s | 1.08 | 1.056 | 1.062 | 1.069 | 1.088 | 1.067 | 1.069 | 1.081 | 1.062 | 1.16 | 1.103 | 1.1 | 1.085 | 1.096 | 1.082 | 1.135 | 1.118 | 1.132 |

*Source: `results/tables/t1_by_city_shortcut.csv`*

![Quality vs effort](results/figures/quality_vs_effort.png)

### 3.2 Any-angle planners

Lazy Theta* is 6.3% shorter than A* at the median (paired Wilcoxon + Holm p < 1e-200) and as short as
Theta* (Theta* / Lazy Theta* median 1.0000, range 0.992-1.009) with five times fewer line-of-sight checks.
3D Field D* is about 6% shorter than A* but about 1% longer than Lazy Theta* raw; after the shortcut it
is slightly shorter (1.0093 vs 1.0110). Field D* is no longer than A* on 1,614 of 1,616 solved queries
(exceptions at most 0.25% longer, from the interpolation underestimating the true cost); the plain variant
timed out at the shared 10 s cap on 4 queries. That cap is wall-clock time, so on a slower machine more
queries time out (about 9% of Field D* runs in the reproduction check); with the cap lifted (`skyroute run
--no-time-cap` or `planners.wall_clock_cap: false`) the stored results are reproduced exactly. The climb-cost variant matches 2.5D A*'s low climb with
much shorter paths.
Any-angle planners (Lazy Theta*, Theta*, Field D*) with A*, 2.5D A* and our informed RRT* at 5 s.

| planner | runs | success | raw_short | raw_medium | raw_long | raw_all | shortcut_all | climb_m_median | wall_s_median | wall_s_p95 | expansions_median | cell_checks_median | segment_checks_median |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Lazy Theta* | 1620 | 1 | 1.056 | 1.028 | 1.018 | 1.029 | 1.011 | 3.902 | 0.01278 | 0.1088 | 1154 | 9.695e+04 | 0 |
| Theta* | 1620 | 1 | 1.055 | 1.027 | 1.018 | 1.028 | 1.011 | 3.984 | 0.03651 | 0.5353 | 1119 | 4.853e+05 | 0 |
| Field D* | 1620 | 0.9975 | 1.07 | 1.04 | 1.03 | 1.042 | 1.009 | 3.866 | 1.457 | 4.94 | 7.149e+04 | 9.041e+07 | 0 |
| Field D* (climb cost) | 1620 | 1 | 1.072 | 1.044 | 1.032 | 1.046 | 1.011 | 1.664 | 1.16 | 5.313 | 5.871e+04 | 7.504e+07 | 0 |
| A* | 1620 | 1 | 1.132 | 1.102 | 1.087 | 1.104 | 1.021 | 3 | 0.03223 | 0.2257 | 5853 | 3.07e+05 | 0 |
| 2.5D A* | 1620 | 1 | 1.218 | 1.148 | 1.119 | 1.159 | 1.031 | 1.738 | 0.01352 | 0.03167 | 931.5 | 1.783e+04 | 0 |
| Our informed RRT* 5 s | 4860 | 1 | 1.017 | 1.016 | 1.016 | 1.016 | 1.003 | 10.48 | 5.004 | 5.015 | 5.51e+04 | 0 | 4.396e+05 |

*Source: `results/tables/anyangle_family.csv`*

| query_id | field_dstar | astar | lazy_theta |
|---|---|---|---|
| d0.2_h60_cv0.5_s1_q06 | 95.9955 | 95.7532 | 93.0460 |
| d0.6_h30_cv0.0_s2_q17 | 168.3610 | 168.1800 | 164.0142 |

*Source: `results/tables/field_dstar_longer_than_astar.csv`*

### 3.3 A* family

ARA* and JPS-3D return exactly the A* length on every query. JPS-3D expands 3.5x fewer nodes but runs
about 5x slower than our A*: a property of this numba implementation (recursive jumps over 26 neighbours),
not of JPS-3D in general. 2.5D A* is the longest (it climbs vertically in columns) but climbs least.
A* family on the 3 m grid, all 1,620 queries (ratios = median length / ref_length_nearopt).

| planner | runs | success | raw_short | raw_medium | raw_long | raw_all | shortcut_all | climb_m_median | wall_s_median | wall_s_p95 | expansions_median | cell_checks_median | segment_checks_median |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A* | 1620 | 1 | 1.132 | 1.102 | 1.087 | 1.104 | 1.021 | 3 | 0.03223 | 0.2257 | 5853 | 3.07e+05 | 0 |
| Weighted A* | 1620 | 1 | 1.14 | 1.114 | 1.1 | 1.117 | 1.02 | 3 | 0.01153 | 0.02355 | 94 | 7390 | 0 |
| ARA* | 1620 | 1 | 1.132 | 1.102 | 1.087 | 1.104 | 1.021 | 3 | 0.128 | 0.3337 | 5965 | 5.491e+05 | 0 |
| JPS-3D | 1620 | 1 | 1.132 | 1.102 | 1.087 | 1.104 | 1.034 | 3 | 0.1806 | 3.531 | 1682 | 2.945e+05 | 0 |
| 2.5D A* | 1620 | 1 | 1.218 | 1.148 | 1.119 | 1.159 | 1.031 | 1.738 | 0.01352 | 0.03167 | 931.5 | 1.783e+04 | 0 |

*Source: `results/tables/astar_family.csv`*

### 3.4 Shortcut effects

The exact shortcut pass narrows every gap: grid planners reach about 1.01-1.03 of the reference, with less
clearance to the buildings than before the pass.
The exact shortcut pass applied to every planner's path: length ratio before and after, and the minimum clearance to the real buildings.

| planner | queries | raw_median | shortcut_median | shortcut_over_raw_median | clearance_raw_m_median | clearance_shortcut_m_median | shortcut_segment_checks_median |
|---|---|---|---|---|---|---|---|
| A* | 1620 | 1.104 | 1.021 | 0.9301 | 4.513 | 4.034 | 13 |
| Weighted A* | 1620 | 1.117 | 1.02 | 0.9195 | 4.5 | 3.761 | 15 |
| Lazy Theta* | 1620 | 1.029 | 1.011 | 0.9851 | 4.588 | 4.34 | 4 |
| 2.5D A* | 1620 | 1.159 | 1.031 | 0.905 | 4.5 | 4.319 | 12 |
| Theta* | 1620 | 1.028 | 1.011 | 0.9854 | 4.543 | 4.357 | 4 |
| ARA* | 1620 | 1.104 | 1.021 | 0.9301 | 4.513 | 4.037 | 12 |
| JPS-3D | 1620 | 1.104 | 1.034 | 0.9414 | 4.517 | 4.304 | 7 |
| Field D* | 1616 | 1.042 | 1.009 | 0.9706 | 4.861 | 2.871 | 26 |
| Field D* (climb cost) | 1620 | 1.046 | 1.011 | 0.9694 | 4.934 | 2.909 | 25 |
| Our informed RRT* 5 s | 1620 | 1.016 | 1.003 | 0.9869 | 2.682 | 2.639 | 27 |
| RRT-Connect | 1620 | 1.192 | 1.036 | 0.8783 | 2.836 | 3.354 | 15 |
| GCS (Drake, Clarabel, greedy box decomposition) | 1620 | 1.045 | 1.016 | 0.9864 | 3.59 | 3.258 | 8 |

*Source: `results/tables/shortcut_effect.csv`*

### 3.5 Sampling planners

Our informed RRT* converges to 1.016 at 5 s (1.003 after the shortcut); RRT-Connect is fast but long. In the
improvement curves, informed RRT* reaches Lazy Theta*'s length on most runs within 5 s (time-to-match table;
the Lazy Theta* time column is the wall-clock of the rerun that produced `full_map_grid`).
Own sampling planners: RRT-Connect (5 seeds) and informed RRT* at 5 s (3 seeds); median over seeds per query.

| planner | runs | success | raw_short | raw_medium | raw_long | raw_all | shortcut_all | climb_m_median | wall_s_median | wall_s_p95 | expansions_median | cell_checks_median | segment_checks_median |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| RRT-Connect | 8100 | 1 | 1.302 | 1.186 | 1.139 | 1.192 | 1.036 | 17.24 | 0.004796 | 0.01784 | 16 | 0 | 46 |
| Our informed RRT* 5 s | 4860 | 1 | 1.017 | 1.016 | 1.016 | 1.016 | 1.003 | 10.48 | 5.004 | 5.015 | 5.51e+04 | 0 | 4.396e+05 |

*Source: `results/tables/sampling_family.csv`*

Time for our informed RRT* (logged improvement curves, 1,620 queries x 3 seeds) to reach Lazy Theta*'s length (raw vs raw, standard inflation).

| tolerance | runs | matched_within_5s | matched_within_0.5s | time_to_match_s_median | time_to_match_s_p75 | time_to_match_s_p95 | lt_time_s_median | time_ratio_rrt_over_lt_median | rrt_segment_checks_median | lt_voxel_lookups_median |
|---|---|---|---|---|---|---|---|---|---|---|
| <= LT length | 4860 | 0.8288 | 0.658 | 0.03754 | 0.398 | 2.073 | 0.01239 | 3.681 | 5320 | 8.547e+04 |
| <= 1% above LT length | 4860 | 0.9947 | 0.908 | 0.02845 | 0.145 | 0.6946 | 0.01282 | 2.741 | 3386 | 9.681e+04 |

*Source: `results/tables/informed_rrt_star_time_to_match.csv`*

![Anytime by checks](results/figures/anytime_by_checks.png)

### 3.6 Lazy Theta* vs RRT* at matched clearance

At the standard 2 m inflation RRT* paths keep much less clearance (about 2.5-2.9 m) than grid paths (about
4.5 m), which flatters RRT*. Rerunning RRT* on the 18 seed-0 maps with a per-budget inflation calibrated so
its median clearance matches Lazy Theta* (all six calibrations within 0.078 m of target), the two are a
practical tie: shortcut vs shortcut the medians differ by at most 0.15% at every budget. RRT* wins short
queries, Lazy Theta* equals or beats it on long ones. The Wilcoxon tests in 3.8 call these small
differences significant, but they are practically negligible and their direction flips with the budget.
Clearance-matched comparison (18 seed-0 maps x 30 queries x 3 seeds): RRT* rerun with a per-budget box inflation calibrated so its median minimum clearance matches the Lazy Theta* variant it is compared with; ratio = RRT* / Lazy Theta* per query (median over seeds), < 1 means RRT* is shorter.

| comparison | budget_s | stratum | queries | skipped_endpoint_inside | rrt_over_ref_median | lazy_theta_over_ref_median | rrt_over_lazy_theta_median | share_rrt_shorter |
|---|---|---|---|---|---|---|---|---|
| raw RRT* vs raw Lazy Theta* | 0.5000 | all | 533 | 21 | 1.0290 | 1.0282 | 1.0020 | 0.4522 |
| raw RRT* vs raw Lazy Theta* | 0.5000 | short | 178 |  | 1.0339 | 1.0519 | 0.9819 | 0.8315 |
| raw RRT* vs raw Lazy Theta* | 0.5000 | medium | 177 |  | 1.0283 | 1.0278 | 1.0021 | 0.4237 |
| raw RRT* vs raw Lazy Theta* | 0.5000 | long | 178 |  | 1.0262 | 1.0176 | 1.0097 | 0.1011 |
| raw RRT* vs raw Lazy Theta* | 2.0000 | all | 532 | 24 | 1.0244 | 1.0282 | 0.9976 | 0.5752 |
| raw RRT* vs raw Lazy Theta* | 2.0000 | short | 178 |  | 1.0311 | 1.0519 | 0.9803 | 0.8708 |
| raw RRT* vs raw Lazy Theta* | 2.0000 | medium | 177 |  | 1.0238 | 1.0278 | 0.9966 | 0.6102 |
| raw RRT* vs raw Lazy Theta* | 2.0000 | long | 177 |  | 1.0210 | 1.0176 | 1.0053 | 0.2429 |
| raw RRT* vs raw Lazy Theta* | 5.0000 | all | 528 | 36 | 1.0237 | 1.0282 | 0.9966 | 0.6098 |
| raw RRT* vs raw Lazy Theta* | 5.0000 | short | 175 |  | 1.0303 | 1.0524 | 0.9804 | 0.8800 |
| raw RRT* vs raw Lazy Theta* | 5.0000 | medium | 176 |  | 1.0227 | 1.0279 | 0.9960 | 0.6364 |
| raw RRT* vs raw Lazy Theta* | 5.0000 | long | 177 |  | 1.0189 | 1.0176 | 1.0033 | 0.3164 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 0.5000 | all | 536 | 12 | 1.0121 | 1.0115 | 1.0009 | 0.4347 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 0.5000 | short | 180 |  | 1.0161 | 1.0219 | 0.9943 | 0.7056 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 0.5000 | medium | 178 |  | 1.0102 | 1.0092 | 1.0011 | 0.3989 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 0.5000 | long | 178 |  | 1.0089 | 1.0061 | 1.0026 | 0.1966 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 2.0000 | all | 533 | 21 | 1.0099 | 1.0114 | 0.9992 | 0.5629 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 2.0000 | short | 178 |  | 1.0160 | 1.0219 | 0.9939 | 0.7697 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 2.0000 | medium | 177 |  | 1.0089 | 1.0093 | 0.9994 | 0.5650 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 2.0000 | long | 178 |  | 1.0069 | 1.0061 | 1.0007 | 0.3539 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 5.0000 | all | 533 | 21 | 1.0092 | 1.0114 | 0.9985 | 0.6529 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 5.0000 | short | 178 |  | 1.0150 | 1.0219 | 0.9932 | 0.7978 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 5.0000 | medium | 177 |  | 1.0076 | 1.0093 | 0.9986 | 0.6667 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 5.0000 | long | 178 |  | 1.0060 | 1.0061 | 1.0000 | 0.4944 |

*Source: `results/tables/clearance_matched.csv`*

| reference | budget_s | inflation_m | median_clearance_m | target_m | gap_m | within_0.1m |
|---|---|---|---|---|---|---|
| raw | 0.5000 | 3.3860 | 4.5417 | 4.5598 | -0.0182 | 1 |
| raw | 2.0000 | 3.6484 | 4.5552 | 4.5598 | -0.0046 | 1 |
| raw | 5.0000 | 3.8249 | 4.6047 | 4.5598 | 0.0449 | 1 |
| shortcut | 0.5000 | 3.2593 | 4.3565 | 4.3811 | -0.0246 | 1 |
| shortcut | 2.0000 | 3.5398 | 4.4588 | 4.3811 | 0.0777 | 1 |
| shortcut | 5.0000 | 3.5558 | 4.3906 | 4.3811 | 0.0095 | 1 |

*Source: `results/tables/clearance_matched_calibration.csv`*

### 3.7 Best planner per city type and the energy-weighted ranking

Among own-code planners (OMPL is left out because its time budgets are dominated by binding overhead), our
informed RRT* at 5 s is the single winner in all 18 city types, raw and after the shortcut (ties within
0.1% would be listed). Caveat: at the standard inflation, see 3.6.
Best own-code planner per city type, raw vs raw; planners within 0.1% of the best median ratio are tied winners. OMPL is left out (its time budgets are dominated by Python-binding overhead).

| city type | queries | winners (within 0.1%) | best_median_ratio | next_planner | next_median_ratio |
|---|---|---|---|---|---|
| d0.2 h30 cv0.0 | 90 | Our informed RRT* 5 s | 1.016 | GCS (Drake, Clarabel, greedy box decomposition) | 1.023 |
| d0.2 h30 cv0.5 | 90 | Our informed RRT* 5 s | 1.015 | Theta* | 1.024 |
| d0.2 h30 cv1.0 | 90 | Our informed RRT* 5 s | 1.016 | Theta* | 1.022 |
| d0.2 h60 cv0.0 | 90 | Our informed RRT* 5 s | 1.016 | Theta* | 1.026 |
| d0.2 h60 cv0.5 | 90 | Our informed RRT* 5 s | 1.016 | Theta* | 1.025 |
| d0.2 h60 cv1.0 | 90 | Our informed RRT* 5 s | 1.016 | Theta* | 1.026 |
| d0.4 h30 cv0.0 | 90 | Our informed RRT* 5 s | 1.016 | Lazy Theta* | 1.028 |
| d0.4 h30 cv0.5 | 90 | Our informed RRT* 5 s | 1.016 | Theta* | 1.023 |
| d0.4 h30 cv1.0 | 90 | Our informed RRT* 5 s | 1.014 | Theta* | 1.025 |
| d0.4 h60 cv0.0 | 90 | Our informed RRT* 5 s | 1.016 | Lazy Theta* | 1.034 |
| d0.4 h60 cv0.5 | 90 | Our informed RRT* 5 s | 1.016 | Lazy Theta* | 1.027 |
| d0.4 h60 cv1.0 | 90 | Our informed RRT* 5 s | 1.017 | Theta* | 1.029 |
| d0.6 h30 cv0.0 | 86 | Our informed RRT* 5 s | 1.018 | Theta* | 1.033 |
| d0.6 h30 cv0.5 | 90 | Our informed RRT* 5 s | 1.017 | Theta* | 1.029 |
| d0.6 h30 cv1.0 | 90 | Our informed RRT* 5 s | 1.016 | Theta* | 1.026 |
| d0.6 h60 cv0.0 | 90 | Our informed RRT* 5 s | 1.019 | Theta* | 1.045 |
| d0.6 h60 cv0.5 | 90 | Our informed RRT* 5 s | 1.018 | Theta* | 1.037 |
| d0.6 h60 cv1.0 | 90 | Our informed RRT* 5 s | 1.018 | Theta* | 1.038 |

*Source: `results/tables/best_per_city_raw.csv`*

Best own-code planner per city type, shortcut vs shortcut; planners within 0.1% of the best median ratio are tied winners. OMPL is left out (its time budgets are dominated by Python-binding overhead).

| city type | queries | winners (within 0.1%) | best_median_ratio | next_planner | next_median_ratio |
|---|---|---|---|---|---|
| d0.2 h30 cv0.0 | 90 | Our informed RRT* 5 s | 1.002 | Field D* | 1.008 |
| d0.2 h30 cv0.5 | 90 | Our informed RRT* 5 s | 1.002 | Field D* | 1.006 |
| d0.2 h30 cv1.0 | 90 | Our informed RRT* 5 s | 1.002 | Field D* | 1.007 |
| d0.2 h60 cv0.0 | 90 | Our informed RRT* 5 s | 1.003 | Lazy Theta* | 1.008 |
| d0.2 h60 cv0.5 | 90 | Our informed RRT* 5 s | 1.002 | Field D* | 1.007 |
| d0.2 h60 cv1.0 | 90 | Our informed RRT* 5 s | 1.003 | Field D* | 1.006 |
| d0.4 h30 cv0.0 | 90 | Our informed RRT* 5 s | 1.002 | Theta* | 1.008 |
| d0.4 h30 cv0.5 | 90 | Our informed RRT* 5 s | 1.002 | Field D* | 1.008 |
| d0.4 h30 cv1.0 | 90 | Our informed RRT* 5 s | 1.002 | Theta* | 1.008 |
| d0.4 h60 cv0.0 | 90 | Our informed RRT* 5 s | 1.003 | Field D* | 1.011 |
| d0.4 h60 cv0.5 | 90 | Our informed RRT* 5 s | 1.003 | Field D* | 1.012 |
| d0.4 h60 cv1.0 | 90 | Our informed RRT* 5 s | 1.003 | Field D* | 1.011 |
| d0.6 h30 cv0.0 | 86 | Our informed RRT* 5 s | 1.004 | Field D* | 1.012 |
| d0.6 h30 cv0.5 | 90 | Our informed RRT* 5 s | 1.003 | Field D* | 1.009 |
| d0.6 h30 cv1.0 | 90 | Our informed RRT* 5 s | 1.003 | Field D* | 1.008 |
| d0.6 h60 cv0.0 | 90 | Our informed RRT* 5 s | 1.005 | Field D* | 1.021 |
| d0.6 h60 cv0.5 | 90 | Our informed RRT* 5 s | 1.005 | Field D* | 1.014 |
| d0.6 h60 cv1.0 | 90 | Our informed RRT* 5 s | 1.004 | Field D* | 1.015 |

*Source: `results/tables/best_per_city_shortcut.csv`*

Energy-weighted cost = length + k x climb (k = 0, 2, 5, 10), raw vs raw and shortcut vs shortcut. Raw:
RRT* wins at k = 0, Theta* and Lazy Theta* tie for k = 2-10 (the climb-cost Field D* joins the tie at k = 5,
CV 1.0). Shortcut: RRT* wins every row; the climb-cost Field D* is the best of the rest from k = 2 on.
Energy-weighted ranking (cost = length + k x climb), raw vs raw: per query relative to the cheapest of A*, weighted A*, Lazy Theta*, 2.5D A*, Theta*, ARA*, JPS-3D, Field D*, Field D* (climb cost), our informed RRT* 5 s; median over queries per height CV; ties within 0.1%.

| variant | k | cv | queries | winners (within 0.1%) | best_cost_ratio | Field D* | Field D* (climb cost) | Lazy Theta* | Theta* | 2.5D A* | Our informed RRT* 5 s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| raw | 0 | 0 | 536 | Our informed RRT* 5 s | 1 | 1.027 | 1.032 | 1.015 | 1.014 | 1.147 | 1 |
| raw | 0 | 0.5 | 540 | Our informed RRT* 5 s | 1 | 1.027 | 1.03 | 1.011 | 1.011 | 1.144 | 1 |
| raw | 0 | 1 | 540 | Our informed RRT* 5 s | 1 | 1.026 | 1.03 | 1.011 | 1.011 | 1.134 | 1 |
| raw | 2 | 0 | 536 | Lazy Theta*, Theta* | 1.002 | 1.018 | 1.011 | 1.002 | 1.002 | 1.106 | 1.013 |
| raw | 2 | 0.5 | 540 | Lazy Theta*, Theta* | 1.006 | 1.02 | 1.012 | 1.006 | 1.006 | 1.11 | 1.01 |
| raw | 2 | 1 | 540 | Theta*, Lazy Theta* | 1.007 | 1.019 | 1.009 | 1.008 | 1.007 | 1.096 | 1.013 |
| raw | 5 | 0 | 536 | Theta*, Lazy Theta* | 1 | 1.016 | 1.008 | 1.001 | 1 | 1.089 | 1.057 |
| raw | 5 | 0.5 | 540 | Theta*, Lazy Theta* | 1.004 | 1.019 | 1.009 | 1.004 | 1.004 | 1.092 | 1.053 |
| raw | 5 | 1 | 540 | Field D* (climb cost), Lazy Theta*, Theta* | 1.006 | 1.021 | 1.006 | 1.006 | 1.006 | 1.087 | 1.071 |
| raw | 10 | 0 | 536 | Theta*, Lazy Theta* | 1 | 1.014 | 1.007 | 1 | 1 | 1.071 | 1.123 |
| raw | 10 | 0.5 | 540 | Theta*, Lazy Theta* | 1.002 | 1.019 | 1.007 | 1.003 | 1.002 | 1.074 | 1.106 |
| raw | 10 | 1 | 540 | Theta*, Lazy Theta* | 1.003 | 1.02 | 1.005 | 1.003 | 1.003 | 1.073 | 1.151 |

*Source: `results/tables/energy_ranking_raw.csv`*

Energy-weighted ranking (cost = length + k x climb), shortcut vs shortcut: per query relative to the cheapest of A*, weighted A*, Lazy Theta*, 2.5D A*, Theta*, ARA*, JPS-3D, Field D*, Field D* (climb cost), our informed RRT* 5 s; median over queries per height CV; ties within 0.1%.

| variant | k | cv | queries | winners (within 0.1%) | best_cost_ratio | Field D* | Field D* (climb cost) | Lazy Theta* | Theta* | 2.5D A* | Our informed RRT* 5 s |
|---|---|---|---|---|---|---|---|---|---|---|---|
| shortcut | 0 | 0 | 536 | Our informed RRT* 5 s | 1 | 1.007 | 1.008 | 1.009 | 1.009 | 1.028 | 1 |
| shortcut | 0 | 0.5 | 540 | Our informed RRT* 5 s | 1 | 1.006 | 1.007 | 1.008 | 1.008 | 1.027 | 1 |
| shortcut | 0 | 1 | 540 | Our informed RRT* 5 s | 1 | 1.006 | 1.008 | 1.007 | 1.007 | 1.028 | 1 |
| shortcut | 2 | 0 | 536 | Our informed RRT* 5 s | 1 | 1.006 | 1.004 | 1.01 | 1.01 | 1.022 | 1 |
| shortcut | 2 | 0.5 | 540 | Our informed RRT* 5 s | 1 | 1.005 | 1.003 | 1.009 | 1.009 | 1.022 | 1 |
| shortcut | 2 | 1 | 540 | Our informed RRT* 5 s | 1 | 1.006 | 1.003 | 1.011 | 1.011 | 1.022 | 1 |
| shortcut | 5 | 0 | 536 | Our informed RRT* 5 s | 1 | 1.005 | 1.003 | 1.008 | 1.009 | 1.022 | 1 |
| shortcut | 5 | 0.5 | 540 | Our informed RRT* 5 s | 1 | 1.005 | 1.003 | 1.009 | 1.009 | 1.022 | 1 |
| shortcut | 5 | 1 | 540 | Our informed RRT* 5 s | 1 | 1.006 | 1.002 | 1.01 | 1.011 | 1.022 | 1 |
| shortcut | 10 | 0 | 536 | Our informed RRT* 5 s | 1 | 1.004 | 1.003 | 1.008 | 1.009 | 1.023 | 1 |
| shortcut | 10 | 0.5 | 540 | Our informed RRT* 5 s | 1 | 1.004 | 1.002 | 1.007 | 1.008 | 1.021 | 1 |
| shortcut | 10 | 1 | 540 | Our informed RRT* 5 s | 1 | 1.006 | 1.002 | 1.01 | 1.011 | 1.023 | 1 |

*Source: `results/tables/energy_ranking_shortcut.csv`*

### 3.8 Statistics

Paired Wilcoxon signed-rank tests with Holm correction for the main pairs; all 11 are significant, which
for the matched-clearance pairs is not practical relevance (medians within 0.15%).
Paired Wilcoxon signed-rank tests (two-sided) with Holm correction over the main pairs. Statistical significance is not practical relevance: see median_a_over_b.

| comparison | n_pairs | median_a_over_b | share_a_shorter | p_raw | note | p_holm | significant_0.05 |
|---|---|---|---|---|---|---|---|
| Lazy Theta* vs A* (raw lengths) | 1620 | 0.9368 | 0.9994 | 4.045e-266 | all 1,620 queries | 4.45e-265 | True |
| Lazy Theta* + shortcut vs our informed RRT* 0.5 s + shortcut (standard inflation) | 1620 | 1.003 | 0.2858 | 4.974e-98 | all 1,620 queries | 3.482e-97 | True |
| Lazy Theta* + shortcut vs our informed RRT* 2 s + shortcut (standard inflation) | 1620 | 1.007 | 0.1111 | 1.939e-232 | all 1,620 queries | 1.745e-231 | True |
| Lazy Theta* + shortcut vs our informed RRT* 5 s + shortcut (standard inflation) | 1620 | 1.008 | 0.07654 | 1.739e-249 | all 1,620 queries | 1.739e-248 | True |
| Lazy Theta* + shortcut vs our informed RRT* 0.5 s + shortcut (matched clearance) | 536 | 0.9991 | 0.5653 | 0.005585 | 18 seed-0 maps x 30 queries; RRT* box inflation calibrated so its median clearance matches | 0.01117 | True |
| Lazy Theta* + shortcut vs our informed RRT* 2 s + shortcut (matched clearance) | 533 | 1.001 | 0.4371 | 3.212e-07 | 18 seed-0 maps x 30 queries; RRT* box inflation calibrated so its median clearance matches | 9.635e-07 | True |
| Lazy Theta* + shortcut vs our informed RRT* 5 s + shortcut (matched clearance) | 533 | 1.002 | 0.3471 | 2.775e-23 | 18 seed-0 maps x 30 queries; RRT* box inflation calibrated so its median clearance matches | 1.11e-22 | True |
| OMPL BIT* 5 s vs our informed RRT* at the same state checks (raw) | 1497 | 0.9904 | 0.6747 | 5.314e-84 | reverse match; queries where both had a path | 3.189e-83 | True |
| OMPL ABIT* 5 s vs our informed RRT* at the same state checks (raw) | 1401 | 0.9797 | 0.7552 | 8.58e-136 | reverse match; queries where both had a path | 6.864e-135 | True |
| OMPL AIT* 5 s vs our informed RRT* at the same state checks (raw) | 21 | 0.9808 | 0.6667 | 0.01417 | reverse match; queries where both had a path | 0.01417 | True |
| OMPL EIT* 5 s vs our informed RRT* at the same state checks (raw) | 365 | 0.9663 | 0.7589 | 1.932e-35 | reverse match; queries where both had a path | 9.662e-35 | True |

*Source: `results/tables/wilcoxon_holm.csv`*

OLS of the raw length ratio on city features, per planner:

OLS of the raw length ratio on density, mean height and height CV, per planner (all runs; RRT* at 5 s).

| planner | term | coef | se | p | n | r2 |
|---|---|---|---|---|---|---|
| ARA* | intercept | 1.096 | 0.003793 | 0 | 1620 | 0.01318 |
| ARA* | density | 0.02494 | 0.005552 | 7.593e-06 | 1620 | 0.01318 |
| ARA* | mean_h (per 10 m) | 0.0005251 | 0.0006045 | 0.3852 | 1620 | 0.01318 |
| ARA* | cv | -0.001809 | 0.002221 | 0.4156 | 1620 | 0.01318 |
| A* | intercept | 1.096 | 0.003793 | 0 | 1620 | 0.01318 |
| A* | density | 0.02494 | 0.005552 | 7.593e-06 | 1620 | 0.01318 |
| A* | mean_h (per 10 m) | 0.0005251 | 0.0006045 | 0.3852 | 1620 | 0.01318 |
| A* | cv | -0.001809 | 0.002221 | 0.4156 | 1620 | 0.01318 |
| 2.5D A* | intercept | 1.183 | 0.01144 | 0 | 1620 | 0.004355 |
| 2.5D A* | density | 0.04024 | 0.01675 | 0.01637 | 1620 | 0.004355 |
| 2.5D A* | mean_h (per 10 m) | -0.0004175 | 0.001823 | 0.8189 | 1620 | 0.004355 |
| 2.5D A* | cv | -0.007462 | 0.006698 | 0.2655 | 1620 | 0.004355 |
| Our informed RRT* 5 s | intercept | 1.013 | 0.0003317 | 0 | 4860 | 0.03693 |
| Our informed RRT* 5 s | density | 0.004305 | 0.0004856 | 1.045e-18 | 4860 | 0.03693 |
| Our informed RRT* 5 s | mean_h (per 10 m) | 0.0004891 | 5.286e-05 | 3.204e-20 | 4860 | 0.03693 |
| Our informed RRT* 5 s | cv | -0.000911 | 0.0001942 | 2.804e-06 | 4860 | 0.03693 |
| JPS-3D | intercept | 1.096 | 0.003793 | 0 | 1620 | 0.01318 |
| JPS-3D | density | 0.02494 | 0.005552 | 7.593e-06 | 1620 | 0.01318 |
| JPS-3D | mean_h (per 10 m) | 0.0005251 | 0.0006045 | 0.3852 | 1620 | 0.01318 |
| JPS-3D | cv | -0.001809 | 0.002221 | 0.4156 | 1620 | 0.01318 |
| Lazy Theta* | intercept | 1.021 | 0.002831 | 0 | 1620 | 0.03297 |
| Lazy Theta* | density | 0.02523 | 0.004145 | 1.44e-09 | 1620 | 0.03297 |
| Lazy Theta* | mean_h (per 10 m) | 0.001734 | 0.0004512 | 0.0001267 | 1620 | 0.03297 |
| Lazy Theta* | cv | -0.003011 | 0.001658 | 0.06953 | 1620 | 0.03297 |
| RRT-Connect | intercept | 1.18 | 0.01839 | 0 | 8100 | 0.01022 |
| RRT-Connect | density | 0.1025 | 0.02691 | 0.0001412 | 8100 | 0.01022 |
| RRT-Connect | mean_h (per 10 m) | 0.0235 | 0.00293 | 1.213e-15 | 8100 | 0.01022 |
| RRT-Connect | cv | -0.02359 | 0.01077 | 0.02848 | 8100 | 0.01022 |
| Theta* | intercept | 1.021 | 0.002844 | 0 | 1620 | 0.03125 |
| Theta* | density | 0.02441 | 0.004163 | 5.449e-09 | 1620 | 0.03125 |
| Theta* | mean_h (per 10 m) | 0.001717 | 0.0004532 | 0.0001567 | 1620 | 0.03125 |
| Theta* | cv | -0.003063 | 0.001665 | 0.06606 | 1620 | 0.03125 |
| Weighted A* | intercept | 1.103 | 0.004112 | 0 | 1620 | 0.03341 |
| Weighted A* | density | 0.04288 | 0.006019 | 1.565e-12 | 1620 | 0.03341 |
| Weighted A* | mean_h (per 10 m) | 0.0006216 | 0.0006553 | 0.3429 | 1620 | 0.03341 |
| Weighted A* | cv | -0.004935 | 0.002408 | 0.04054 | 1620 | 0.03341 |

*Source: `results/tables/ols_length_ratio_on_city.csv`*

![Length ratio by height CV](results/figures/length_ratio_by_cv.png)

### 3.9 OMPL

**Reverse match (main equal-effort comparison).** Each OMPL run's length at a budget is compared with our
informed RRT*'s length after the same number of OMPL-equivalent state checks, raw vs raw, using an
iteration-capped replay of every RRT* run that rebuilds the identical tree (reproduces all 14,580 runs). The
outcome shares partition the runs: BIT* (0.991), ABIT* (0.980) and EIT* (0.966) are shorter than our RRT*
at equal checks where both had a path, and find a first path with far fewer checks ("only OMPL solved"
mostly means our RRT* had no path yet). FMT* (1.010) and PRM* (1.027; PRM* spends more checks than the replay covers, so our side uses its 5 s length) lose; OMPL RRT* and Informed RRT*
lose badly at low effort.
Reverse match (main equal-effort comparison, all 1,620 queries): OMPL length at each budget vs our informed RRT*'s length after the same number of OMPL-equivalent state checks (raw vs raw). The outcome shares partition the runs; "only OMPL solved" mostly means our RRT* had no path yet at that small check count. share_beyond_replay: OMPL spent more checks than the replay covers, our side then uses its 5 s length (can only favour OMPL).

| planner | budget_s | queries | queries_both_solved | median_ratio_ompl_over_ours | share_ompl_shorter_both_solved | share_ours_shorter_or_equal_both_solved | share_only_ompl_solved | share_only_ours_solved | share_neither_solved | ompl_success_at_equal_checks | ours_success_at_equal_checks | ompl_checks_median | share_beyond_replay | median_ratio_short | median_ratio_medium | median_ratio_long |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| abitstar_ompl17 | 0.5 | 1620 | 677 | 0.9797 | 0.1957 | 0.09609 | 0.7082 | 0 | 0 | 1 | 0.2918 | 3.216e+04 | 0 | 0.9683 | 0.9713 | 0.9852 |
| abitstar_ompl17 | 2 | 1620 | 1225 | 0.9776 | 0.4944 | 0.1733 | 0.3323 | 0 | 0 | 1 | 0.6677 | 5.51e+04 | 0 | 0.9815 | 0.9733 | 0.9772 |
| abitstar_ompl17 | 5 | 1620 | 1401 | 0.9795 | 0.6121 | 0.208 | 0.1798 | 0 | 0 | 1 | 0.8202 | 7.659e+04 | 0 | 0.9891 | 0.9749 | 0.9775 |
| aitstar_ompl17 | 0.5 | 1620 | 6 | 0.9721 | 0.00144 | 0.000823 | 0.9959 | 0 | 0.001852 | 0.9981 | 0.002263 | 5698 | 0 | 0.9721 |  |  |
| aitstar_ompl17 | 2 | 1620 | 14 | 0.975 | 0.003704 | 0.00144 | 0.9949 | 0 | 0 | 1 | 0.005144 | 7476 | 0 | 0.9752 | 0.9749 |  |
| aitstar_ompl17 | 5 | 1620 | 21 | 0.9808 | 0.004938 | 0.002881 | 0.9922 | 0 | 0 | 1 | 0.007819 | 8734 | 0 | 0.9808 | 0.9727 |  |
| bitstar_ompl17 | 0.5 | 1620 | 1052 | 0.9836 | 0.3556 | 0.2068 | 0.4377 | 0 | 0 | 1 | 0.5623 | 4.579e+04 | 0 | 0.9815 | 0.9775 | 0.9877 |
| bitstar_ompl17 | 2 | 1620 | 1406 | 0.9866 | 0.5444 | 0.2817 | 0.1739 | 0 | 0 | 1 | 0.8261 | 8.018e+04 | 0 | 0.9962 | 0.9834 | 0.9844 |
| bitstar_ompl17 | 5 | 1620 | 1497 | 0.9905 | 0.6004 | 0.3025 | 0.09712 | 0 | 0 | 1 | 0.9029 | 1.112e+05 | 0 | 0.9972 | 0.987 | 0.9863 |
| eitstar_ompl17 | 0.5 | 1620 | 24 | 0.9696 | 0.00535 | 0.003292 | 0.9914 | 0 | 0 | 1 | 0.008642 | 8142 | 0 | 0.9631 | 1.058 |  |
| eitstar_ompl17 | 2 | 1620 | 125 | 0.958 | 0.03333 | 0.01358 | 0.9531 | 0 | 0 | 1 | 0.04691 | 1.352e+04 | 0 | 0.9575 | 0.9551 | 0.9901 |
| eitstar_ompl17 | 5 | 1620 | 365 | 0.9659 | 0.1006 | 0.03724 | 0.8621 | 0 | 0 | 1 | 0.1379 | 1.953e+04 | 0 | 0.9693 | 0.954 | 0.98 |
| fmt_ompl17 | 0.5 | 1620 | 1533 | 1.021 | 0.2348 | 0.7072 | 0.05802 | 0 | 0 | 1 | 0.942 | 1.628e+05 | 0.00144 | 1.048 | 1.02 | 1.005 |
| fmt_ompl17 | 2 | 1620 | 1603 | 1.013 | 0.2136 | 0.7743 | 0.01214 | 0 | 0 | 1 | 0.9879 | 3.542e+05 | 0.01152 | 1.027 | 1.013 | 1.005 |
| fmt_ompl17 | 5 | 1620 | 1615 | 1.01 | 0.1973 | 0.78 | 0.003498 | 0.01914 | 0 | 0.9809 | 0.9965 | 5.801e+05 | 0.02695 | 1.018 | 1.01 | 1.003 |
| informedrrtstar_ompl17 | 0.5 | 1620 | 342 | 1.306 | 0.008436 | 0.171 | 0.6681 | 0.004733 | 0.1477 | 0.8475 | 0.1842 | 2.421e+04 | 0 | 1.296 | 1.325 | 1.316 |
| informedrrtstar_ompl17 | 2 | 1620 | 1075 | 1.302 | 0.0284 | 0.5973 | 0.3107 | 0.01193 | 0.05165 | 0.9364 | 0.6377 | 5.954e+04 | 0.002058 | 1.302 | 1.342 | 1.274 |
| informedrrtstar_ompl17 | 5 | 1620 | 1469 | 1.294 | 0.0749 | 0.8101 | 0.08745 | 0.01091 | 0.01667 | 0.9724 | 0.8959 | 1.235e+05 | 0.009671 | 1.11 | 1.372 | 1.294 |
| lazyprmstar_ompl17 | 0.5 | 1620 | 141 | 1.018 | 0.01852 | 0.03025 | 0.9512 | 0 | 0 | 1 | 0.04877 | 1.278e+04 | 0 | 1.034 | 1 | 1 |
| lazyprmstar_ompl17 | 2 | 1620 | 174 | 0.99 | 0.03457 | 0.02901 | 0.9364 | 0 | 0 | 1 | 0.06358 | 1.425e+04 | 0 | 0.9935 | 0.9831 | 0.9734 |
| lazyprmstar_ompl17 | 5 | 1620 | 194 | 0.9629 | 0.04877 | 0.02058 | 0.9307 | 0 | 0 | 1 | 0.06934 | 1.482e+04 | 0 | 0.9684 | 0.9534 | 0.9669 |
| prmstar_ompl17 | 0.5 | 1620 | 1620 | 1.064 | 0.03539 | 0.9646 | 0 | 0 | 0 | 1 | 1 | 3.158e+06 | 0.7228 | 1.126 | 1.059 | 1.042 |
| prmstar_ompl17 | 2 | 1620 | 1620 | 1.039 | 0.03663 | 0.9634 | 0 | 0 | 0 | 1 | 1 | 9.978e+06 | 0.994 | 1.069 | 1.039 | 1.026 |
| prmstar_ompl17 | 5 | 1620 | 1620 | 1.027 | 0.05041 | 0.9496 | 0 | 0 | 0 | 1 | 1 | 2.043e+07 | 1 | 1.049 | 1.026 | 1.017 |
| rrt_ompl17 | 0.5 | 1620 | 129 | 1.659 | 0.0002058 | 0.03169 | 0.9621 | 0.003704 | 0.002263 | 0.994 | 0.0356 | 9263 | 0.0002058 | 1.766 | 1.568 | 1.468 |
| rrt_ompl17 | 2 | 1620 | 143 | 1.664 | 0.0004115 | 0.0358 | 0.9634 | 0.0004115 | 0 | 0.9996 | 0.03663 | 9263 | 0.0002058 | 1.847 | 1.612 | 1.451 |
| rrt_ompl17 | 5 | 1620 | 145 | 1.664 | 0.0004115 | 0.03621 | 0.9634 | 0 | 0 | 1 | 0.03663 | 9263 | 0.0002058 | 1.847 | 1.612 | 1.451 |
| rrtstar_ompl17 | 0.5 | 1620 | 228 | 1.402 | 0.002469 | 0.1276 | 0.7068 | 0.005761 | 0.1574 | 0.8368 | 0.1358 | 2.3e+04 | 0 | 1.419 | 1.358 | 1.276 |
| rrtstar_ompl17 | 2 | 1620 | 981 | 1.374 | 0.004938 | 0.5765 | 0.3475 | 0.01235 | 0.05864 | 0.929 | 0.5938 | 5.458e+04 | 0 | 1.466 | 1.366 | 1.275 |
| rrtstar_ompl17 | 5 | 1620 | 1425 | 1.371 | 0.002469 | 0.8654 | 0.101 | 0.01029 | 0.02078 | 0.9689 | 0.8782 | 1.098e+05 | 0.002469 | 1.502 | 1.387 | 1.29 |

*Source: `results/tables/ompl_reverse_match.csv`*

**Check-matched subset** (q00-q09 of the 18 seed-0 maps, 60 s cap): only RRT*, Informed RRT* and PRM* reach
our RRT*'s check count; BIT*, ABIT*, AIT*, EIT* and LazyPRM* use 1-60% of it in 60 s. With matched checks
OMPL Informed RRT* ends up shorter than ours (1.005 vs 1.017): the comparison depends on the effort level.
Check-matched (forward) comparison on q00-q09 of the 18 seed-0 maps, 60 s cap: each OMPL run stops when its state checks reach our informed RRT*'s OMPL-equivalent count; runs that hit the cap report their length at the cap and the share of the target used.

| planner | budget_s | queries | success | share_runs_reaching_target | median_share_of_target_used | ratio_raw | ratio_shortcut |
|---|---|---|---|---|---|---|---|
| ABIT* | 0.5 | 180 | 1 | 0.02222 | 0.4339 | 1.023 | 1.004 |
| ABIT* | 2 | 180 | 1 | 0 | 0.1658 | 1.023 | 1.004 |
| ABIT* | 5 | 180 | 1 | 0 | 0.1042 | 1.023 | 1.004 |
| AIT* | 0.5 | 180 | 1 | 0 | 0.04614 | 1.038 | 1.008 |
| AIT* | 2 | 180 | 1 | 0 | 0.01737 | 1.038 | 1.008 |
| AIT* | 5 | 180 | 1 | 0 | 0.01052 | 1.038 | 1.008 |
| BIT* | 0.5 | 180 | 1 | 0.09444 | 0.5931 | 1.026 | 1.004 |
| BIT* | 2 | 180 | 1 | 0.01111 | 0.2258 | 1.025 | 1.004 |
| BIT* | 5 | 180 | 1 | 0 | 0.1382 | 1.025 | 1.004 |
| EIT* | 0.5 | 180 | 1 | 0.007407 | 0.2424 | 1.033 | 1.007 |
| EIT* | 2 | 180 | 1 | 0 | 0.09305 | 1.033 | 1.007 |
| EIT* | 5 | 180 | 1 | 0 | 0.05669 | 1.033 | 1.007 |
| FMT* | 0.5 | 180 | 1 | 0 | 0.8184 | 1.052 | 1.039 |
| FMT* | 2 | 180 | 1 | 0 | 0.8153 | 1.035 | 1.019 |
| FMT* | 5 | 180 | 1 | 0 | 0.744 | 1.03 | 1.015 |
| Informed RRT* | 0.5 | 180 | 0.9852 | 1 | 1 | 1.077 | 1.017 |
| Informed RRT* | 2 | 180 | 0.9907 | 0.9815 | 1 | 1.009 | 1.004 |
| Informed RRT* | 5 | 180 | 0.9926 | 0.8056 | 1 | 1.005 | 1.002 |
| LazyPRM* | 0.5 | 180 | 1 | 0 | 0.05354 | 1.036 | 1.019 |
| LazyPRM* | 2 | 180 | 1 | 0 | 0.01948 | 1.035 | 1.02 |
| LazyPRM* | 5 | 180 | 1 | 0 | 0.01268 | 1.036 | 1.019 |
| PRM* | 0.5 | 180 | 1 | 1 | 1.011 | 1.523 | 1.523 |
| PRM* | 2 | 180 | 0.9981 | 1 | 1.005 | 1.296 | 1.294 |
| PRM* | 5 | 180 | 1 | 1 | 1.002 | 1.206 | 1.204 |
| RRT | 0.5 | 180 | 0.9926 | 0.007407 | 0.02744 | 1.574 | 1.142 |
| RRT | 2 | 180 | 0.9963 | 0.003704 | 0.01066 | 1.576 | 1.142 |
| RRT | 5 | 180 | 0.9981 | 0.001852 | 0.006696 | 1.574 | 1.142 |
| RRT* | 0.5 | 180 | 0.9963 | 1 | 1 | 1.501 | 1.125 |
| RRT* | 2 | 180 | 0.9981 | 0.8796 | 1 | 1.448 | 1.111 |
| RRT* | 5 | 180 | 0.9981 | 0.5481 | 1 | 1.418 | 1.099 |
| Our informed RRT* (defines the target) | 0.5 | 180 | 1 | 1 | 1 | 1.023 | 1.006 |
| Our informed RRT* (defines the target) | 2 | 180 | 1 | 1 | 1 | 1.018 | 1.004 |
| Our informed RRT* (defines the target) | 5 | 180 | 1 | 1 | 1 | 1.017 | 1.003 |

*Source: `results/tables/ompl_check_matched.csv`*

**Time-budgeted.** Dominated by Python-binding overhead in OMPL 1.7 (about 1.5k motion checks per second for
Informed RRT*; the snapshot polling was ruled out as the cause). Reported, never used to compare with our
code by time.
OMPL 1.7 at 0.5 / 2 / 5 s on all queries. Caveat: dominated by Python-binding overhead in OMPL 1.7 (about 1.5k motion checks per second for Informed RRT*); compare by checks, not time.

| planner | budget_s | success | ratio_raw | ratio_shortcut | state_checks_median | raw_short | raw_medium | raw_long |
|---|---|---|---|---|---|---|---|---|
| ABIT* | 0.5 | 1 | 1.045 | 1.015 | 3.216e+04 | 1.048 | 1.043 | 1.043 |
| ABIT* | 2 | 1 | 1.034 | 1.01 | 5.51e+04 | 1.037 | 1.033 | 1.033 |
| ABIT* | 5 | 1 | 1.03 | 1.007 | 7.659e+04 | 1.031 | 1.029 | 1.028 |
| AIT* | 0.5 | 0.9981 | 1.073 | 1.027 | 5698 | 1.074 | 1.071 | 1.074 |
| AIT* | 2 | 1 | 1.055 | 1.018 | 7476 | 1.056 | 1.055 | 1.056 |
| AIT* | 5 | 1 | 1.049 | 1.014 | 8734 | 1.05 | 1.048 | 1.048 |
| BIT* | 0.5 | 1 | 1.046 | 1.015 | 4.579e+04 | 1.05 | 1.045 | 1.045 |
| BIT* | 2 | 1 | 1.036 | 1.01 | 8.018e+04 | 1.038 | 1.035 | 1.035 |
| BIT* | 5 | 1 | 1.031 | 1.008 | 1.112e+05 | 1.033 | 1.031 | 1.031 |
| EIT* | 0.5 | 1 | 1.055 | 1.018 | 8142 | 1.056 | 1.052 | 1.057 |
| EIT* | 2 | 1 | 1.044 | 1.013 | 1.352e+04 | 1.047 | 1.042 | 1.044 |
| EIT* | 5 | 1 | 1.04 | 1.011 | 1.953e+04 | 1.042 | 1.039 | 1.039 |
| FMT* | 0.5 | 1 | 1.059 | 1.041 | 1.628e+05 | 1.08 | 1.056 | 1.047 |
| FMT* | 2 | 1 | 1.039 | 1.021 | 3.542e+05 | 1.049 | 1.038 | 1.032 |
| FMT* | 5 | 0.9809 | 1.031 | 1.015 | 5.801e+05 | 1.038 | 1.031 | 1.027 |
| Informed RRT* | 0.5 | 0.8475 | 1.435 | 1.081 | 2.421e+04 | 1.526 | 1.472 | 1.375 |
| Informed RRT* | 2 | 0.9364 | 1.42 | 1.075 | 5.954e+04 | 1.444 | 1.468 | 1.382 |
| Informed RRT* | 5 | 0.9724 | 1.381 | 1.059 | 1.235e+05 | 1.157 | 1.461 | 1.381 |
| LazyPRM* | 0.5 | 1 | 1.065 | 1.049 | 1.278e+04 | 1.095 | 1.057 | 1.052 |
| LazyPRM* | 2 | 1 | 1.051 | 1.033 | 1.425e+04 | 1.066 | 1.047 | 1.044 |
| LazyPRM* | 5 | 1 | 1.042 | 1.025 | 1.482e+04 | 1.054 | 1.039 | 1.035 |
| PRM* | 0.5 | 1 | 1.083 | 1.062 | 3.158e+06 | 1.147 | 1.077 | 1.058 |
| PRM* | 2 | 1 | 1.056 | 1.035 | 9.978e+06 | 1.084 | 1.055 | 1.042 |
| PRM* | 5 | 1 | 1.043 | 1.025 | 2.043e+07 | 1.064 | 1.042 | 1.034 |
| RRT | 0.5 | 0.994 | 1.469 | 1.089 | 9263 | 1.609 | 1.485 | 1.398 |
| RRT | 2 | 0.9996 | 1.47 | 1.089 | 9263 | 1.609 | 1.486 | 1.398 |
| RRT | 5 | 1 | 1.47 | 1.089 | 9263 | 1.609 | 1.486 | 1.398 |
| RRT* | 0.5 | 0.8368 | 1.453 | 1.088 | 2.3e+04 | 1.548 | 1.476 | 1.369 |
| RRT* | 2 | 0.929 | 1.458 | 1.09 | 5.458e+04 | 1.553 | 1.487 | 1.373 |
| RRT* | 5 | 0.9689 | 1.457 | 1.09 | 1.098e+05 | 1.551 | 1.487 | 1.372 |
| Our informed RRT* | 0.5 | 0.999 | 1.024 | 1.007 |  | 1.023 | 1.024 | 1.024 |
| Our informed RRT* | 2 | 1 | 1.018 | 1.004 |  | 1.019 | 1.018 | 1.018 |
| Our informed RRT* | 5 | 1 | 1.016 | 1.003 |  | 1.017 | 1.016 | 1.016 |

*Source: `results/tables/ompl_time_budgeted.csv`*

**Cross-version (OMPL 2.0.3 vs 1.7.0).**

OMPL 2.0.3 vs 1.7.0 on shared queries at equal time budgets (length / ref_length_nearopt).

| planner | budget_s | shared_queries | ratio_ompl_2x | ratio_ompl_1_7 | median_1_7_over_2x | success_ompl_2x | success_ompl_1_7 | state_checks_ompl_1_7_median |
|---|---|---|---|---|---|---|---|---|
| bitstar | 0.5 | 540 | 1.034 | 1.05 | 1.014 | 1 | 1 | 2.597e+04 |
| bitstar | 2 | 540 | 1.028 | 1.038 | 1.009 | 1 | 1 | 4.455e+04 |
| bitstar | 5 | 540 | 1.026 | 1.033 | 1.006 | 1 | 1 | 6.176e+04 |
| informed_rrt_star | 0.5 | 59 | 1.06 | 1.533 | 1.362 | 0.9944 | 0.8778 | 2.58e+04 |
| informed_rrt_star | 2 | 59 | 1.006 | 1.445 | 1.433 | 1 | 0.9333 | 6.824e+04 |
| informed_rrt_star | 5 | 59 | 1.003 | 1.158 | 1.152 | 1 | 0.9556 | 1.595e+05 |

*Source: `results/tables/ompl_cross_version.csv`*

**PRM* amortised and LazyPRM* roadmap reuse.** One roadmap for 30 queries gives 1.018 at 5 s per query vs 1.043 single-query; LazyPRM* roadmap reuse solves only 74-79% of queries.

PRM* with one roadmap per map amortised over its 30 queries (per-query cost = roadmap / 30 + query) vs single-query PRM*; LazyPRM* with its roadmap reused across queries.

| planner | budget_mode | budget_s | success | ratio_raw_median | per_query_s_median | per_query_state_checks_median | roadmap_s | stage_reached |
|---|---|---|---|---|---|---|---|---|
| LazyPRM* reuse | time | 0.5 | 0.7389 | 1.044 | 0.5062 | 1446 |  | 1 |
| LazyPRM* reuse | time | 2 | 0.7683 | 1.036 | 2.026 | 1515 |  | 1 |
| LazyPRM* reuse | time | 5 | 0.7947 | 1.033 | 5.055 | 1568 |  | 1 |
| LazyPRM* | checks | 0.5 | 1 | 1.036 | 60.01 | 1.249e+04 |  |  |
| LazyPRM* | checks | 2 | 1 | 1.035 | 60.01 | 1.17e+04 |  |  |
| LazyPRM* | checks | 5 | 1 | 1.036 | 60.01 | 1.219e+04 |  |  |
| LazyPRM* | time | 0.5 | 1 | 1.065 | 0.501 | 1.283e+04 |  |  |
| LazyPRM* | time | 2 | 1 | 1.051 | 2.014 | 1.432e+04 |  |  |
| LazyPRM* | time | 5 | 1 | 1.042 | 5.034 | 1.506e+04 |  |  |
| PRM* amortised | checks | 0.5 | 1 | 1.05 | 0.127 | 5.391e+05 | 2.9 | 1 |
| PRM* amortised | checks | 2 | 1 | 1.032 | 0.396 | 1.322e+06 | 10.42 | 1 |
| PRM* amortised | checks | 5 | 1 | 1.027 | 0.7885 | 2.192e+06 | 21.65 | 1 |
| PRM* amortised | time | 0.5 | 1 | 1.03 | 0.5428 | 1.766e+06 | 15.03 | 1 |
| PRM* amortised | time | 2 | 1 | 1.022 | 2.085 | 4.799e+06 | 60.03 | 1 |
| PRM* amortised | time | 5 | 0.9994 | 1.018 | 5.162 | 9.194e+06 | 150 | 1 |
| PRM* | checks | 0.5 | 1 | 1.523 | 0.03182 | 2.526e+05 |  |  |
| PRM* | checks | 2 | 0.9981 | 1.296 | 0.08977 | 6.683e+05 |  |  |
| PRM* | checks | 5 | 1 | 1.206 | 0.1521 | 1.087e+06 |  |  |
| PRM* | time | 0.5 | 1 | 1.083 | 0.5018 | 3.163e+06 |  |  |
| PRM* | time | 2 | 1 | 1.056 | 2.017 | 9.971e+06 |  |  |
| PRM* | time | 5 | 1 | 1.043 | 5.041 | 2.035e+07 |  |  |

*Source: `results/tables/ompl_prm_amortised.csv`*

| experiment | shard | items_run | retried | failed_after_retry | worker_exit_crashes | seconds | note |
|---|---|---|---|---|---|---|---|
| ompl_planners | 0 | 270 | 0 | 0 | 4 | 23232 |  |
| ompl_planners | 1 | 270 | 0 | 0 | 4 | 22330 |  |
| ompl_planners | 2 | 270 | 0 | 0 | 4 | 22959 |  |
| ompl_planners | 3 | 270 | 0 | 0 | 4 | 22424 |  |
| ompl_planners | 4 | 270 | 0 | 0 | 4 | 22624 |  |
| ompl_planners | 5 | 270 | 0 | 0 | 4 | 23777 |  |
| ompl_prm_amortised | 0 | 261 | 0 | 0 | 4 | 13406 | prm items are roadmap jobs; 3 jobs were rerun after a laptop sleep (counted once in the final data) |
| ompl_reference | 0 | 210 | 0 | 0 | 4 | 7268 |  |
| ompl_reference | 1 | 210 | 0 | 0 | 4 | 7077 |  |
| ompl_reference | 2 | 200 | 0 | 0 | 4 | 6837 |  |
| ompl_reference | 3 | 200 | 0 | 0 | 4 | 6603 |  |
| ompl_reference | 4 | 200 | 0 | 0 | 4 | 7106 |  |
| ompl_reference | 5 | 200 | 0 | 0 | 4 | 6721 |  |
| ompl_reference | 6 | 200 | 0 | 0 | 4 | 6707 |  |
| ompl_reference | 7 | 200 | 0 | 0 | 4 | 7052 |  |

*Source: `results/tables/ompl_run_logs.csv`*

### 3.10 GCS (Drake, Clarabel, greedy box decomposition)

Valid on every query, as good as the best planners on short queries but the worst of the group on long
ones. Limitations: the convex relaxation is loose with the open-source solver (no MOSEK), and a GCS path
cannot revisit a box of the greedy decomposition (boxes at most 30 m wide, often full-height columns). The
13 densest maps ran on a cloud machine, the rest on a laptop (WSL).
GCS (Drake, Clarabel, greedy box decomposition) vs other planners. Limitations: the convex relaxation is loose with the open-source solver (no MOSEK), and a GCS path cannot revisit a box of the greedy decomposition.

| planner | success_valid | raw_short | raw_medium | raw_long | raw_all | raw_p95 | shortcut_all | shortcut_p95 | wall_s_median | wall_s_p95 |
|---|---|---|---|---|---|---|---|---|---|---|
| GCS (Drake, Clarabel, greedy box decomposition) | 1 | 1.017 | 1.045 | 1.117 | 1.045 | 1.275 | 1.016 | 1.155 | 67.06 | 184 |
| Lazy Theta* | 1 | 1.056 | 1.028 | 1.018 | 1.029 | 1.093 | 1.011 | 1.055 | 0.01278 | 0.1088 |
| Field D* | 0.9975 | 1.07 | 1.04 | 1.03 | 1.042 | 1.103 | 1.009 | 1.041 | 1.457 | 4.94 |
| A* | 1 | 1.132 | 1.102 | 1.087 | 1.104 | 1.172 | 1.021 | 1.072 | 0.03223 | 0.2257 |
| Our informed RRT* 5 s | 1 | 1.017 | 1.016 | 1.016 | 1.016 | 1.024 | 1.003 | 1.009 | 5.004 | 5.015 |

*Source: `results/tables/gcs_vs_others.csv`*

The 13 densest maps (d0.6) ran on a cloud machine, the rest on the laptop (WSL); same code and settings.

| machine | maps | queries | solve_s_median | solve_s_p95 | ratio_raw_median | valid |
|---|---|---|---|---|---|---|
| cloud | 13 | 390 | 81.783 | 108.878 | 1.069 | 1 |
| laptop_wsl | 41 | 1230 | 51.028 | 201.219 | 1.042 | 1 |

*Source: `results/tables/gcs_by_machine.csv`*

| map_id | boxes | box_adjacencies | decompose_s | solve_s_median | solve_s_max | valid | machine |
|---|---|---|---|---|---|---|---|
| d0.2_h30_cv0.0_s0 | 173 | 429 | 0.397 | 23.360 | 119.207 | 1 | laptop_wsl |
| d0.2_h30_cv0.0_s1 | 141 | 336 | 0.401 | 16.285 | 68.627 | 1 | laptop_wsl |
| d0.2_h30_cv0.0_s2 | 167 | 421 | 0.005 | 23.923 | 42.233 | 1 | laptop_wsl |
| d0.2_h30_cv0.5_s0 | 217 | 572 | 0.003 | 87.694 | 120.621 | 1 | laptop_wsl |
| d0.2_h30_cv0.5_s1 | 142 | 347 | 0.003 | 18.447 | 26.332 | 1 | laptop_wsl |
| d0.2_h30_cv0.5_s2 | 175 | 445 | 0.003 | 50.313 | 63.966 | 1 | laptop_wsl |
| d0.2_h30_cv1.0_s0 | 159 | 394 | 0.004 | 29.226 | 42.042 | 1 | laptop_wsl |
| d0.2_h30_cv1.0_s1 | 171 | 427 | 0.004 | 34.391 | 47.789 | 1 | laptop_wsl |
| d0.2_h30_cv1.0_s2 | 141 | 316 | 0.003 | 12.401 | 17.270 | 1 | laptop_wsl |
| d0.2_h60_cv0.0_s0 | 159 | 413 | 0.003 | 25.960 | 35.360 | 1 | laptop_wsl |
| d0.2_h60_cv0.0_s1 | 145 | 345 | 0.003 | 15.286 | 24.166 | 1 | laptop_wsl |
| d0.2_h60_cv0.0_s2 | 159 | 390 | 0.004 | 20.497 | 37.422 | 1 | laptop_wsl |
| d0.2_h60_cv0.5_s0 | 159 | 382 | 0.004 | 17.942 | 37.989 | 1 | laptop_wsl |
| d0.2_h60_cv0.5_s1 | 184 | 471 | 0.004 | 48.532 | 65.330 | 1 | laptop_wsl |
| d0.2_h60_cv0.5_s2 | 183 | 464 | 0.003 | 47.198 | 59.396 | 1 | laptop_wsl |
| d0.2_h60_cv1.0_s0 | 158 | 388 | 0.003 | 35.347 | 66.160 | 1 | laptop_wsl |
| d0.2_h60_cv1.0_s1 | 194 | 493 | 0.003 | 69.076 | 115.507 | 1 | laptop_wsl |
| d0.2_h60_cv1.0_s2 | 166 | 415 | 0.006 | 38.124 | 69.533 | 1 | laptop_wsl |
| d0.4_h30_cv0.0_s0 | 227 | 580 | 0.499 | 82.957 | 110.351 | 1 | laptop_wsl |
| d0.4_h30_cv0.0_s1 | 199 | 504 | 0.004 | 91.123 | 110.310 | 1 | laptop_wsl |
| d0.4_h30_cv0.0_s2 | 185 | 475 | 0.498 | 50.519 | 70.383 | 1 | laptop_wsl |
| d0.4_h30_cv0.5_s0 | 186 | 478 | 0.015 | 43.814 | 70.530 | 1 | laptop_wsl |
| d0.4_h30_cv0.5_s1 | 194 | 509 | 0.011 | 66.186 | 164.936 | 1 | laptop_wsl |
| d0.4_h30_cv0.5_s2 | 195 | 513 | 0.003 | 70.249 | 151.310 | 1 | laptop_wsl |
| d0.4_h30_cv1.0_s0 | 225 | 590 | 0.021 | 203.689 | 305.498 | 1 | laptop_wsl |
| d0.4_h30_cv1.0_s1 | 241 | 628 | 0.018 | 230.287 | 321.201 | 1 | laptop_wsl |
| d0.4_h30_cv1.0_s2 | 185 | 467 | 0.013 | 70.474 | 120.477 | 1 | laptop_wsl |
| d0.4_h60_cv0.0_s0 | 193 | 486 | 0.011 | 78.754 | 96.211 | 1 | laptop_wsl |
| d0.4_h60_cv0.0_s1 | 210 | 551 | 0.014 | 111.568 | 223.248 | 1 | laptop_wsl |
| d0.4_h60_cv0.0_s2 | 215 | 557 | 0.033 | 110.121 | 222.661 | 1 | laptop_wsl |
| d0.4_h60_cv0.5_s0 | 192 | 491 | 0.013 | 77.915 | 124.503 | 1 | laptop_wsl |
| d0.4_h60_cv0.5_s1 | 245 | 649 | 0.469 | 83.879 | 117.828 | 1 | laptop_wsl |
| d0.4_h60_cv0.5_s2 | 178 | 442 | 0.012 | 40.062 | 125.094 | 1 | laptop_wsl |
| d0.4_h60_cv1.0_s0 | 185 | 466 | 0.468 | 31.918 | 54.215 | 1 | laptop_wsl |
| d0.4_h60_cv1.0_s1 | 193 | 489 | 0.009 | 44.782 | 48.465 | 1 | laptop_wsl |
| d0.4_h60_cv1.0_s2 | 175 | 433 | 0.012 | 27.710 | 37.736 | 1 | laptop_wsl |
| d0.6_h30_cv0.0_s0 | 200 | 502 | 0.008 | 49.675 | 76.154 | 1 | laptop_wsl |
| d0.6_h30_cv0.0_s1 | 220 | 557 | 0.004 | 77.309 | 123.742 | 1 | laptop_wsl |
| d0.6_h30_cv0.0_s2 | 251 | 648 | 0.021 | 188.568 | 357.714 | 1 | laptop_wsl |
| d0.6_h30_cv0.5_s0 | 213 | 556 | 0.020 | 94.607 | 237.558 | 1 | laptop_wsl |
| d0.6_h30_cv0.5_s1 | 210 | 546 | 0.007 | 148.621 | 261.521 | 1 | laptop_wsl |
| d0.6_h30_cv0.5_s2 | 213 | 569 | 8.795 | 98.484 | 105.728 | 1 | cloud |
| d0.6_h30_cv1.0_s0 | 209 | 529 | 7.930 | 87.988 | 93.347 | 1 | cloud |
| d0.6_h30_cv1.0_s1 | 202 | 525 | 8.646 | 81.082 | 86.490 | 1 | cloud |
| d0.6_h30_cv1.0_s2 | 205 | 520 | 7.933 | 82.785 | 89.852 | 1 | cloud |
| d0.6_h60_cv0.0_s0 | 204 | 515 | 8.748 | 80.865 | 86.834 | 1 | cloud |
| d0.6_h60_cv0.0_s1 | 219 | 557 | 7.860 | 96.958 | 102.203 | 1 | cloud |
| d0.6_h60_cv0.0_s2 | 203 | 508 | 8.650 | 79.666 | 84.332 | 1 | cloud |
| d0.6_h60_cv0.5_s0 | 186 | 462 | 7.850 | 65.139 | 70.590 | 1 | cloud |
| d0.6_h60_cv0.5_s1 | 249 | 643 | 0.005 | 102.395 | 129.834 | 1 | cloud |
| d0.6_h60_cv0.5_s2 | 251 | 639 | 0.004 | 80.640 | 127.294 | 1 | cloud |
| d0.6_h60_cv1.0_s0 | 249 | 642 | 0.005 | 97.410 | 131.203 | 1 | cloud |
| d0.6_h60_cv1.0_s1 | 183 | 435 | 0.004 | 37.675 | 61.825 | 1 | cloud |
| d0.6_h60_cv1.0_s2 | 216 | 549 | 0.005 | 78.545 | 98.152 | 1 | cloud |

*Source: `results/tables/gcs_per_map.csv`*

### 3.11 Grid resolution (2 m)

On a 2 m grid (six seed-0 maps at density 0.4) A* and Lazy Theta* get shorter and keep less clearance,
at several times the expansions.
A* and Lazy Theta* on the 2 m grid vs the 3 m grid, six seed-0 maps at density 0.4 (180 queries).

| planner | queries | ratio_2m_median | ratio_3m_same_queries_median | length_2m_over_3m_median | expansions_2m_median | expansions_3m_median | clearance_2m_median | clearance_3m_median |
|---|---|---|---|---|---|---|---|---|
| A* | 180 | 1.092 | 1.101 | 0.9934 | 2.606e+04 | 8098 | 3.689 | 4.5 |
| Lazy Theta* | 180 | 1.018 | 1.026 | 0.9912 | 2730 | 1171 | 3.807 | 4.496 |

*Source: `results/tables/grid_resolution.csv`*

## 4. Map-free results

Penalty = executed length / full-map A* length of the same query on the same grid.

### 4.1 D* Lite penalty

D* Lite pays a median 1.1% / 0.6% / 0.6% extra length at 20 / 40 / 80 m, with 3.0% / 1.9% / 1.7% of runs
above 1.2x.
| stratum | sensor_range | runs | success_rate | ratio_median | ratio_p95 | ratio_max | extra_m_median | extra_m_p95 | extra_m_max | tail_rate_gt_1.2 |
|---|---|---|---|---|---|---|---|---|---|---|
| short | 20 | 540 | 1 | 1.002 | 1.164 | 1.906 | 0.289 | 21.286 | 112.991 | 0.043 |
| short | 40 | 540 | 1 | 1.000 | 1.150 | 1.802 | 0.000 | 17.848 | 91.458 | 0.035 |
| short | 80 | 540 | 1 | 1.000 | 1.143 | 1.802 | 0.000 | 15.033 | 94.245 | 0.035 |
| medium | 20 | 540 | 1 | 1.012 | 1.169 | 1.576 | 2.481 | 32.575 | 84.437 | 0.031 |
| medium | 40 | 540 | 1 | 1.008 | 1.117 | 1.504 | 1.757 | 22.981 | 107.544 | 0.015 |
| medium | 80 | 540 | 1 | 1.008 | 1.107 | 1.645 | 1.757 | 21.534 | 140.030 | 0.011 |
| long | 20 | 540 | 1 | 1.015 | 1.127 | 1.376 | 4.679 | 41.691 | 142.101 | 0.015 |
| long | 40 | 540 | 1 | 1.012 | 1.105 | 1.298 | 3.515 | 34.562 | 90.150 | 0.006 |
| long | 80 | 540 | 1 | 1.010 | 1.100 | 1.495 | 3.220 | 34.457 | 138.703 | 0.006 |

*Source: `results/tables/dstar_lite_penalty_by_stratum.csv`*

| cv | sensor_range | runs | success_rate | ratio_median | ratio_p95 | ratio_max | extra_m_median | extra_m_p95 | extra_m_max | tail_rate_gt_1.2 |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 20 | 540 | 1 | 1.010 | 1.189 | 1.906 | 1.907 | 45.143 | 112.991 | 0.037 |
| 0 | 40 | 540 | 1 | 1.006 | 1.142 | 1.802 | 1.757 | 28.092 | 85.884 | 0.024 |
| 0 | 80 | 540 | 1 | 1.006 | 1.133 | 1.802 | 1.083 | 28.492 | 85.884 | 0.022 |
| 0.5 | 20 | 540 | 1 | 1.010 | 1.118 | 1.544 | 1.832 | 25.394 | 52.091 | 0.020 |
| 0.5 | 40 | 540 | 1 | 1.007 | 1.102 | 1.674 | 1.757 | 24.885 | 91.458 | 0.013 |
| 0.5 | 80 | 540 | 1 | 1.006 | 1.098 | 1.695 | 1.613 | 24.924 | 94.245 | 0.013 |
| 1 | 20 | 540 | 1 | 1.012 | 1.138 | 1.525 | 1.757 | 31.038 | 142.101 | 0.031 |
| 1 | 40 | 540 | 1 | 1.006 | 1.114 | 1.504 | 1.463 | 24.803 | 107.544 | 0.019 |
| 1 | 80 | 540 | 1 | 1.005 | 1.112 | 1.645 | 1.012 | 24.766 | 140.030 | 0.017 |

*Source: `results/tables/dstar_lite_penalty_by_cv.csv`*

| density | cv | sensor_range | runs | success_rate | ratio_median | ratio_p95 | ratio_max | extra_m_median | extra_m_p95 | extra_m_max | tail_rate_gt_1.2 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 0.2 | 0 | 20 | 180 | 1 | 1.002 | 1.189 | 1.875 | 0.289 | 34.567 | 112.991 | 0.044 |
| 0.2 | 0 | 40 | 180 | 1 | 1.000 | 1.077 | 1.715 | 0.000 | 19.781 | 69.802 | 0.017 |
| 0.2 | 0 | 80 | 180 | 1 | 1.000 | 1.088 | 1.715 | 0.000 | 19.746 | 69.802 | 0.017 |
| 0.2 | 0.5 | 20 | 180 | 1 | 1.005 | 1.110 | 1.357 | 1.457 | 19.284 | 43.456 | 0.017 |
| 0.2 | 0.5 | 40 | 180 | 1 | 1.000 | 1.091 | 1.357 | 0.000 | 16.288 | 31.608 | 0.011 |
| 0.2 | 0.5 | 80 | 180 | 1 | 1.000 | 1.082 | 1.357 | 0.000 | 14.519 | 31.608 | 0.011 |
| 0.2 | 1 | 20 | 180 | 1 | 1.007 | 1.101 | 1.447 | 1.757 | 21.386 | 72.289 | 0.017 |
| 0.2 | 1 | 40 | 180 | 1 | 1.002 | 1.088 | 1.325 | 0.295 | 15.503 | 39.654 | 0.006 |
| 0.2 | 1 | 80 | 180 | 1 | 1.003 | 1.092 | 1.325 | 0.295 | 17.285 | 39.654 | 0.006 |
| 0.4 | 0 | 20 | 180 | 1 | 1.012 | 1.142 | 1.906 | 2.467 | 37.347 | 98.321 | 0.028 |
| 0.4 | 0 | 40 | 180 | 1 | 1.007 | 1.144 | 1.417 | 1.757 | 25.331 | 74.944 | 0.028 |
| 0.4 | 0 | 80 | 180 | 1 | 1.005 | 1.133 | 1.577 | 0.938 | 23.727 | 75.234 | 0.022 |
| 0.4 | 0.5 | 20 | 180 | 1 | 1.010 | 1.118 | 1.375 | 2.046 | 28.429 | 52.091 | 0.017 |
| 0.4 | 0.5 | 40 | 180 | 1 | 1.008 | 1.120 | 1.674 | 1.757 | 30.283 | 91.458 | 0.011 |
| 0.4 | 0.5 | 80 | 180 | 1 | 1.007 | 1.102 | 1.695 | 1.757 | 28.401 | 94.245 | 0.011 |
| 0.4 | 1 | 20 | 180 | 1 | 1.011 | 1.158 | 1.525 | 1.757 | 31.038 | 80.471 | 0.044 |
| 0.4 | 1 | 40 | 180 | 1 | 1.005 | 1.111 | 1.504 | 1.157 | 20.805 | 107.544 | 0.033 |
| 0.4 | 1 | 80 | 180 | 1 | 1.004 | 1.110 | 1.645 | 0.867 | 20.095 | 140.030 | 0.028 |
| 0.6 | 0 | 20 | 180 | 1 | 1.017 | 1.192 | 1.697 | 2.626 | 51.304 | 84.437 | 0.039 |
| 0.6 | 0 | 40 | 180 | 1 | 1.012 | 1.157 | 1.802 | 2.337 | 45.610 | 85.884 | 0.028 |
| 0.6 | 0 | 80 | 180 | 1 | 1.011 | 1.152 | 1.802 | 2.046 | 44.373 | 85.884 | 0.028 |
| 0.6 | 0.5 | 20 | 180 | 1 | 1.014 | 1.116 | 1.544 | 2.770 | 27.720 | 49.468 | 0.028 |
| 0.6 | 0.5 | 40 | 180 | 1 | 1.012 | 1.098 | 1.571 | 2.196 | 25.215 | 53.701 | 0.017 |
| 0.6 | 0.5 | 80 | 180 | 1 | 1.012 | 1.096 | 1.571 | 2.046 | 27.245 | 56.485 | 0.017 |
| 0.6 | 1 | 20 | 180 | 1 | 1.015 | 1.151 | 1.426 | 2.266 | 37.488 | 142.101 | 0.033 |
| 0.6 | 1 | 40 | 180 | 1 | 1.010 | 1.138 | 1.298 | 2.046 | 35.280 | 90.150 | 0.017 |
| 0.6 | 1 | 80 | 180 | 1 | 1.008 | 1.130 | 1.495 | 1.757 | 35.827 | 138.703 | 0.017 |

*Source: `results/tables/dstar_lite_penalty_by_density_cv.csv`*

| cv | sensor_range | runs | tail_runs | tail_rate | ci95_low | ci95_high |
|---|---|---|---|---|---|---|
| 0 | 20 | 540 | 20 | 0.0370 | 0.0241 | 0.0565 |
| 0 | 40 | 540 | 13 | 0.0241 | 0.0141 | 0.0407 |
| 0 | 80 | 540 | 12 | 0.0222 | 0.0128 | 0.0384 |
| 0.5 | 20 | 540 | 11 | 0.0204 | 0.0114 | 0.0361 |
| 0.5 | 40 | 540 | 7 | 0.0130 | 0.0063 | 0.0265 |
| 0.5 | 80 | 540 | 7 | 0.0130 | 0.0063 | 0.0265 |
| 1 | 20 | 540 | 17 | 0.0315 | 0.0197 | 0.0498 |
| 1 | 40 | 540 | 10 | 0.0185 | 0.0101 | 0.0337 |
| 1 | 80 | 540 | 9 | 0.0167 | 0.0088 | 0.0314 |

*Source: `results/tables/dstar_lite_tail_rate.csv`*

![Penalty vs CV](results/figures/dstar_lite_penalty_vs_cv.png)
![Penalty CCDF](results/figures/dstar_lite_penalty_ccdf.png)
![Tail rate](results/figures/dstar_lite_tail_rate.png)
![Worst runs](results/figures/dstar_lite_worst_runs.png)

### 4.2 What drives the tail

Logistic regression (standard errors clustered by query) and a leave-one-city-type-out tail-risk tree (a
weak screen: precision only modestly above the base rate).
**Logistic regression of P(penalty > 1.2)** on 4860 D* Lite runs (106 tail runs, base rate 2.18%). Odds ratios per the stated step; 95% CIs from standard errors clustered by query (each query is flown at 3 sensor ranges). Reference stratum: short.

| term | odds_ratio | ci95_low | ci95_high | p | coef | se_cluster | se_naive |
|---|---|---|---|---|---|---|---|
| intercept | 0.002202 | 0.0005967 | 0.008126 | 4.153e-20 | -6.118 | 0.6662 | 0.5712 |
| stratum_medium | 0.6899 | 0.3547 | 1.342 | 0.2741 | -0.3712 | 0.3395 | 0.2355 |
| stratum_long | 0.3232 | 0.1419 | 0.7362 | 0.007161 | -1.129 | 0.42 | 0.3097 |
| density (per +0.2) | 0.9641 | 0.6504 | 1.429 | 0.8555 | -0.03657 | 0.2008 | 0.1305 |
| mean height (per +30 m) | 3.449 | 1.709 | 6.959 | 0.0005462 | 1.238 | 0.3581 | 0.2496 |
| height cv (per +0.5) | 0.9482 | 0.6492 | 1.385 | 0.7833 | -0.05314 | 0.1933 | 0.123 |
| sensor range (per +20 m) | 0.83 | 0.7356 | 0.9364 | 0.002469 | -0.1864 | 0.06156 | 0.08528 |
| blocked fraction (per +0.1) | 1.544 | 1.305 | 1.827 | 4.145e-07 | 0.4346 | 0.08586 | 0.06235 |

*Source: `results/tables/dstar_lite_tail_logistic.csv`*

| runs | tail_runs | base_rate | flagged_share | precision | recall | precision_lift_over_base | average_precision | average_precision_lift | cv_folds |
|---|---|---|---|---|---|---|---|---|---|
| 4860 | 106 | 0.02181 | 0.2333 | 0.05115 | 0.5472 | 2.345 | 0.04447 | 2.039 | 18 |

*Source: `results/tables/dstar_lite_tail_tree_cv.csv`*

| feature | importance |
|---|---|
| blocked fraction | 0.703 |
| mean height m | 0.191 |
| density | 0.057 |
| stratum (0 short, 1 medium, 2 long) | 0.049 |
| height cv | 0.000 |
| sensor range m | 0.000 |

*Source: `results/tables/dstar_lite_tail_tree_importance.csv`*

![Logistic](results/figures/dstar_lite_tail_logistic.png)

### 4.3 D* Lite effort

| sensor_range | stratum | runs | dstar_expansions_median | astar_expansions_median | ratio_median | ratio_p95 | ratio_max |
|---|---|---|---|---|---|---|---|
| 20 | long | 540 | 34304.000 | 22250.000 | 1.404 | 3.680 | 30.812 |
| 20 | medium | 540 | 12032.500 | 6828.000 | 1.559 | 5.672 | 28.947 |
| 20 | short | 540 | 2910.000 | 1270.500 | 1.986 | 8.071 | 44.244 |
| 40 | long | 540 | 35377.500 | 22250.000 | 1.475 | 3.641 | 34.027 |
| 40 | medium | 540 | 12219.000 | 6828.000 | 1.622 | 5.228 | 29.238 |
| 40 | short | 540 | 3112.500 | 1270.500 | 2.163 | 7.537 | 21.495 |
| 80 | long | 540 | 36562.000 | 22250.000 | 1.488 | 3.494 | 33.432 |
| 80 | medium | 540 | 12810.000 | 6828.000 | 1.761 | 5.142 | 29.251 |
| 80 | short | 540 | 3332.000 | 1270.500 | 2.271 | 7.537 | 22.224 |

*Source: `results/tables/dstar_lite_expansions.csv`*

![Expansions](results/figures/dstar_lite_expansions.png)

### 4.4 Every agent

D* Lite equals repeated A* exactly on every run (same sensed map). Real-time search (RTAA*, LSS-LRTA*) cuts the
worst per-step compute up to 45x (RTAA* L=100: 1.2 ms vs D* Lite 52 ms at 40 m) for about 4% longer paths (1.169 vs 1.126);
repeated Lazy Theta* is the shortest agent but has a heavier tail; RRT-Connect replanning is the longest.
Map-free agents. Penalty = executed length / full-map A* length (same query, same grid). All agents see the same sensed map. RRT-Connect replanning: 3 seeds, 0.1 s per replan.

| agent | sensor_range_m | runs | success_rate | fail_reasons | penalty_median | penalty_p95 | extra_m_median | tail_rate_gt_1.2 | ratio_nearopt_median | max_step_ms_median | max_step_ms_p95 | max_step_expansions_median | total_wall_s_median |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| D* Lite | 20 | 1620 | 1 | - | 1.011 | 1.142 | 1.902 | 0.02963 | 1.13 | 44.6 | 440.3 | 5752 | 0.1565 |
| D* Lite | 40 | 1620 | 1 | - | 1.006 | 1.119 | 1.757 | 0.01852 | 1.126 | 51.91 | 435.8 | 5980 | 0.2459 |
| D* Lite | 80 | 1620 | 1 | - | 1.006 | 1.11 | 1.157 | 0.01728 | 1.125 | 55.91 | 430 | 5988 | 0.347 |
| Repeated A* | 20 | 1620 | 1 | - | 1.011 | 1.142 | 1.902 | 0.02963 | 1.13 | 54.84 | 551.2 | 5461 | 0.9903 |
| Repeated A* | 40 | 1620 | 1 | - | 1.006 | 1.119 | 1.757 | 0.01852 | 1.126 | 54.08 | 534.4 | 5486 | 0.9571 |
| Repeated A* | 80 | 1620 | 1 | - | 1.006 | 1.11 | 1.157 | 0.01728 | 1.125 | 52.18 | 532.2 | 5473 | 0.9315 |
| Repeated Lazy Theta* | 20 | 1620 | 1 | - | 1.009 | 1.232 | 1.509 | 0.07037 | 1.112 | 7.435 | 17.03 | 214 | 0.06004 |
| Repeated Lazy Theta* | 40 | 1620 | 1 | - | 1.001 | 1.202 | 0.1114 | 0.05185 | 1.105 | 7.844 | 17.48 | 242 | 0.06303 |
| Repeated Lazy Theta* | 80 | 1620 | 1 | - | 1.002 | 1.199 | 0.3355 | 0.05 | 1.106 | 7.905 | 17.61 | 258 | 0.06817 |
| RRT-Connect replanning | 20 | 4860 | 0.9305 | exceeded_max_path_factor 304; no_progress 34 | 1.216 | 2.342 | 37.92 | 0.5199 | 1.341 | 4.254 | 21.95 | 14 | 0.03631 |
| RRT-Connect replanning | 40 | 4860 | 0.951 | exceeded_max_path_factor 187; no_progress 51 | 1.211 | 2.242 | 37.2 | 0.5167 | 1.338 | 4.906 | 25.59 | 18 | 0.04283 |
| RRT-Connect replanning | 80 | 4860 | 0.9566 | exceeded_max_path_factor 149; no_progress 62 | 1.197 | 2.19 | 36.08 | 0.4952 | 1.321 | 5.216 | 29.54 | 18 | 0.0503 |
| RTAA* L=10 | 20 | 1620 | 0.9926 | exceeded_max_path_factor 12 | 1.066 | 1.676 | 12.2 | 0.2083 | 1.186 | 0.2979 | 1.041 | 10 | 0.04312 |
| RTAA* L=10 | 40 | 1620 | 0.9932 | exceeded_max_path_factor 11 | 1.07 | 1.69 | 12.44 | 0.2163 | 1.192 | 0.3726 | 1.19 | 10 | 0.04433 |
| RTAA* L=10 | 80 | 1620 | 0.9932 | exceeded_max_path_factor 11 | 1.071 | 1.698 | 12.6 | 0.2163 | 1.191 | 0.4668 | 1.748 | 10 | 0.04894 |
| RTAA* L=100 | 20 | 1620 | 1 | - | 1.049 | 1.244 | 9.814 | 0.07284 | 1.165 | 1.129 | 2.473 | 100 | 0.04999 |
| RTAA* L=100 | 40 | 1620 | 1 | - | 1.052 | 1.254 | 10.68 | 0.08272 | 1.169 | 1.164 | 2.784 | 100 | 0.04917 |
| RTAA* L=100 | 80 | 1620 | 1 | - | 1.053 | 1.258 | 10.98 | 0.08704 | 1.17 | 1.217 | 2.655 | 100 | 0.05375 |
| RTAA* L=1000 | 20 | 1620 | 1 | - | 1.038 | 1.161 | 8.034 | 0.02901 | 1.153 | 7.73 | 16.24 | 1000 | 0.0779 |
| RTAA* L=1000 | 40 | 1620 | 1 | - | 1.037 | 1.153 | 7.329 | 0.01914 | 1.151 | 7.353 | 15.93 | 1000 | 0.07737 |
| RTAA* L=1000 | 80 | 1620 | 1 | - | 1.036 | 1.146 | 7.307 | 0.02099 | 1.15 | 7.51 | 16.09 | 1000 | 0.07993 |
| LSS-LRTA* L=10 | 20 | 1620 | 0.9951 | exceeded_max_path_factor 8 | 1.061 | 1.537 | 11.56 | 0.1973 | 1.179 | 1.159 | 2.619 | 10 | 0.05416 |
| LSS-LRTA* L=10 | 40 | 1620 | 0.9957 | exceeded_max_path_factor 7 | 1.063 | 1.54 | 11.71 | 0.2033 | 1.184 | 1.195 | 2.824 | 10 | 0.05524 |
| LSS-LRTA* L=10 | 80 | 1620 | 0.9957 | exceeded_max_path_factor 7 | 1.063 | 1.544 | 11.85 | 0.2015 | 1.184 | 1.306 | 3.175 | 10 | 0.05973 |
| LSS-LRTA* L=100 | 20 | 1620 | 1 | - | 1.047 | 1.22 | 9.739 | 0.06049 | 1.165 | 6.085 | 13.57 | 100 | 0.0842 |
| LSS-LRTA* L=100 | 40 | 1620 | 0.9988 | exceeded_max_path_factor 2 | 1.051 | 1.238 | 10.11 | 0.06922 | 1.165 | 5.632 | 12.31 | 100 | 0.08044 |
| LSS-LRTA* L=100 | 80 | 1620 | 0.9988 | exceeded_max_path_factor 2 | 1.052 | 1.239 | 10.37 | 0.07664 | 1.167 | 5.699 | 12.45 | 100 | 0.08412 |
| LSS-LRTA* L=1000 | 20 | 1620 | 1 | - | 1.039 | 1.158 | 7.757 | 0.03086 | 1.152 | 29.05 | 66.32 | 1000 | 0.1612 |
| LSS-LRTA* L=1000 | 40 | 1620 | 1 | - | 1.036 | 1.148 | 7.319 | 0.02407 | 1.153 | 27.81 | 64.64 | 1000 | 0.1591 |
| LSS-LRTA* L=1000 | 80 | 1620 | 1 | - | 1.036 | 1.147 | 7.473 | 0.02593 | 1.151 | 27.76 | 63.72 | 1000 | 0.1605 |
| VFH | 20 | 1620 | 0.9735 | exceeded_max_path_factor 43 | 1.051 | 2.105 | 10.1 | 0.2175 | 1.167 | 0.2246 | 1.205 | 26 | 0.008819 |
| VFH | 40 | 1620 | 0.9741 | exceeded_max_path_factor 42 | 1.052 | 2.1 | 10.39 | 0.2193 | 1.167 | 0.3135 | 1.261 | 26 | 0.01207 |
| VFH | 80 | 1620 | 0.9741 | exceeded_max_path_factor 42 | 1.052 | 2.097 | 10.39 | 0.2186 | 1.167 | 0.4163 | 1.536 | 26 | 0.0165 |

*Source: `results/tables/map_free_agents.csv`*

| agent | success @ 20 m | success @ 40 m | success @ 80 m |
|---|---|---|---|
| D* Lite | 1 | 1 | 1 |
| Repeated A* | 1 | 1 | 1 |
| Repeated Lazy Theta* | 1 | 1 | 1 |
| RRT-Connect replanning | 0.9305 | 0.951 | 0.9566 |
| RTAA* L=10 | 0.9926 | 0.9932 | 0.9932 |
| RTAA* L=100 | 1 | 1 | 1 |
| RTAA* L=1000 | 1 | 1 | 1 |
| LSS-LRTA* L=10 | 0.9951 | 0.9957 | 0.9957 |
| LSS-LRTA* L=100 | 1 | 0.9988 | 0.9988 |
| LSS-LRTA* L=1000 | 1 | 1 | 1 |
| VFH | 0.9735 | 0.9741 | 0.9741 |

*Source: `results/tables/map_free_success.csv`*

| agent | short | medium | long |
|---|---|---|---|
| D* Lite | 1 | 1.009 | 1.012 |
| Repeated A* | 1 | 1.009 | 1.012 |
| Repeated Lazy Theta* | 1.008 | 1.001 | 1.003 |
| RRT-Connect replanning | 1.285 | 1.201 | 1.147 |
| RTAA* L=10 | 1.073 | 1.075 | 1.056 |
| RTAA* L=100 | 1.048 | 1.054 | 1.051 |
| RTAA* L=1000 | 1.019 | 1.041 | 1.044 |
| LSS-LRTA* L=10 | 1.066 | 1.073 | 1.052 |
| LSS-LRTA* L=100 | 1.046 | 1.052 | 1.05 |
| LSS-LRTA* L=1000 | 1.019 | 1.04 | 1.046 |
| VFH | 1.072 | 1.053 | 1.043 |

*Source: `results/tables/map_free_agents_penalty_by_stratum.csv`*

Total effort per flight of each map-free agent (all sensor ranges, successful runs).

| agent | replans_median | total_expansions_median | total_cell_checks_median |
|---|---|---|---|
| D* Lite | 44 | 1.128e+04 | 4.716e+06 |
| Repeated A* | 43 | 7.205e+04 | 9.232e+06 |
| Repeated Lazy Theta* | 7 | 986 | 5.81e+05 |
| RRT-Connect replanning | 5 | 37 | 6.319e+05 |
| RTAA* L=10 | 0 | 191 | 4.132e+05 |
| RTAA* L=100 | 2 | 983 | 5.156e+05 |
| RTAA* L=1000 | 5 | 4518 | 1.002e+06 |
| LSS-LRTA* L=10 | 0 | 185 | 6.449e+05 |
| LSS-LRTA* L=100 | 2 | 942 | 1.211e+06 |
| LSS-LRTA* L=1000 | 5 | 4240 | 2.733e+06 |
| VFH | 0 | 1716 | 4.363e+05 |

*Source: `results/tables/map_free_agents_effort.csv`*

![Penalty vs compute](results/figures/map_free_penalty_vs_step_compute.png)

## 5. Hypotheses and verdicts

| Hypothesis | Verdict | Evidence |
| --- | --- | --- |
| Any-angle grid search beats 8/26-connected A* on length | Supported: Lazy Theta* 6.3% shorter, Theta* equal to Lazy Theta*, Field D* about 6% shorter than A* | 3.2, wilcoxon_holm |
| Lazy Theta* + shortcut is shorter than RRT* + shortcut | Not supported once clearance is matched: a practical tie (within 0.15%) | 3.6 |
| Sampling planners need much more effort to match grid quality | Partly: RRT* matches Lazy Theta* within seconds; at standard inflation it is the shortest own-code planner | 3.5, 3.7 |
| OMPL's BIT* family is more check-efficient than our RRT* | Supported at equal checks (0.966-0.991) and in first-solution checks | 3.9 |
| GCS gives near-optimal paths with open-source solvers | Not supported with a greedy box decomposition: fine on short, worst on long queries | 3.10 |
| Map-free flight costs little extra length | Supported: D* Lite +0.6-1.1% median; tail driven by stratum, density and height spread | 4.1-4.2 |
| Real-time search trades a little length for much less per-step compute | Supported: up to 45x less worst-step compute for about 4% longer paths (1.169 vs 1.126) | 4.4 |

## 6. Corrections made during the study (methodology)

* **Unshared queries and the identical-query guard.** An early comparison mixed planners run on different
  query sets (anytime planners on q00-q09 only), which made Lazy Theta* look best everywhere. Every
  cross-planner comparison now goes through a hard identical-query guard, and every planner runs on all
  1,620 queries.
* **Smoothed vs unsmoothed headline.** A headline compared Lazy Theta* + shortcut with raw RRT*. It was
  withdrawn; every planner is now reported raw and after the same shortcut pass, compared variant for
  variant, and the Lazy Theta* vs RRT* question is answered at matched clearance.
* **Reference upgrade.** The first reference was the shortest path any planner had found; it was up to 3.4%
  too long, which hid differences near optimality. It was replaced by the near-optimal reference of
  section 2, with an independent 0.5 m check and a seed check.
* **Reference-file naming.** One merged file's `reference_length` once held the best-found length instead of
  the near-optimal one; every data file now sets `reference_length` = ref_length_nearopt, keeps the old
  value as `reference_length_bestfound`, and a check confirms every `length_ratio` uses the reference.
* **Reverse-match labelling.** "OMPL shorter" first counted runs where only OMPL had a path; the outcome
  shares now partition the runs.
* **OMPL 1.7 intermediate solutions** arrive reversed (BIT*, ABIT*) or reversed without endpoints (RRT*,
  Informed RRT*); they are reoriented, completed and accepted only if their length equals OMPL's cost.

## 7. Limitations and caveats

* A point vehicle without dynamics; shortest length is the main objective (energy only as length + k x climb).
* Grid clearance comes from conservative rasterisation; sampling planners keep less clearance at the same
  2 m inflation (hence 3.6).
* OMPL time budgets reflect Python-binding overhead; OMPL is compared by checks.
* The matched-clearance tie rests on the 18-map subset.
* GCS results are specific to Clarabel and the greedy box decomposition.
* JPS-3D's speed is a property of this implementation.
* Time-budgeted results (informed RRT*, RRT-Connect replanning, OMPL, clearance-matched) are not
  bit-reproducible; deterministic planners are.
* The shared 10 s cap is wall-clock time. The Field D* plain variant timed out on 4 queries in the published
  runs; on a slower machine more queries time out (about 9% of Field D* runs in the reproduction check).
  `skyroute run --no-time-cap` (or `planners.wall_clock_cap: false`) lifts the cap, keeps the expansion cap,
  and reproduces the stored results exactly.

## 8. Index

Checks: [results/CHECKS.md](results/CHECKS.md). Coverage of every earlier table and finding:
[results/COVERAGE.md](results/checks/COVERAGE.md). Data: [results/data/README.md](results/data/README.md).

Tables (`results/tables/`): `anyangle_family`, `astar_family`, `best_per_city_raw`, `best_per_city_shortcut`, `city_types`, `clearance_matched`, `clearance_matched_calibration`, `dstar_lite_expansions`, `dstar_lite_penalty_by_cv`, `dstar_lite_penalty_by_density_cv`, `dstar_lite_penalty_by_stratum`, `dstar_lite_tail_logistic`, `dstar_lite_tail_rate`, `dstar_lite_tail_tree_cv`, `dstar_lite_tail_tree_importance`, `dstar_lite_tail_tree_per_city_type`, `energy_ranking_raw`, `energy_ranking_shortcut`, `field_dstar_longer_than_astar`, `gcs_by_machine`, `gcs_per_map`, `gcs_vs_others`, `grid_resolution`, `informed_rrt_star_time_to_match`, `map_free_agents`, `map_free_agents_effort`, `map_free_agents_penalty_by_stratum`, `map_free_success`, `ols_length_ratio_on_city`, `ompl_check_matched`, `ompl_cross_version`, `ompl_prm_amortised`, `ompl_reverse_match`, `ompl_run_logs`, `ompl_time_budgeted`, `reference_effect`, `reference_ompl_60s`, `row_counts`, `sampling_family`, `shortcut_effect`, `t1_all_planners`, `t1_by_city_raw`, `t1_by_city_shortcut`, `wilcoxon_holm`.

Figures (`results/figures/`): `anytime_by_checks.png`, `cities.png`, `dstar_lite_expansions.png`, `dstar_lite_penalty_ccdf.png`, `dstar_lite_penalty_vs_cv.png`, `dstar_lite_tail_logistic.png`, `dstar_lite_tail_rate.png`, `dstar_lite_tail_tree.png`, `dstar_lite_worst_runs.png`, `example_paths.png`, `length_ratio_by_cv.png`, `map_free_penalty_vs_step_compute.png`, `quality_vs_effort.png`.

Reproduction of this codebase against `results/data` (`scripts/reproduce_check.py`):
`results/checks/reproduction_deterministic.csv` (deterministic planners and the informed RRT* replay on 2 maps:
identical lengths to 1e-9 and identical expansions; Field D* with its 10 s wall-clock cap lifted, since that
cap depends on machine speed), `results/checks/reproduction_timed.csv`, `results/checks/reproduction_ompl.csv` and
`results/checks/reproduction_gcs.csv` (1 map each: every returned path valid, lengths within the stored
distribution).
