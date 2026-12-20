# results/data

The final merged data of every experiment (one file per experiment; no raw shards). `skyroute analyse`
regenerates every table, figure and `results/CHECKS.md` from these files alone. Large tables are gzip
CSV (`pandas.read_csv` reads them directly). Columns that were empty for every row of a file are
omitted from that file.

## Files

| File | Rows | What it holds |
| --- | ---: | --- |
| full_map_grid.csv.gz | 11,340 | A*, weighted A*, Lazy Theta*, 2.5D A*, Theta*, ARA*, JPS-3D on all 1,620 queries (raw + shortcut) |
| full_map_grid_ara_log.csv.gz | 8,100 | ARA* best length and cumulative expansions after each epsilon (3.0 ... 1.0) |
| full_map_field_dstar.csv.gz | 3,240 | 3D Field D*, plain and climb cost (raw + shortcut) |
| full_map_rrt_connect.csv.gz | 8,100 | RRT-Connect, 5 seeds (raw + shortcut) |
| full_map_informed_rrt_star.csv.gz | 14,580 | our informed RRT*, 3 seeds, snapshots at 0.5 / 2 / 5 s (raw + shortcut) |
| informed_rrt_star_time_curves.csv.gz | 117,540 | every improvement (time, best length, segment checks) of informed RRT* runs on all queries, 3 seeds (the time-to-match analysis) |
| informed_rrt_star_replay.csv.gz | 14,580 | iteration-capped replay of every informed RRT* run: OMPL-equivalent state checks at each budget, and whether it reproduces the stored run |
| informed_rrt_star_replay_targets.csv.gz | 4,860 | check-matched targets per (query, budget): median over seeds of the equivalent state checks |
| informed_rrt_star_replay_curves.npz | 14,580 runs | per (query, seed): `qid|seed|eq` cumulative equivalent checks, `|best` best length at each improvement, `|eqmax` checks replayed |
| grid_resolution.csv.gz | 360 | A* and Lazy Theta* on the 2 m grid, six seed-0 maps at density 0.4 |
| visibility_graph_reference.csv.gz | 1,620 | 2 m visibility graph on all queries, with edge refinement and shortcut (reference candidate) |
| visibility_graph_check.csv.gz | 540 | independent 0.5 m visibility graph on the seed-0 maps (reference check) |
| reference_lengths.csv.gz | 1,620 | the near-optimal reference per query and its source |
| ompl_reference.csv.gz | 3,596 | OMPL 1.7 EIT* and BIT* at 60 s (seed 0; two extra EIT* seeds on 178 queries) |
| ompl_planners.csv.gz | 162,000 | OMPL 1.7 planners, 3 seeds, time-budgeted on all queries and check-matched on 180 |
| ompl_prm_amortised.csv.gz | 43,740 | PRM* amortised roadmaps and LazyPRM* roadmap reuse |
| ompl_cross_version.csv.gz | 5,400 | OMPL 2.0.3 BIT* (q00-q09) and Informed RRT* (2 queries x 30 maps) |
| ompl_cross_version_curves.csv.gz | 20,970 | improvement curves of the OMPL 2.0.3 runs |
| ompl_run_logs.json | 15 shards | run logs of the OMPL 1.7 experiments (items, retries, failures, exit crashes, seconds) |
| gcs.csv.gz | 1,620 | GCS (Drake, Clarabel, greedy box decomposition), raw + shortcut |
| clearance_matched.csv.gz | 9,720 | informed RRT* rerun with clearance matched to Lazy Theta* (18 maps x 30 queries x 3 seeds x 2 references x 3 budgets) |
| clearance_matched_calibration.json | | targets, calibrated inflations and the calibration log |
| map_free_agents.csv.gz | 63,180 | every map-free agent at sensor ranges 20 / 40 / 80 m on all queries |
| map_free_dstar_check.csv.gz | 120 | D* Lite vs repeated A*: identical executed paths on the first 20 queries |

## Columns of the run tables

**Identification:** `experiment`, `map_id` (`d<density>_h<mean height>_cv<height CV>_s<seed>`), `query_id`
(`<map_id>_q<NN>`, q00-q09 short, q10-q19 medium, q20-q29 long), `stratum`, `planner`, `planner_seed`,
`budget_s` (time budget, anytime planners), `budget_mode` (OMPL: `time` or `checks`), `sensor_range`
(map-free, metres), `lookahead` (RTAA*, LSS-LRTA*), `impl` (`own`, `ompl` = OMPL 2.0.3, `ompl17` = OMPL
1.7.0, `drake`).

**City and query features:** `density`, `mean_h`, `cv` (targets), `seed_map`, `realised_density`,
`realised_mean_h`, `realised_cv`, `realised_cv_eff`, `frac_above_ceiling`, `mean_street_w`,
`straight_dist`, `alt_diff` (m), `blocked_frac` (share of the straight segment inside buildings),
`max_roof_under`.

**Outcome:** `success` (a path was returned and is valid on exact geometry), `fail_reason`, `length`,
`climb`, `descent` (m), `turning` (rad), `min_clearance` (m, to the real buildings). Map-free failures keep
the executed length so far in `length`.

**Shortcut pass:** `sc_valid`, `sc_length`, `sc_climb`, `sc_descent`, `sc_turning`, `sc_min_clearance`,
`sc_segment_checks`, `sc_wall_s`.

**Effort:** `expansions`, `cell_checks` (voxel look-ups), `segment_checks` (exact segment-box tests),
`state_checks` and `motion_calls` (OMPL: state-validity evaluations, primary; motion-validator calls,
secondary), `ompl_resolution_m`, `wall_s`, `time_to_first_s`, `replans`, `max_step_expansions` and
`max_step_s` (map-free: worst single planning step).

**Reference:** `reference_length` = ref_length_nearopt, `length_ratio` = length / reference_length (successful
runs), `reference_length_bestfound` (shortest valid length of the earlier full-map runs, kept for
comparison only).

**Experiment-specific:** OMPL `check_subset`, `check_target`, `target_share` (checks used / target),
`snap_reached`, `intermediate_callbacks`, `cb_total`, `cb_reoriented`, `cb_completed`, `cb_accepted`,
`cb_rejected`, `cb_max_rel_diff` (normalisation of intermediate solutions), `fmt_samples`; PRM
`stage_reached`, `query_s`, `query_state_checks`, `roadmap_s`, `roadmap_state_checks`, `milestones`; GCS
`planner_label`, `gcs_boxes`, `gcs_box_edges`, `gcs_max_box_xy_m`, `gcs_decompose_s`, `gcs_build_s`,
`gcs_max_rounded_paths`, `gcs_max_rounding_trials`, `gcs_cost`, `gcs_solver`, `machine`; map-free check
`check_identical`. Clearance-matched rows use `raw_*` and `sc_*` metrics, `reference` (raw / shortcut),
`seed` and `inflation_m`. Visibility-graph rows hold `visgraph_length`, `valid`, `bound_factor`,
`graph_nodes_total`, `nodes_after_pruning`, `best_found_length` (pruning bound) and, for the reference,
`refined_length`, `refined_valid`, `refine_fallback`, `shortcut_valid`, `candidate_length`.

## Provenance

Merged from the raw shards of the published runs (a laptop, WSL and cloud machines). The extraction-fallback count of
Field D* was not stored in the published rows (the current code stores it as `fd_fallback_steps`).
