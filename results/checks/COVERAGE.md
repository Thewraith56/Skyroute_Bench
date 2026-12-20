# COVERAGE

Every table, data file and finding of the earlier repository (`urban-planner-bench`: results/SUMMARY.md,
results/ext/summary_ext.md, results/ext/CHECKS.txt, figures/, figures/ext/, results/ext/p1-p6,
results/ext/reference) and where it appears now. "RESULTS x.y" is the section of [RESULTS.md](../RESULTS.md);
tables are in `results/tables/`, figures in `results/figures/`.

## Findings of the earlier summaries

| Earlier finding | Now |
| --- | --- |
| Headline 1: informed RRT* 5 s shortest own-code planner in every city type (1.0163 raw, 1.0028 shortcut) | RESULTS 3.7, best_per_city_raw / _shortcut |
| Headline 2: Lazy Theta* vs RRT* at matched clearance, practical tie within 0.15% | RESULTS 3.6, clearance_matched |
| Headline 3: Lazy Theta* 6.3% shorter than A*, equal to Theta*, Field D* in between | RESULTS 3.2, anyangle_family, wilcoxon_holm |
| Headline 4: JPS-3D exact A* length, 3.5x fewer expansions, about 5x slower | RESULTS 3.3, astar_family, CHECKS (A* family) |
| Headline 5: OMPL reverse match BIT* 0.991, ABIT* 0.980, EIT* 0.966 | RESULTS 3.9, ompl_reverse_match |
| Headline 6: GCS valid everywhere, 1.0165 short / 1.1173 long | RESULTS 3.10, gcs_vs_others |
| Headline 7: map-free D* Lite +0.6% at 40 m; real-time search 45x less step compute | RESULTS 4.1, 4.4, map_free_agents |
| Key numbers: Lazy Theta* vs A* | RESULTS 3.2, wilcoxon_holm |
| Lazy Theta* + exact shortcut as a separate planner | RESULTS 3.4, shortcut_effect (every planner now has a shortcut column) |
| When does informed RRT* match Lazy Theta* | RESULTS 3.5, informed_rrt_star_time_to_match |
| Clearance-matched check (first version, one inflation for all budgets) | superseded by the calibrated per-budget version: RESULTS 3.6, clearance_matched, clearance_matched_calibration |
| Energy-weighted ranking | RESULTS 3.7, energy_ranking_raw / _shortcut (Field D* included) |
| What drives the map-free tail (logistic, tree) | RESULTS 4.2, dstar_lite_tail_* |
| Map-free penalty by stratum, CV, density x CV, tail rate | RESULTS 4.1, dstar_lite_penalty_* , dstar_lite_tail_rate |
| Best planner per city (F3, raw RRT* vs Lazy Theta* + shortcut) | superseded (mixed smoothed and unsmoothed); RESULTS 3.7 and 6 |
| Corrections (unshared queries, smoothed vs unsmoothed, reference upgrade, naming, reverse-match labels) | RESULTS 6 |

## Earlier tables and figures

| Earlier file | Now |
| --- | --- |
| figures/t1_planners | superseded by t1_all_planners (all planners, near-optimal reference) |
| figures/stats_wilcoxon | superseded by wilcoxon_holm |
| figures/stats_ols | ols_length_ratio_on_city |
| figures/rq1_lazy_theta_shortcut | shortcut_effect |
| figures/rq1_rrt_matches_lazy_theta | informed_rrt_star_time_to_match |
| figures/rq1_clearance_matched (v1) | superseded by clearance_matched |
| figures/rq1_clearance_matched_v2, _calibration | clearance_matched, clearance_matched_calibration |
| figures/rq1_clearance_skipped_effect | superseded: skipped counts are now a column of clearance_matched and a CHECKS line |
| figures/rq1_energy_ranking | superseded by energy_ranking_raw / _shortcut |
| figures/rq3_expansions | dstar_lite_expansions |
| figures/rq3_logistic | dstar_lite_tail_logistic |
| figures/rq3_penalty_by_cv, _by_density_cv, _by_stratum | dstar_lite_penalty_by_cv, _by_density_cv, _by_stratum |
| figures/rq3_tail_rate | dstar_lite_tail_rate |
| figures/rq3_tree_cv, _importance, _per_city_type | dstar_lite_tail_tree_cv, _importance, _per_city_type |
| figures/f3_best_planner | superseded by best_per_city_raw / _shortcut |
| figures/comparison_checks.txt | the identical-query guard is a CHECKS line (Fairness) |
| figures/f1_example_cities, cities | example_paths.png, cities.png, city_types |
| figures/f2_quality_vs_compute | superseded by quality_vs_effort.png |
| figures/f4_ratio_by_cv | length_ratio_by_cv.png |
| figures/f5-f9 (penalty, CDF, tail rate, worst runs, expansions) | dstar_lite_penalty_vs_cv, _penalty_ccdf, _tail_rate, _worst_runs, _expansions (.png) |
| figures/f10_energy_ranking | energy_ranking tables (RESULTS 3.7); the bar chart was not carried over |
| figures/f11_rq3_logistic, f12_rq3_tail_tree | dstar_lite_tail_logistic.png, dstar_lite_tail_tree.png |
| figures/ext/t1_all_planners, t1_by_city_raw / _shortcut | t1_all_planners, t1_by_city_raw / _shortcut (identical) |
| figures/ext/best_per_city_raw / _shortcut | best_per_city_raw / _shortcut (identical) |
| figures/ext/wilcoxon_holm | wilcoxon_holm (identical) |
| figures/ext/rq3_success | map_free_success (identical) |
| figures/ext/f_quality_vs_effort, f_anytime_by_checks, f_rq3_penalty_vs_step_compute | quality_vs_effort, anytime_by_checks, map_free_penalty_vs_step_compute (.png) |
| results/ext/p1/rq1_ratios_nearopt | reference_effect, t1_all_planners |
| results/ext/p2/rq3_ext_agents, rq3_ext_penalty_by_stratum | map_free_agents, map_free_agents_penalty_by_stratum, map_free_agents_effort |
| results/ext/p3/rq1_p3_planners | astar_family, anyangle_family |
| results/ext/p4/reverse_match, check_matched_subset, time_budgeted, cross_version, prm_amortised | ompl_reverse_match, ompl_check_matched, ompl_time_budgeted, ompl_cross_version, ompl_prm_amortised (identical) |
| results/ext/p4/reverse_match_queries, reverse_match_runs | not carried over as tables (per-query and per-run detail behind ompl_reverse_match; recomputed inside the analysis) |
| results/ext/p4/p4_report, report_stdout | RESULTS 3.9 and CHECKS (OMPL, Runs); ompl_run_logs |
| results/ext/p5/rq1_p5_planners, longer_than_astar, energy_ranking_* | anyangle_family, field_dstar_longer_than_astar, energy_ranking_raw / _shortcut (identical) |
| results/ext/p6/rq1_gcs_vs_others, rq1_gcs_per_map, p6_report | gcs_vs_others (identical), gcs_per_map, gcs_by_machine, RESULTS 3.10 |
| results/ext/p6/gcs_pilot | dropped (pilot run, not part of the results) |
| results/ext/reference/ref_lengths | results/data/reference_lengths |
| results/ext/reference/older_lengths_below_reference | had 0 rows; replaced by the CHECKS line "valid paths shorter than ref_length_nearopt" |
| results/ext/rrt_eqchecks_v1 | superseded by informed_rrt_star_replay (data) |
| merged CSVs (results/merged_*, results/ext/merged/*) and raw shards | results/data (final merged data only) |
| pilot runs, missing_rows, run logs | dropped (pilots and bookkeeping); OMPL run logs kept as ompl_run_logs.json |

## Checks (results/ext/CHECKS.txt)

| Earlier check section | Now (results/CHECKS.md) |
| --- | --- |
| reference (sources, seed check, 0.5 m check, refinement, edge resolution) | Reference |
| reference ratios and "length_ratio reference" lines | Reference: "every length_ratio uses ref_length_nearopt" |
| map-free agents (row counts, D* Lite = repeated A*) | Data, Map-free |
| grid planners (JPS-3D / ARA* = A*, validity, Theta* <= A*) | A* family, Any-angle |
| check-matched targets, replay reproduction | Fairness |
| OMPL 1.7 runs (rows, validity, resolution, callbacks, exit crashes, cross-version) | OMPL, Runs |
| Field D* (longer than A*, timeouts) | Any-angle |
| GCS (validity, machines) | Data, GCS |
| final cross-tier report (identical-query guard, Wilcoxon) | Fairness, Statistics |

Every item above is either in RESULTS.md, a table or figure it cites, CHECKS.md, or marked superseded or
dropped with the reason.
