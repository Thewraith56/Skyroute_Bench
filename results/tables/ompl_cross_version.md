OMPL 2.0.3 vs 1.7.0 on shared queries at equal time budgets (length / ref_length_nearopt).

| planner | budget_s | shared_queries | ratio_ompl_2x | ratio_ompl_1_7 | median_1_7_over_2x | success_ompl_2x | success_ompl_1_7 | state_checks_ompl_1_7_median |
|---|---|---|---|---|---|---|---|---|
| bitstar | 0.5 | 540 | 1.034 | 1.05 | 1.014 | 1 | 1 | 2.597e+04 |
| bitstar | 2 | 540 | 1.028 | 1.038 | 1.009 | 1 | 1 | 4.455e+04 |
| bitstar | 5 | 540 | 1.026 | 1.033 | 1.006 | 1 | 1 | 6.176e+04 |
| informed_rrt_star | 0.5 | 59 | 1.06 | 1.533 | 1.362 | 0.9944 | 0.8778 | 2.58e+04 |
| informed_rrt_star | 2 | 59 | 1.006 | 1.445 | 1.433 | 1 | 0.9333 | 6.824e+04 |
| informed_rrt_star | 5 | 59 | 1.003 | 1.158 | 1.152 | 1 | 0.9556 | 1.595e+05 |
