Own sampling planners: RRT-Connect (5 seeds) and informed RRT* at 5 s (3 seeds); median over seeds per query.

| planner | runs | success | raw_short | raw_medium | raw_long | raw_all | shortcut_all | climb_m_median | wall_s_median | wall_s_p95 | expansions_median | cell_checks_median | segment_checks_median |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| RRT-Connect | 8100 | 1 | 1.302 | 1.186 | 1.139 | 1.192 | 1.036 | 17.24 | 0.004796 | 0.01784 | 16 | 0 | 46 |
| Our informed RRT* 5 s | 4860 | 1 | 1.017 | 1.016 | 1.016 | 1.016 | 1.003 | 10.48 | 5.004 | 5.015 | 5.51e+04 | 0 | 4.396e+05 |
