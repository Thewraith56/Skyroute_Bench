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
