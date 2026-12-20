GCS (Drake, Clarabel, greedy box decomposition) vs other planners. Limitations: the convex relaxation is loose with the open-source solver (no MOSEK), and a GCS path cannot revisit a box of the greedy decomposition.

| planner | success_valid | raw_short | raw_medium | raw_long | raw_all | raw_p95 | shortcut_all | shortcut_p95 | wall_s_median | wall_s_p95 |
|---|---|---|---|---|---|---|---|---|---|---|
| GCS (Drake, Clarabel, greedy box decomposition) | 1 | 1.017 | 1.045 | 1.117 | 1.045 | 1.275 | 1.016 | 1.155 | 67.06 | 184 |
| Lazy Theta* | 1 | 1.056 | 1.028 | 1.018 | 1.029 | 1.093 | 1.011 | 1.055 | 0.01278 | 0.1088 |
| Field D* | 0.9975 | 1.07 | 1.04 | 1.03 | 1.042 | 1.103 | 1.009 | 1.041 | 1.457 | 4.94 |
| A* | 1 | 1.132 | 1.102 | 1.087 | 1.104 | 1.172 | 1.021 | 1.072 | 0.03223 | 0.2257 |
| Our informed RRT* 5 s | 1 | 1.017 | 1.016 | 1.016 | 1.016 | 1.024 | 1.003 | 1.009 | 5.004 | 5.015 |
