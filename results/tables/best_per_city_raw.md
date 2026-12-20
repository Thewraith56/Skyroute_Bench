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
