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
