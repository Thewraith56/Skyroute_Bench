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
