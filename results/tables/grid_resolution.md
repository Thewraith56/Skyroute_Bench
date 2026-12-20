A* and Lazy Theta* on the 2 m grid vs the 3 m grid, six seed-0 maps at density 0.4 (180 queries).

| planner | queries | ratio_2m_median | ratio_3m_same_queries_median | length_2m_over_3m_median | expansions_2m_median | expansions_3m_median | clearance_2m_median | clearance_3m_median |
|---|---|---|---|---|---|---|---|---|
| A* | 180 | 1.092 | 1.101 | 0.9934 | 2.606e+04 | 8098 | 3.689 | 4.5 |
| Lazy Theta* | 180 | 1.018 | 1.026 | 0.9912 | 2730 | 1171 | 3.807 | 4.496 |
