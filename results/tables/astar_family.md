A* family on the 3 m grid, all 1,620 queries (ratios = median length / ref_length_nearopt).

| planner | runs | success | raw_short | raw_medium | raw_long | raw_all | shortcut_all | climb_m_median | wall_s_median | wall_s_p95 | expansions_median | cell_checks_median | segment_checks_median |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A* | 1620 | 1 | 1.132 | 1.102 | 1.087 | 1.104 | 1.021 | 3 | 0.03223 | 0.2257 | 5853 | 3.07e+05 | 0 |
| Weighted A* | 1620 | 1 | 1.14 | 1.114 | 1.1 | 1.117 | 1.02 | 3 | 0.01153 | 0.02355 | 94 | 7390 | 0 |
| ARA* | 1620 | 1 | 1.132 | 1.102 | 1.087 | 1.104 | 1.021 | 3 | 0.128 | 0.3337 | 5965 | 5.491e+05 | 0 |
| JPS-3D | 1620 | 1 | 1.132 | 1.102 | 1.087 | 1.104 | 1.034 | 3 | 0.1806 | 3.531 | 1682 | 2.945e+05 | 0 |
| 2.5D A* | 1620 | 1 | 1.218 | 1.148 | 1.119 | 1.159 | 1.031 | 1.738 | 0.01352 | 0.03167 | 931.5 | 1.783e+04 | 0 |
