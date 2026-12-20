The exact shortcut pass applied to every planner's path: length ratio before and after, and the minimum clearance to the real buildings.

| planner | queries | raw_median | shortcut_median | shortcut_over_raw_median | clearance_raw_m_median | clearance_shortcut_m_median | shortcut_segment_checks_median |
|---|---|---|---|---|---|---|---|
| A* | 1620 | 1.104 | 1.021 | 0.9301 | 4.513 | 4.034 | 13 |
| Weighted A* | 1620 | 1.117 | 1.02 | 0.9195 | 4.5 | 3.761 | 15 |
| Lazy Theta* | 1620 | 1.029 | 1.011 | 0.9851 | 4.588 | 4.34 | 4 |
| 2.5D A* | 1620 | 1.159 | 1.031 | 0.905 | 4.5 | 4.319 | 12 |
| Theta* | 1620 | 1.028 | 1.011 | 0.9854 | 4.543 | 4.357 | 4 |
| ARA* | 1620 | 1.104 | 1.021 | 0.9301 | 4.513 | 4.037 | 12 |
| JPS-3D | 1620 | 1.104 | 1.034 | 0.9414 | 4.517 | 4.304 | 7 |
| Field D* | 1616 | 1.042 | 1.009 | 0.9706 | 4.861 | 2.871 | 26 |
| Field D* (climb cost) | 1620 | 1.046 | 1.011 | 0.9694 | 4.934 | 2.909 | 25 |
| Our informed RRT* 5 s | 1620 | 1.016 | 1.003 | 0.9869 | 2.682 | 2.639 | 27 |
| RRT-Connect | 1620 | 1.192 | 1.036 | 0.8783 | 2.836 | 3.354 | 15 |
| GCS (Drake, Clarabel, greedy box decomposition) | 1620 | 1.045 | 1.016 | 0.9864 | 3.59 | 3.258 | 8 |
