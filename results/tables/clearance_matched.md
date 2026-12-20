Clearance-matched comparison (18 seed-0 maps x 30 queries x 3 seeds): RRT* rerun with a per-budget box inflation calibrated so its median minimum clearance matches the Lazy Theta* variant it is compared with; ratio = RRT* / Lazy Theta* per query (median over seeds), < 1 means RRT* is shorter.

| comparison | budget_s | stratum | queries | skipped_endpoint_inside | rrt_over_ref_median | lazy_theta_over_ref_median | rrt_over_lazy_theta_median | share_rrt_shorter |
|---|---|---|---|---|---|---|---|---|
| raw RRT* vs raw Lazy Theta* | 0.5000 | all | 533 | 21 | 1.0290 | 1.0282 | 1.0020 | 0.4522 |
| raw RRT* vs raw Lazy Theta* | 0.5000 | short | 178 |  | 1.0339 | 1.0519 | 0.9819 | 0.8315 |
| raw RRT* vs raw Lazy Theta* | 0.5000 | medium | 177 |  | 1.0283 | 1.0278 | 1.0021 | 0.4237 |
| raw RRT* vs raw Lazy Theta* | 0.5000 | long | 178 |  | 1.0262 | 1.0176 | 1.0097 | 0.1011 |
| raw RRT* vs raw Lazy Theta* | 2.0000 | all | 532 | 24 | 1.0244 | 1.0282 | 0.9976 | 0.5752 |
| raw RRT* vs raw Lazy Theta* | 2.0000 | short | 178 |  | 1.0311 | 1.0519 | 0.9803 | 0.8708 |
| raw RRT* vs raw Lazy Theta* | 2.0000 | medium | 177 |  | 1.0238 | 1.0278 | 0.9966 | 0.6102 |
| raw RRT* vs raw Lazy Theta* | 2.0000 | long | 177 |  | 1.0210 | 1.0176 | 1.0053 | 0.2429 |
| raw RRT* vs raw Lazy Theta* | 5.0000 | all | 528 | 36 | 1.0237 | 1.0282 | 0.9966 | 0.6098 |
| raw RRT* vs raw Lazy Theta* | 5.0000 | short | 175 |  | 1.0303 | 1.0524 | 0.9804 | 0.8800 |
| raw RRT* vs raw Lazy Theta* | 5.0000 | medium | 176 |  | 1.0227 | 1.0279 | 0.9960 | 0.6364 |
| raw RRT* vs raw Lazy Theta* | 5.0000 | long | 177 |  | 1.0189 | 1.0176 | 1.0033 | 0.3164 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 0.5000 | all | 536 | 12 | 1.0121 | 1.0115 | 1.0009 | 0.4347 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 0.5000 | short | 180 |  | 1.0161 | 1.0219 | 0.9943 | 0.7056 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 0.5000 | medium | 178 |  | 1.0102 | 1.0092 | 1.0011 | 0.3989 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 0.5000 | long | 178 |  | 1.0089 | 1.0061 | 1.0026 | 0.1966 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 2.0000 | all | 533 | 21 | 1.0099 | 1.0114 | 0.9992 | 0.5629 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 2.0000 | short | 178 |  | 1.0160 | 1.0219 | 0.9939 | 0.7697 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 2.0000 | medium | 177 |  | 1.0089 | 1.0093 | 0.9994 | 0.5650 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 2.0000 | long | 178 |  | 1.0069 | 1.0061 | 1.0007 | 0.3539 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 5.0000 | all | 533 | 21 | 1.0092 | 1.0114 | 0.9985 | 0.6529 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 5.0000 | short | 178 |  | 1.0150 | 1.0219 | 0.9932 | 0.7978 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 5.0000 | medium | 177 |  | 1.0076 | 1.0093 | 0.9986 | 0.6667 |
| RRT* + shortcut vs Lazy Theta* + shortcut | 5.0000 | long | 178 |  | 1.0060 | 1.0061 | 1.0000 | 0.4944 |
