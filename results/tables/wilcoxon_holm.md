Paired Wilcoxon signed-rank tests (two-sided) with Holm correction over the main pairs. Statistical significance is not practical relevance: see median_a_over_b.

| comparison | n_pairs | median_a_over_b | share_a_shorter | p_raw | note | p_holm | significant_0.05 |
|---|---|---|---|---|---|---|---|
| Lazy Theta* vs A* (raw lengths) | 1620 | 0.9368 | 0.9994 | 4.045e-266 | all 1,620 queries | 4.45e-265 | True |
| Lazy Theta* + shortcut vs our informed RRT* 0.5 s + shortcut (standard inflation) | 1620 | 1.003 | 0.2858 | 4.974e-98 | all 1,620 queries | 3.482e-97 | True |
| Lazy Theta* + shortcut vs our informed RRT* 2 s + shortcut (standard inflation) | 1620 | 1.007 | 0.1111 | 1.939e-232 | all 1,620 queries | 1.745e-231 | True |
| Lazy Theta* + shortcut vs our informed RRT* 5 s + shortcut (standard inflation) | 1620 | 1.008 | 0.07654 | 1.739e-249 | all 1,620 queries | 1.739e-248 | True |
| Lazy Theta* + shortcut vs our informed RRT* 0.5 s + shortcut (matched clearance) | 536 | 0.9991 | 0.5653 | 0.005585 | 18 seed-0 maps x 30 queries; RRT* box inflation calibrated so its median clearance matches | 0.01117 | True |
| Lazy Theta* + shortcut vs our informed RRT* 2 s + shortcut (matched clearance) | 533 | 1.001 | 0.4371 | 3.212e-07 | 18 seed-0 maps x 30 queries; RRT* box inflation calibrated so its median clearance matches | 9.635e-07 | True |
| Lazy Theta* + shortcut vs our informed RRT* 5 s + shortcut (matched clearance) | 533 | 1.002 | 0.3471 | 2.775e-23 | 18 seed-0 maps x 30 queries; RRT* box inflation calibrated so its median clearance matches | 1.11e-22 | True |
| OMPL BIT* 5 s vs our informed RRT* at the same state checks (raw) | 1497 | 0.9904 | 0.6747 | 5.314e-84 | reverse match; queries where both had a path | 3.189e-83 | True |
| OMPL ABIT* 5 s vs our informed RRT* at the same state checks (raw) | 1401 | 0.9797 | 0.7552 | 8.58e-136 | reverse match; queries where both had a path | 6.864e-135 | True |
| OMPL AIT* 5 s vs our informed RRT* at the same state checks (raw) | 21 | 0.9808 | 0.6667 | 0.01417 | reverse match; queries where both had a path | 0.01417 | True |
| OMPL EIT* 5 s vs our informed RRT* at the same state checks (raw) | 365 | 0.9663 | 0.7589 | 1.932e-35 | reverse match; queries where both had a path | 9.662e-35 | True |
