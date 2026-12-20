Time for our informed RRT* (logged improvement curves, 1,620 queries x 3 seeds) to reach Lazy Theta*'s length (raw vs raw, standard inflation).

| tolerance | runs | matched_within_5s | matched_within_0.5s | time_to_match_s_median | time_to_match_s_p75 | time_to_match_s_p95 | lt_time_s_median | time_ratio_rrt_over_lt_median | rrt_segment_checks_median | lt_voxel_lookups_median |
|---|---|---|---|---|---|---|---|---|---|---|
| <= LT length | 4860 | 0.8288 | 0.658 | 0.03754 | 0.398 | 2.073 | 0.01239 | 3.681 | 5320 | 8.547e+04 |
| <= 1% above LT length | 4860 | 0.9947 | 0.908 | 0.02845 | 0.145 | 0.6946 | 0.01282 | 2.741 | 3386 | 9.681e+04 |
