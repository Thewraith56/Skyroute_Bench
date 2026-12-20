"""RRT-Connect (own implementation), 5 seeds per query, every query, raw path plus the exact shortcut
pass."""
from __future__ import annotations

from typing import List

import numpy as np

from .common import (all_map_ids, base_row, fill_row, get_map, get_queries, planner_rng_seed,
                     with_shortcut)

NAME = "full_map_rrt_connect"
DESCRIPTION = "RRT-Connect, 5 seeds (raw + shortcut)"
SECTION = "planners"
WHERE = "laptop"
KIND = "standard"


def maps(cfg) -> List[str]:
    return all_map_ids(cfg)


def query_indices(cfg) -> List[int]:
    return list(range(cfg.queries.per_map))


def expected_keys(cfg):
    for m in maps(cfg):
        for qi in query_indices(cfg):
            for s in range(cfg.planners.rrtc_seeds):
                yield (m, "%s_q%02d" % (m, qi), "own", "rrt_connect", s, np.nan, np.nan, "")


def run_query(map_id: str, qidx: int, cfg) -> list:
    from ..planners.sampling import plan_rrt_connect
    city, mb = get_map(map_id, cfg)
    q = get_queries(map_id, cfg)[qidx]
    rows = []
    for s in range(cfg.planners.rrtc_seeds):
        r = plan_rrt_connect(mb, q.start, q.goal, cfg.planners, seed=planner_rng_seed(q.query_id, "rrt_connect", s))
        row = base_row(NAME, city, q)
        row.update(planner="rrt_connect", planner_seed=s, expansions=r.expansions, cell_checks=0,
                   segment_checks=r.segment_checks, wall_s=r.wall_s, time_to_first_s=r.time_to_first_s)
        row = fill_row(row, r.path_world, r.success, r.fail_reason, mb, city)
        row, _ = with_shortcut(row, r.path_world, mb, city)
        rows.append(row)
        rows.append({"__path__": (q.query_id, "rrt_connect", s, None, r.path_world)})
    return rows


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    import sys
    from .runner import run_standard
    return run_standard(sys.modules[__name__], cfg_path, shard, num_shards, workers, maps, root)
