"""Full-map grid planners on the 3 m 26-connected grid: A*, weighted A* (w = 1.5), 2.5D A*, Lazy Theta*,
Theta*, ARA* and JPS-3D, every query, raw path plus the exact shortcut pass. ARA* also logs its
per-epsilon improvement (curves file)."""
from __future__ import annotations

from typing import List

import numpy as np

from .common import all_map_ids, base_row, fill_row, get_map, get_queries, with_shortcut

NAME = "full_map_grid"
DESCRIPTION = "A*, weighted A*, 2.5D A*, Lazy Theta*, Theta*, ARA*, JPS-3D (raw + shortcut)"
SECTION = "planners"
WHERE = "laptop"
KIND = "standard"
PLANNERS = ("astar", "wastar", "lazy_theta", "astar25", "theta", "ara", "jps3d")


def maps(cfg) -> List[str]:
    return all_map_ids(cfg)


def query_indices(cfg) -> List[int]:
    return list(range(cfg.queries.per_map))


def expected_keys(cfg):
    for m in maps(cfg):
        for qi in query_indices(cfg):
            qid = "%s_q%02d" % (m, qi)
            for p in PLANNERS:
                yield (m, qid, "own", p, 0, np.nan, np.nan, "")


def run_query(map_id: str, qidx: int, cfg) -> list:
    from ..planners.grid import GRID_PLANNERS, plan_ara, plan_jps, plan_theta
    city, mb = get_map(map_id, cfg)
    q = get_queries(map_id, cfg)[qidx]
    rows = []
    fns = list(GRID_PLANNERS.items()) + [("theta", plan_theta), ("ara", plan_ara), ("jps3d", plan_jps)]
    for name, fn in fns:
        r = fn(mb, q.start, q.goal, cfg.planners)
        row = base_row(NAME, city, q)
        log = (r.extra or {}).get("log") if hasattr(r, "extra") else None
        row.update(planner=name, planner_seed=0, expansions=r.expansions, cell_checks=r.cell_checks,
                   segment_checks=r.segment_checks, wall_s=r.wall_s,
                   time_to_first_s=(log[0][1] if name == "ara" and log else r.wall_s))
        row = fill_row(row, r.path_world, r.success, r.fail_reason, mb, city)
        row, _ = with_shortcut(row, r.path_world, mb, city)
        rows.append(row)
        rows.append({"__path__": (q.query_id, name, 0, None, r.path_world)})
        if name == "ara" and log:
            rows.append({"__curve__": {"map_id": map_id, "query_id": q.query_id, "planner": "ara",
                                       "planner_seed": 0, "curve": [(t_, L_) for (_e, t_, _x, L_) in log],
                                       "checks": [x_ for (_e, _t, x_, _L) in log]}})
    return rows


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    import sys
    from .runner import run_standard
    return run_standard(sys.modules[__name__], cfg_path, shard, num_shards, workers, maps, root)
