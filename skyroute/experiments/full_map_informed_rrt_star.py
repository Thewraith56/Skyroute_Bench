"""Own informed RRT* (k-nearest rewiring, sample rejection and pruning as in OMPL InformedRRT*), 3 seeds
per query, snapshotted at 0.5 / 2 / 5 s within one 5 s run, every query, raw path plus the exact
shortcut pass at each budget. Time-budgeted: never run alongside other timed work."""
from __future__ import annotations

from typing import List

from .common import (all_map_ids, base_row, fill_row, get_map, get_queries, planner_rng_seed,
                     with_shortcut)

NAME = "full_map_informed_rrt_star"
DESCRIPTION = "Own informed RRT*, 3 seeds, 0.5/2/5 s (raw + shortcut); time-budgeted"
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
            for s in range(cfg.planners.anytime_seeds):
                for b in cfg.planners.anytime_budgets_s:
                    yield (m, "%s_q%02d" % (m, qi), "own", "informed_rrt_star", s, b, float("nan"), "")


def run_query(map_id: str, qidx: int, cfg) -> list:
    from ..planners.sampling import plan_informed_rrt_star
    city, mb = get_map(map_id, cfg)
    q = get_queries(map_id, cfg)[qidx]
    rows = []
    for s in range(cfg.planners.anytime_seeds):
        r = plan_informed_rrt_star(mb, q.start, q.goal, cfg.planners,
                                   seed=planner_rng_seed(q.query_id, "informed_rrt_star", s),
                                   checkpoints=cfg.planners.anytime_budgets_s)
        for snap in r.snapshots:
            row = base_row(NAME, city, q)
            row.update(planner="informed_rrt_star", planner_seed=s, budget_s=snap["t_ck"],
                       expansions=snap["expansions"], cell_checks=0, segment_checks=snap["segment_checks"],
                       wall_s=snap["t"], time_to_first_s=r.time_to_first_s)
            p = snap["path"]
            row = fill_row(row, p, p is not None, "no_path_by_budget", mb, city)
            row, _ = with_shortcut(row, p, mb, city)
            rows.append(row)
            rows.append({"__path__": (q.query_id, "informed_rrt_star", s, snap["t_ck"], p)})
    return rows


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    import sys
    from .runner import run_standard
    return run_standard(sys.modules[__name__], cfg_path, shard, num_shards, workers, maps, root)
