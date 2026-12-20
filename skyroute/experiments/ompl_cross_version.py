"""OMPL 2.x cross-version runs (nanobind bindings, `pip install ompl`): BIT* on q00-q09 of every map and
OMPL Informed RRT* on the first 2 queries of 30 maps, 3 seeds, 0.5 / 2 / 5 s. Kept only to compare with
the OMPL 1.7 runs on shared queries (median length ratio, collision checks). Needs OMPL 2.x (Linux / WSL)."""
from __future__ import annotations

from typing import List

import numpy as np

from .common import all_map_ids, base_row, fill_row, get_map, get_queries, planner_rng_seed

NAME = "ompl_cross_version"
DESCRIPTION = "OMPL 2.x BIT* (q00-q09) and Informed RRT* (2 queries x 30 maps), for the cross-version check"
SECTION = "ompl"
WHERE = "linux"
KIND = "standard"


def informed_maps(cfg) -> List[str]:
    """30 maps spread evenly over the sorted id list (balanced over city types)."""
    ids = all_map_ids(cfg)
    n = min(int(cfg.section("ompl")["cross_version_informed_maps"]), len(ids))
    return [ids[int(i * len(ids) / n)] for i in range(n)]


def maps(cfg) -> List[str]:
    return all_map_ids(cfg)


def query_indices(cfg) -> List[int]:
    return list(range(int(cfg.section("ompl")["cross_version_queries_per_map"])))


def _jobs(cfg, map_id, qidx):
    jobs = [("bitstar", "BITstar")]
    if map_id in set(informed_maps(cfg)) and qidx < int(cfg.section("ompl")["cross_version_informed_queries"]):
        jobs.append(("informed_rrt_star", "InformedRRTstar"))
    return jobs


def expected_keys(cfg):
    for m in maps(cfg):
        for qi in query_indices(cfg):
            for pname, _ in _jobs(cfg, m, qi):
                for s in range(cfg.planners.anytime_seeds):
                    for b in cfg.planners.anytime_budgets_s:
                        yield (m, "%s_q%02d" % (m, qi), "ompl", pname, s, b, np.nan, "")


def run_query(map_id: str, qidx: int, cfg) -> list:
    from ..planners.ompl_adapter import plan_ompl
    city, mb = get_map(map_id, cfg)
    q = get_queries(map_id, cfg)[qidx]
    rows = []
    for pname, oname in _jobs(cfg, map_id, qidx):
        for s in range(cfg.planners.anytime_seeds):
            r = plan_ompl(oname, mb, q.start, q.goal, cfg.planners, seed=planner_rng_seed(q.query_id, pname, s),
                          checkpoints=cfg.planners.anytime_budgets_s)
            for snap in r.snapshots:
                row = base_row(NAME, city, q)
                row.update(planner=pname, impl="ompl", planner_seed=s, budget_s=snap["t_ck"], expansions=np.nan,
                           cell_checks=0, segment_checks=snap["segment_checks"], wall_s=snap["t"],
                           time_to_first_s=r.time_to_first_s)
                p = snap["path"]
                rows.append(fill_row(row, p, p is not None, "no_path_by_budget", mb, city))
            rows.append({"__curve__": {"map_id": map_id, "query_id": q.query_id, "planner": pname + "_ompl",
                                       "planner_seed": s, "curve": r.curve, "checks": r.curve_checks}})
    return rows


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    import sys
    from ..planners.ompl_adapter import ompl_available
    from .runner import run_standard
    if not ompl_available():
        raise SystemExit("ompl_cross_version needs OMPL 2.x (pip install ompl); no Windows build: run on Linux or WSL")
    return run_standard(sys.modules[__name__], cfg_path, shard, num_shards, workers, maps, root)
