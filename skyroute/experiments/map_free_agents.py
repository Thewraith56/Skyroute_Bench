"""Map-free agents: every agent flies with the same range sensor (512 rays) and an optimistic known map,
on every query, at sensor ranges 20 / 40 / 80 m. Agents: D* Lite, repeated A*, RTAA* and LSS-LRTA*
(lookahead 10 / 100 / 1000), repeated Lazy Theta*, VFH, and RRT-Connect replanning (3 seeds, 0.1 s per
replan). Penalty = executed length / full-map A* length of the same query."""
from __future__ import annotations

from typing import List

import numpy as np

from .common import all_map_ids, base_row, fill_row, get_map, get_queries, planner_rng_seed

NAME = "map_free_agents"
DESCRIPTION = "D* Lite, repeated A*, RTAA*, LSS-LRTA*, repeated Lazy Theta*, VFH, RRT-Connect replanning"
SECTION = "map_free"
WHERE = "laptop"
KIND = "standard"


def _jobs(cfg):
    jobs = [("dstar_lite", "dstar_lite", 0, 0), ("repeated_astar", "repeated_astar", 0, 0)]
    for L in cfg.map_free.lookaheads:
        jobs.append(("rtaa", "rtaa_L%d" % L, L, 0))
        jobs.append(("lss_lrta", "lss_lrta_L%d" % L, L, 0))
    jobs += [("repeated_lazy_theta", "repeated_lazy_theta", 0, 0), ("vfh", "vfh", 0, 0)]
    jobs += [("rrt_connect_replan", "rrt_connect_replan", 0, s) for s in range(cfg.planners.anytime_seeds)]
    return jobs


def maps(cfg) -> List[str]:
    return all_map_ids(cfg)


def query_indices(cfg) -> List[int]:
    return list(range(cfg.queries.per_map))


def expected_keys(cfg):
    for m in maps(cfg):
        for qi in query_indices(cfg):
            for R in cfg.map_free.sensor_ranges_m:
                for _agent, pname, _L, seed in _jobs(cfg):
                    yield (m, "%s_q%02d" % (m, qi), "own", pname, seed, np.nan, R, "")


def run_query(map_id: str, qidx: int, cfg) -> list:
    from ..online.agents import run_agent
    city, mb = get_map(map_id, cfg)
    q = get_queries(map_id, cfg)[qidx]
    rows = []
    for R in cfg.map_free.sensor_ranges_m:
        for agent, pname, L, seed in _jobs(cfg):
            r = run_agent(agent, mb, q.start, q.goal, R, cfg.map_free.n_rays, q.astar_length,
                          cfg.map_free.max_path_factor, cfg.planners, lookahead=L,
                          seed=planner_rng_seed(q.query_id, pname, seed))
            row = base_row(NAME, city, q)
            row.update(planner=pname, planner_seed=seed, sensor_range=R, lookahead=L or np.nan,
                       expansions=r.expansions, cell_checks=r.cell_checks, segment_checks=0, wall_s=r.wall_s,
                       time_to_first_s=np.nan, replans=r.replans, max_step_expansions=r.max_step_expansions,
                       max_step_s=r.max_step_s)
            rows.append(fill_row(row, r.path_world, r.success, r.fail_reason, mb, city))
            if not r.success:
                rows[-1]["length"] = r.executed_length   # executed so far (diagnostics)
    return rows


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    import sys
    from .runner import run_standard
    return run_standard(sys.modules[__name__], cfg_path, shard, num_shards, workers, maps, root)
