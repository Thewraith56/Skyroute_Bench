"""Grid resolution check: A* and Lazy Theta* on the 2 m grid, on the seed-0 maps with density 0.4 (six
maps: both mean heights x three height CVs), every query."""
from __future__ import annotations

from typing import List

import numpy as np

from ..config import all_map_specs
from ..world.city import make_map_id
from .common import base_row, fill_row, get_map, get_queries

NAME = "grid_resolution"
DESCRIPTION = "A* and Lazy Theta* on the 2 m grid, 6 maps"
SECTION = "grid"
WHERE = "laptop"
KIND = "standard"


def maps(cfg) -> List[str]:
    keep = [make_map_id(d, h, cv, s) for d, h, cv, s in all_map_specs(cfg) if s == 0 and d == 0.4]
    return sorted(keep)


def query_indices(cfg) -> List[int]:
    return list(range(cfg.queries.per_map))


def expected_keys(cfg):
    for m in maps(cfg):
        for qi in query_indices(cfg):
            for p in ("astar_2m", "lazy_theta_2m"):
                yield (m, "%s_q%02d" % (m, qi), "own", p, 0, np.nan, np.nan, "")


def run_query(map_id: str, qidx: int, cfg) -> list:
    from ..planners.grid import plan_astar, plan_lazy_theta
    q = get_queries(map_id, cfg)[qidx]
    city, mb2 = get_map(map_id, cfg, cfg.grid.voxel_m_fine)
    rows = []
    for name, fn in (("astar", plan_astar), ("lazy_theta", plan_lazy_theta)):
        r = fn(mb2, q.start, q.goal, cfg.planners)
        row = base_row(NAME, city, q)
        row.update(planner=name + "_2m", planner_seed=0, expansions=r.expansions, cell_checks=r.cell_checks,
                   segment_checks=r.segment_checks, wall_s=r.wall_s,
                   time_to_first_s=r.wall_s if r.success else np.nan)
        rows.append(fill_row(row, r.path_world, r.success, r.fail_reason, mb2, city))
    return rows


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    import sys
    from .runner import run_standard
    return run_standard(sys.modules[__name__], cfg_path, shard, num_shards, workers, maps, root)
