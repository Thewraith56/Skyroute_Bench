"""Identity check of the map-free setting: on the first 20 queries, D* Lite and repeated A* (same
sensor, same known map, perturbed tie-breaking) must execute identical cell sequences."""
from __future__ import annotations

from typing import List, Tuple

import numpy as np

from .common import all_map_ids, base_row, fill_row, get_map, get_queries

NAME = "map_free_dstar_check"
DESCRIPTION = "D* Lite vs repeated A*: identical executed paths on the first 20 queries"
SECTION = "map_free"
WHERE = "laptop"
KIND = "standard"


def check_items(cfg) -> List[Tuple[str, int]]:
    """The first `check_queries` (map, query) pairs overall, in sorted map / query order."""
    out = []
    for m in all_map_ids(cfg):
        for q in range(cfg.queries.per_map):
            if len(out) < cfg.map_free.check_queries:
                out.append((m, q))
    return out


def maps(cfg) -> List[str]:
    return sorted({m for m, _ in check_items(cfg)})


def query_indices(cfg) -> List[int]:
    return sorted({q for _, q in check_items(cfg)})


def expected_keys(cfg):
    for m, qi in check_items(cfg):
        for R in cfg.map_free.sensor_ranges_m:
            for p in ("dstar_lite", "astar_replan"):
                yield (m, "%s_q%02d" % (m, qi), "own", p, 0, np.nan, R, "")


def run_query(map_id: str, qidx: int, cfg) -> list:
    from ..online.dstar_lite import run_map_free
    city, mb = get_map(map_id, cfg)
    q = get_queries(map_id, cfg)[qidx]
    rows = []
    for R in cfg.map_free.sensor_ranges_m:
        res = {}
        for pname, meth in (("dstar_lite", "dstar"), ("astar_replan", "astar")):
            r = run_map_free(mb, q.start, q.goal, R, cfg.map_free.n_rays, q.astar_length,
                             cfg.map_free.max_path_factor, method=meth)
            res[pname] = r
            row = base_row(NAME, city, q)
            row.update(planner=pname, planner_seed=0, sensor_range=R, expansions=r.expansions,
                       cell_checks=r.cell_checks, segment_checks=0, wall_s=r.wall_s, time_to_first_s=np.nan,
                       replans=r.replans)
            rows.append(fill_row(row, r.path_world, r.success, r.fail_reason, mb, city))
            if not r.success:
                rows[-1]["length"] = r.executed_length
        same = bool(np.array_equal(res["dstar_lite"].cells, res["astar_replan"].cells))
        rows[-1]["check_identical"] = same
        rows[-2]["check_identical"] = same
    return rows


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    import sys
    from .runner import run_standard
    return run_standard(sys.modules[__name__], cfg_path, shard, num_shards, workers, maps, root)
