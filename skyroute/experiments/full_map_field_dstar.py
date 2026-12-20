"""3D Field D* (plain and climb cost) on the 3 m grid, every query, raw path plus the exact shortcut pass.
Also stores the reopen and extraction-fallback counts and the start value g(start)."""
from __future__ import annotations

from typing import List

import numpy as np

from .common import all_map_ids, base_row, fill_row, get_map, get_queries, with_shortcut

NAME = "full_map_field_dstar"
DESCRIPTION = "3D Field D*, plain and climb cost (raw + shortcut)"
SECTION = "planners"
WHERE = "laptop"
KIND = "standard"
PLANNERS = ("field_dstar", "field_dstar_climb")
EXTRA_COLUMNS = ("fd_reopen", "fd_fallback_steps", "fd_g_start_m")


def maps(cfg) -> List[str]:
    return all_map_ids(cfg)


def query_indices(cfg) -> List[int]:
    return list(range(cfg.queries.per_map))


def expected_keys(cfg):
    for m in maps(cfg):
        for qi in query_indices(cfg):
            for p in PLANNERS:
                yield (m, "%s_q%02d" % (m, qi), "own", p, 0, np.nan, np.nan, "")


def run_query(map_id: str, qidx: int, cfg) -> list:
    from ..planners.field_dstar import plan_field_dstar
    city, mb = get_map(map_id, cfg)
    q = get_queries(map_id, cfg)[qidx]
    rows = []
    for name, climb in (("field_dstar", False), ("field_dstar_climb", True)):
        r = plan_field_dstar(mb, q.start, q.goal, cfg.planners, climb=climb)
        row = base_row(NAME, city, q)
        row.update(planner=name, planner_seed=0, expansions=r.expansions, cell_checks=r.cell_checks,
                   segment_checks=r.segment_checks, wall_s=r.wall_s, time_to_first_s=r.wall_s,
                   fd_reopen=r.extra.get("reopen", np.nan), fd_fallback_steps=r.extra.get("fallback_steps", np.nan),
                   fd_g_start_m=r.extra.get("g_start_m", np.nan))
        row = fill_row(row, r.path_world, r.success, r.fail_reason, mb, city)
        row, _ = with_shortcut(row, r.path_world, mb, city)
        rows.append(row)
        rows.append({"__path__": (q.query_id, name, 0, None, r.path_world)})
    return rows


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    import sys
    from .runner import run_standard
    return run_standard(sys.modules[__name__], cfg_path, shard, num_shards, workers, maps, root)
