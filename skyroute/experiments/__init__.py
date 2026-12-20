"""Every experiment of SkyRoute Bench. Each module defines NAME, DESCRIPTION, SECTION (its config
section), WHERE (laptop / linux / wsl), KIND (standard / ompl / gcs / custom), expected_keys(cfg) and
run(cfg_path, shard, num_shards, workers, maps, root)."""
from __future__ import annotations

import importlib
from typing import Dict, List

EXPERIMENTS: List[str] = [
    "full_map_grid",
    "full_map_field_dstar",
    "full_map_rrt_connect",
    "full_map_informed_rrt_star",
    "grid_resolution",
    "visibility_graph_reference",
    "ompl_reference",
    "informed_rrt_star_replay",
    "ompl_planners",
    "ompl_prm_amortised",
    "ompl_cross_version",
    "clearance_matched",
    "gcs",
    "map_free_agents",
    "map_free_dstar_check",
]

# sections of notebooks/skyroute_run_all.ipynb (run in this order)
NOTEBOOK_STANDARD = ["full_map_grid", "full_map_field_dstar", "full_map_rrt_connect", "full_map_informed_rrt_star",
                     "grid_resolution", "clearance_matched", "map_free_agents", "map_free_dstar_check",
                     "ompl_cross_version"]
NOTEBOOK_OMPL = ["ompl_reference", "ompl_planners", "ompl_prm_amortised"]
NOTEBOOK_GCS = ["gcs"]


def get(name: str):
    if name not in EXPERIMENTS:
        raise KeyError("unknown experiment %r; known: %s" % (name, ", ".join(EXPERIMENTS)))
    return importlib.import_module("%s.%s" % (__name__, name))


def expected_rows(name: str, cfg) -> int:
    mod = get(name)
    if name == "visibility_graph_reference":
        from .common import all_map_ids, seed0_map_ids
        return len(all_map_ids(cfg)) * cfg.queries.per_map + len(seed0_map_ids(cfg)) * cfg.queries.per_map
    if name == "informed_rrt_star_replay":
        from .common import all_map_ids
        return (len(all_map_ids(cfg)) * cfg.queries.per_map * cfg.planners.anytime_seeds *
                len(cfg.planners.anytime_budgets_s))
    return sum(1 for _ in mod.expected_keys(cfg))


def table(cfg) -> List[Dict]:
    rows = []
    for n in EXPERIMENTS:
        m = get(n)
        rows.append({"experiment": n, "section": m.SECTION, "where": m.WHERE, "kind": m.KIND,
                     "expected_rows": expected_rows(n, cfg), "description": m.DESCRIPTION})
    return rows
