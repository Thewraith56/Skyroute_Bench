"""Shared run logic for every experiment: result columns, per-process map/query caches, JIT warm-up,
row construction, exact-geometry validation, the shortcut pass and deterministic planner seeds."""
from __future__ import annotations

from typing import Dict, List, Tuple

import numpy as np

from ..config import Config, all_map_specs
from ..planners.shortcut import add_shortcut  # noqa: F401  (re-exported for the experiment modules)
from ..world.city import City, generate_city_from_id, make_map_id, seed_from_string
from ..world.maps import MapBundle, build_maps
from ..world.metrics import path_metrics
from ..world.queries import Query, generate_queries
from ..world.validate import validate_path

COLUMNS = [
    "experiment", "map_id", "density", "mean_h", "cv", "seed_map", "realised_density", "realised_mean_h",
    "realised_cv", "realised_cv_eff", "frac_above_ceiling", "mean_street_w", "query_id", "stratum",
    "straight_dist", "alt_diff", "blocked_frac", "max_roof_under", "planner", "planner_seed",
    "budget_s", "sensor_range", "success", "fail_reason", "length", "climb", "descent", "turning",
    "min_clearance", "expansions", "cell_checks", "segment_checks", "wall_s", "time_to_first_s",
    "replans", "impl", "check_identical", "lookahead", "max_step_expansions", "max_step_s",
    "sc_valid", "sc_length", "sc_climb", "sc_descent", "sc_turning", "sc_min_clearance",
    "sc_segment_checks", "sc_wall_s", "state_checks", "motion_calls", "ompl_resolution_m",
]

# ------------------------------------------------------------------ per-process caches

_CACHE: Dict[Tuple[str, float], Tuple[City, MapBundle]] = {}
_QCACHE: Dict[str, List[Query]] = {}


def get_map(map_id: str, cfg: Config, voxel_m: float = None) -> Tuple[City, MapBundle]:
    v = float(voxel_m if voxel_m is not None else cfg.grid.voxel_m)
    key = (map_id, v)
    if key not in _CACHE:
        if len(_CACHE) > 8:
            _CACHE.clear()
        city = generate_city_from_id(map_id, cfg)
        _CACHE[key] = (city, build_maps(city, cfg, v))
    return _CACHE[key]


def get_queries(map_id: str, cfg: Config) -> List[Query]:
    if map_id not in _QCACHE:
        if len(_QCACHE) > 8:
            _QCACHE.clear()
        _, mb = get_map(map_id, cfg)
        _, mb_fine = get_map(map_id, cfg, cfg.grid.voxel_m_fine)
        _QCACHE[map_id] = generate_queries(mb, cfg, query_seed=0, mb_fine=mb_fine)
    return _QCACHE[map_id]


def warmup(cfg: Config) -> None:
    """Compile (or load from cache) every numba kernel on a tiny map, so the first measured run in
    each worker process does not include JIT time in its wall_s. JPS-3D kernels use cache=False and
    therefore compile here in every worker."""
    from ..planners.field_dstar import plan_field_dstar
    from ..planners.grid import GRID_PLANNERS, plan_ara, plan_jps, plan_theta
    from ..planners.sampling import plan_informed_rrt_star, plan_rrt_connect
    from ..world.collision import line_of_sight_grid, segment_free_boxes
    g = np.zeros((12, 12, 10), dtype=bool)
    g[:, :, :2] = True
    g[5:7, 3:9, :6] = True
    boxes = np.array([[13.0, 7.0, 0.0, 23.0, 29.0, 18.0]])
    mb = MapBundle(city=None, boxes_inflated=boxes, voxel_m=3.0, grid=g,
                   hmap=np.where(g[:, :, 2:].any(axis=2), 18.0, 0.0), floor_m=5.0,
                   ceiling_m=30.0, size_xy=36.0)
    a = np.array([4.5, 16.5, 7.5])
    b = np.array([31.5, 16.5, 7.5])
    for fn in GRID_PLANNERS.values():
        fn(mb, a, b, cfg.planners)
    plan_rrt_connect(mb, a, b, cfg.planners, seed=0)
    plan_informed_rrt_star(mb, a, b, cfg.planners, seed=0, budget_s=0.05, checkpoints=(0.01, 0.05))
    segment_free_boxes(a, b, boxes)
    line_of_sight_grid([0, 0, 2], [5, 5, 5], g, 3.0)
    for fn in (plan_theta, plan_ara, plan_jps):
        fn(mb, a, b, cfg.planners)
    plan_field_dstar(mb, a, b, cfg.planners)
    plan_field_dstar(mb, a, b, cfg.planners, climb=True)


# ------------------------------------------------------------------ which maps / queries

def all_map_ids(cfg: Config) -> List[str]:
    return sorted(make_map_id(*s) for s in all_map_specs(cfg))


def seed0_map_ids(cfg: Config) -> List[str]:
    """The seed-0 map of each of the 18 city types."""
    return sorted({make_map_id(d, h, cv, 0) for d, h, cv, s in all_map_specs(cfg)})


def planner_rng_seed(query_id: str, planner: str, s: int) -> int:
    return seed_from_string("%s|%s|%d" % (query_id, planner, s)) % (2 ** 32)


# ------------------------------------------------------------------ rows

def base_row(experiment: str, city: City, q: Query) -> dict:
    st = city.stats
    row = {c: np.nan for c in COLUMNS}
    row.update({
        "experiment": experiment, "map_id": city.map_id, "density": city.density, "mean_h": city.mean_h,
        "cv": city.cv, "seed_map": city.seed, "realised_density": st["realised_density"],
        "realised_mean_h": st["realised_mean_h"], "realised_cv": st["realised_cv"],
        "realised_cv_eff": st["realised_cv_eff"], "frac_above_ceiling": st["frac_above_ceiling"],
        "mean_street_w": st["mean_street_w"], "query_id": q.query_id, "stratum": q.stratum,
        "straight_dist": q.straight_dist, "alt_diff": q.alt_diff, "blocked_frac": q.blocked_frac,
        "max_roof_under": q.max_roof_under, "replans": 0, "impl": "own",
    })
    return row


def fill_row(row: dict, path, ok_planner: bool, reason: str, mb: MapBundle, city: City) -> dict:
    """Validate a returned path on the exact geometry and add its metrics (success = valid path)."""
    if ok_planner:
        ok, why = validate_path(path, mb.boxes_inflated, mb.floor_m, mb.ceiling_m, mb.size_xy)
    else:
        ok, why = False, reason
    row["success"] = bool(ok)
    row["fail_reason"] = "" if ok else (why or "unknown")
    if ok:
        row.update(path_metrics(path, city.boxes))
    return row


def with_shortcut(row: dict, path, mb: MapBundle, city: City):
    """add_shortcut, always returning (row, shortcut_path_or_None)."""
    out = add_shortcut(row, path, mb, city)
    return out if isinstance(out, tuple) else (out, None)


def split_paths(rows: List[dict]):
    """Remove path records ("__path__": (query_id, planner, seed, budget, path)) from rows."""
    from ..utils.pathstore import path_key
    keep, paths = [], {}
    for r in rows:
        if "__path__" in r:
            qid, planner, seed, budget, p = r["__path__"]
            if p is not None:
                paths[path_key(qid, planner, seed, budget)] = p
        else:
            keep.append(r)
    return keep, paths


def split_rows(rows: List[dict]):
    """Separate result rows from improvement-curve records ("__curve__")."""
    res, curves = [], []
    for r in rows:
        if "__curve__" in r:
            c = r["__curve__"]
            chk = c.get("checks") or [np.nan] * len(c["curve"])
            for (t, L), sc in zip(c["curve"], chk):
                curves.append({"map_id": c["map_id"], "query_id": c["query_id"], "planner": c["planner"],
                               "planner_seed": c["planner_seed"], "t": t, "best_length": L,
                               "segment_checks": sc})
        else:
            res.append(r)
    return res, curves
