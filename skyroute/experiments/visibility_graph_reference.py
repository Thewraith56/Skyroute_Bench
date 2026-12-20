"""Approximate 3D visibility graph of the inflated buildings (edge nodes every 2 m along every box edge,
lazy A* with ellipse pruning), the main candidate of the near-optimal reference: on all 54 maps with
edge-sliding refinement (each waypoint slides along its box edge, L-BFGS-B) and the exact shortcut pass;
plus an independent check at 0.5 m spacing on the seed-0 map of each city type (unrefined).

Node pruning uses an upper bound of 1.05 x the best-found length of the query (the reference_length_bestfound
column of the reference file); without a path inside that bound the query is retried with 1.5x, then
unbounded. Every returned path is validated on the exact geometry."""
from __future__ import annotations

import os

os.environ.setdefault("NUMBA_NUM_THREADS", "1")

import multiprocessing as mp  # noqa: E402
import time  # noqa: E402

import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

from ..config import load_config  # noqa: E402
from .common import all_map_ids, get_map, get_queries, seed0_map_ids  # noqa: E402

NAME = "visibility_graph_reference"
DESCRIPTION = "3D visibility graph: 2 m + refinement on all maps (reference), 0.5 m check on 18 maps"
SECTION = "reference"
WHERE = "laptop"
KIND = "custom"
_UB, _SPACING, _REFINE, _CFG_PATH = None, 2.0, False, None


def _init(ub, spacing, refine, cfg_path):
    global _UB, _SPACING, _REFINE, _CFG_PATH
    _UB, _SPACING, _REFINE, _CFG_PATH = ub, spacing, refine, cfg_path


def run_map(mid):
    from ..planners.shortcut import shortcut_smooth
    from ..reference.visgraph import edge_nodes, refine_on_edges, visgraph_shortest
    from ..world.metrics import path_length
    from ..world.validate import validate_path
    cfg = load_config(_CFG_PATH)
    city, mb = get_map(mid, cfg)
    t = time.perf_counter()
    cache = edge_nodes(mb.boxes_inflated, mb.floor_m, mb.ceiling_m, mb.size_xy, _SPACING, with_edges=True)
    t_nodes = time.perf_counter() - t
    rows, paths = [], {}
    B = mb.boxes_inflated

    def valid(p):
        return p is not None and validate_path(p, B, mb.floor_m, mb.ceiling_m, mb.size_xy)[0]

    for q in get_queries(mid, cfg):
        ub0 = _UB.get(q.query_id, np.inf)
        for factor in (1.05, 1.5, np.inf):
            t = time.perf_counter()
            L, path, info = visgraph_shortest(q.start, q.goal, B, mb.floor_m, mb.ceiling_m, mb.size_xy,
                                              ub0 * factor, _SPACING, nodes_cache=cache, return_edges=True)
            dt = time.perf_counter() - t
            if np.isfinite(L):
                break
        ok = valid(path)
        row = {"map_id": mid, "query_id": q.query_id, "stratum": q.stratum,
               "visgraph_length": path_length(path) if ok else np.nan, "valid": bool(ok),
               "bound_factor": factor, "graph_nodes_total": len(cache[0]),
               "nodes_after_pruning": info["nodes"], "expansions": info["expansions"],
               "segment_checks": info["segment_checks"], "wall_s": dt, "node_build_s": t_nodes,
               "best_found_length": ub0}
        if _REFINE and ok:
            t = time.perf_counter()
            ref = refine_on_edges(path, info["edge_a"], info["edge_b"], B)
            ref_ok = valid(ref)
            base = ref if ref_ok else path
            sm = shortcut_smooth(base, B)
            sm_ok = valid(sm)
            final = sm if sm_ok else base
            row.update({"refined_length": path_length(ref), "refined_valid": bool(ref_ok),
                        "refine_fallback": not ref_ok, "shortcut_valid": bool(sm_ok),
                        "candidate_length": path_length(final), "refine_s": time.perf_counter() - t})
            paths[q.query_id + "|visgraph|0|-"] = final
        rows.append(row)
    return rows, paths


def upper_bounds(path=None):
    """Best-found length per query (pruning bound), from the reference file."""
    from ..config import REPO_ROOT
    p = path or os.path.join(REPO_ROOT, "results", "data", "reference_lengths.csv.gz")
    r = pd.read_csv(p)
    return r.set_index("query_id").reference_length_bestfound.to_dict()


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None, mode="reference"):
    """mode = reference (2 m, all maps, refined) or check (0.5 m, seed-0 maps, unrefined)."""
    from ..utils.pathstore import save_paths
    from ..utils.sharding import raw_dir, shard_maps
    cfg = load_config(cfg_path)
    r = cfg.section("reference")
    if mode == "reference":
        ids, spacing, refine, tag = all_map_ids(cfg), float(r["visgraph_spacing_m"]), True, "reference"
    else:
        ids, spacing, refine, tag = seed0_map_ids(cfg), float(r["check_spacing_m"]), False, "check"
    if maps:
        ids = [m for m in ids if m in set(maps)]
    ids = shard_maps(ids, shard, num_shards)
    ub = upper_bounds()
    t0 = time.perf_counter()
    ctx = mp.get_context("spawn")
    rows, paths = [], {}
    with ctx.Pool(workers, initializer=_init, initargs=(ub, spacing, refine, cfg_path)) as pool:
        for rs, ps in pool.imap_unordered(run_map, ids):
            rows.extend(rs)
            paths.update(ps)
    out = raw_dir(NAME, shard, root)
    df = pd.DataFrame(rows).sort_values("query_id")
    df.to_csv(os.path.join(out, "visgraph_%s.csv" % tag), index=False)
    if paths:
        save_paths(os.path.join(out, "paths_%s.npz" % tag), paths)
    msg = "%s: %d queries, %d valid, median nodes after pruning %d, %.0f s" % (
        tag, len(df), int(df.valid.sum()), int(df.nodes_after_pruning.median()), time.perf_counter() - t0)
    if refine:
        msg += "; refinement fallbacks %d, shortcut invalid %d" % (int(df.refine_fallback.sum()),
                                                                 int((~df.shortcut_valid.astype(bool)).sum()))
    print(msg)
    return 0
