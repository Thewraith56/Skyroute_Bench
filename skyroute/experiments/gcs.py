"""GCS (Drake, Clarabel, greedy box decomposition) on every query, raw path plus the exact shortcut pass.
The box decomposition is built once per map and reused by its 30 queries. Runs under Linux / WSL or on
WSL (Drake has no Windows build); about 1-1.4 GB of memory per worker."""
from __future__ import annotations

import os

os.environ.setdefault("NUMBA_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")

import time  # noqa: E402
from concurrent.futures import ProcessPoolExecutor  # noqa: E402

import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

from ..config import load_config  # noqa: E402
from .common import all_map_ids, base_row, fill_row, get_map, get_queries, with_shortcut  # noqa: E402

NAME = "gcs"
DESCRIPTION = "GCS (Drake, Clarabel, greedy box decomposition), raw + shortcut"
SECTION = "gcs"
WHERE = "wsl"
KIND = "gcs"
LABEL = "GCS (Drake, Clarabel, greedy box decomposition)"


def expected_keys(cfg):
    for m in all_map_ids(cfg):
        for qi in range(cfg.queries.per_map):
            yield (m, "%s_q%02d" % (m, qi), "drake", "gcs", 0, np.nan, np.nan, "")


def do_map(args):
    map_id, cfg_path, out_dir, machine = args
    from ..planners.gcs import decompose, plan_gcs
    cfg = load_config(cfg_path)
    g = cfg.section("gcs")
    city, mb = get_map(map_id, cfg)
    t = time.perf_counter()
    dec = decompose(mb, int(g["max_box_xy_cells"]))
    t_dec = time.perf_counter() - t
    rows, paths = [], {}
    max_paths, max_trials = int(g["max_rounded_paths"]), int(g["max_rounding_trials"])
    for q in get_queries(map_id, cfg):
        try:
            r = plan_gcs(mb, q.start, q.goal, cfg.planners, decomp=dec, max_rounded_paths=max_paths,
                         max_rounding_trials=max_trials, solver=str(g["solver"]))
            ok, reason, path, wall, extra = r.success, r.fail_reason, r.path_world, r.wall_s, r.extra or {}
        except Exception as e:  # report, never drop
            ok, reason, path, wall, extra = False, "exception: %s: %s" % (type(e).__name__, e), None, np.nan, {}
        row = base_row(NAME, city, q)
        row.update(planner="gcs", planner_label=LABEL, impl="drake", planner_seed=0, expansions=np.nan,
                   cell_checks=0, segment_checks=0, wall_s=wall, time_to_first_s=wall,
                   gcs_boxes=len(dec[0]), gcs_box_edges=len(dec[2]), gcs_max_box_xy_m=int(g["max_box_xy_cells"]) * mb.voxel_m,
                   gcs_decompose_s=t_dec, gcs_build_s=extra.get("build_s", np.nan),
                   gcs_max_rounded_paths=max_paths, gcs_max_rounding_trials=max_trials,
                   gcs_cost=extra.get("cost", np.nan), gcs_solver="Clarabel", machine=machine)
        row = fill_row(row, path, ok, reason, mb, city)
        row, sm = with_shortcut(row, path, mb, city)
        rows.append(row)
        if path is not None:
            paths["%s|gcs|0|raw" % q.query_id] = np.asarray(path)
            if sm is not None:
                paths["%s|gcs|0|sc" % q.query_id] = np.asarray(sm)
    os.makedirs(out_dir, exist_ok=True)
    if paths:
        tmp = os.path.join(out_dir, map_id + "_paths.tmp.npz")
        np.savez_compressed(tmp, **paths)
        os.replace(tmp, os.path.join(out_dir, map_id + "_paths.npz"))
    tmp = os.path.join(out_dir, map_id + ".csv.tmp")
    d = pd.DataFrame(rows)
    d.to_csv(tmp, index=False)
    os.replace(tmp, os.path.join(out_dir, map_id + ".csv"))
    return map_id, len(d), int(d.success.sum()), float(d.wall_s.median())


def run(cfg_path=None, shard=0, num_shards=1, workers=2, maps=None, root=None):
    """One worker per map at a time; finished maps are skipped on restart. Keep workers <= 2 when WSL has
    about 4 GB of memory (4 workers ran it out of memory)."""
    from ..utils.sharding import raw_dir, shard_maps
    cfg = load_config(cfg_path)
    ids = shard_maps(maps or all_map_ids(cfg), shard, num_shards)
    out = raw_dir(NAME, shard, root)
    machine = os.environ.get("SKYROUTE_MACHINE", "local")
    todo = [m for m in ids if not os.path.exists(os.path.join(out, m + ".csv"))]
    print("gcs shard %d/%d: %d maps, %d to run" % (shard, num_shards, len(ids), len(todo)), flush=True)
    t0 = time.time()
    with ProcessPoolExecutor(workers) as ex:
        for m, n, ok, med in ex.map(do_map, [(m, cfg_path, out, machine) for m in todo]):
            print("  %s: %d rows, %d valid, median solve %.1f s (%.0f s elapsed)" % (m, n, ok, med, time.time() - t0),
                  flush=True)
    print("finished in %.0f s" % (time.time() - t0), flush=True)
    return 0
