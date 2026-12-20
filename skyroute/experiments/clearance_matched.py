"""Clearance-matched comparison of our informed RRT* with Lazy Theta*, raw vs raw and shortcut vs
shortcut. RRT* is rerun with its boxes inflated more than 2 m, one inflation per budget, calibrated so
that its median minimum clearance matches the Lazy Theta* variant it is compared with:
* "raw":      raw informed RRT* vs plain Lazy Theta* (target 4.560 m)
* "shortcut": informed RRT* + exact shortcut (against the same enlarged boxes) vs Lazy Theta* +
              shortcut (target 4.381 m)
Maps: the seed-0 map of each of the 18 city types, all 30 queries, 3 seeds (540 queries).

Modes: `calibrate` (secant iterations on every third query, seed 0, until the median clearance is within
0.05 m of the target; writes calibration.json), and `run` (full runs with the calibrated inflations from
config.yaml, sharded by map). The analysis checks every full-run median clearance is within 0.1 m.
"""
from __future__ import annotations

import os

os.environ.setdefault("NUMBA_NUM_THREADS", "1")

import json  # noqa: E402
import multiprocessing as mp  # noqa: E402
import time  # noqa: E402

import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

from ..config import load_config  # noqa: E402
from .common import get_map, get_queries, planner_rng_seed, seed0_map_ids, warmup  # noqa: E402

NAME = "clearance_matched"
DESCRIPTION = "Informed RRT* rerun at clearance matched to Lazy Theta* (raw and shortcut), 18 maps"
SECTION = "clearance_matched"
WHERE = "linux"
KIND = "custom"
REFS = ("raw", "shortcut")
START = {"raw": (3.5, 4.0), "shortcut": (3.5, 4.2)}
CAL_TOL = 0.05
FINAL_TOL = 0.10
SEED_TAG = "informed_rrt_star_clear2"   # seed string of the published runs (kept for reproducibility)
_CFG = None


def _init(cfg_path=None):
    global _CFG
    _CFG = load_config(cfg_path)
    warmup(_CFG)


def expected_keys(cfg):
    for m in seed0_map_ids(cfg):
        for qi in range(cfg.queries.per_map):
            for ref in REFS:
                for b in cfg.planners.anytime_budgets_s:
                    for s in range(cfg.planners.anytime_seeds):
                        yield (m, "%s_q%02d" % (m, qi), ref, s, b)


def run_one(args):
    """One (map, query, seed, reference, budget, inflation) run. Returns (row, paths)."""
    from ..planners.sampling import plan_informed_rrt_star
    from ..planners.shortcut import shortcut_smooth
    from ..world.collision import point_free_boxes
    from ..world.maps import MapBundle, inflated_boxes
    from ..world.metrics import path_metrics
    from ..world.validate import validate_path
    mid, qidx, seed, ref, budget, infl = args
    cfg = _CFG
    city, mb = get_map(mid, cfg)
    q = get_queries(mid, cfg)[qidx]
    big = inflated_boxes(city, infl)
    row = {"map_id": mid, "query_id": q.query_id, "stratum": q.stratum, "seed": seed, "reference": ref,
           "budget_s": budget, "inflation_m": infl, "cv": city.cv, "density": city.density, "mean_h": city.mean_h}
    if not (point_free_boxes(q.start, big) and point_free_boxes(q.goal, big)):
        row.update(success=False, fail_reason="endpoint_inside_enlarged_boxes")
        return row, {}
    mb2 = MapBundle(city=city, boxes_inflated=big, voxel_m=mb.voxel_m, grid=mb.grid, hmap=mb.hmap,
                    floor_m=mb.floor_m, ceiling_m=mb.ceiling_m, size_xy=mb.size_xy)
    r = plan_informed_rrt_star(mb2, q.start, q.goal, cfg.planners, seed=planner_rng_seed(q.query_id, SEED_TAG, seed),
                               budget_s=budget, checkpoints=[budget])
    p = r.snapshots[-1]["path"]
    ok = p is not None and validate_path(p, big, mb.floor_m, mb.ceiling_m, mb.size_xy)[0]
    row.update(success=bool(ok), fail_reason="" if ok else "no_path_by_budget",
               segment_checks=r.snapshots[-1]["segment_checks"], expansions=r.snapshots[-1]["expansions"])
    paths = {}
    if ok:
        row.update({"raw_" + k: v for k, v in path_metrics(p, city.boxes).items()})
        sm = shortcut_smooth(p, big)            # shortcut against the same enlarged boxes
        sok = validate_path(sm, big, mb.floor_m, mb.ceiling_m, mb.size_xy)[0]
        row["sc_valid"] = bool(sok)
        if sok:
            row.update({"sc_" + k: v for k, v in path_metrics(sm, city.boxes).items()})
            paths["%s|%s|%d|%g|sc" % (q.query_id, ref, seed, budget)] = sm
        paths["%s|%s|%d|%g|raw" % (q.query_id, ref, seed, budget)] = p
    return row, paths


def _clear_col(ref):
    return "raw_min_clearance" if ref == "raw" else "sc_min_clearance"


def _evaluate(pool, jobs, ref):
    out = list(pool.imap_unordered(run_one, jobs, chunksize=1))
    df = pd.DataFrame([r for r, _ in out])
    col = _clear_col(ref)
    ok = df[df.success & df[col].notna()] if col in df else df.iloc[0:0]
    return df, (float(ok[col].median()) if len(ok) else np.nan)


def calibrate(cfg_path=None, workers=4, root=None):
    from ..utils.sharding import raw_dir
    cfg = load_config(cfg_path)
    tg = {k: float(v) for k, v in cfg.section("clearance_matched")["targets_m"].items()}
    ids = seed0_map_ids(cfg)
    res = {"targets": tg, "inflation": {}, "log": []}
    ctx = mp.get_context("spawn")
    with ctx.Pool(workers, initializer=_init, initargs=(cfg_path,)) as pool:
        for ref in REFS:
            for b in cfg.planners.anytime_budgets_s:
                def jobs(c):
                    return [(m, q, 0, ref, b, c) for m in ids for q in range(0, cfg.queries.per_map, 3)]
                pts = []
                for c in START[ref]:
                    _, y = _evaluate(pool, jobs(c), ref)
                    pts.append((c, y))
                    res["log"].append([ref, b, c, y])
                    print("  [%s %.1fs] inflation %.3f -> %.3f m (target %.3f)" % (ref, b, c, y, tg[ref]), flush=True)
                for _ in range(6):
                    (c0, y0), (c1, y1) = pts[-2], pts[-1]
                    if abs(y1 - tg[ref]) <= CAL_TOL:
                        break
                    c = c1 + (tg[ref] - y1) * ((c1 - c0) / (y1 - y0) if abs(y1 - y0) > 1e-6 else 1.0)
                    _, y = _evaluate(pool, jobs(c), ref)
                    pts.append((c, y))
                    res["log"].append([ref, b, c, y])
                c_best, _ = min(pts, key=lambda p: abs(p[1] - tg[ref]))
                res["inflation"]["%s|%g" % (ref, b)] = c_best
    out = raw_dir(NAME, 0, root)
    with open(os.path.join(out, "calibration.json"), "w") as f:
        json.dump(res, f, indent=1)
    print("CALIBRATION (copy into config.yaml clearance_matched.inflations_m):", json.dumps(res["inflation"]))
    return 0


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    """Full runs with the inflations in config.yaml (clearance_matched.inflations_m)."""
    from ..utils.sharding import raw_dir, shard_maps
    cfg = load_config(cfg_path)
    infl = cfg.section("clearance_matched")["inflations_m"]
    ids = shard_maps([m for m in seed0_map_ids(cfg) if not maps or m in set(maps)], shard, num_shards)
    out = raw_dir(NAME, shard, root)
    ctx = mp.get_context("spawn")
    t0 = time.time()
    with ctx.Pool(workers, initializer=_init, initargs=(cfg_path,)) as pool:
        for mid in ids:
            fp = os.path.join(out, "%s.csv" % mid)
            if os.path.exists(fp):
                continue
            jobs = [(mid, q, s, ref, b, float(infl[ref]["%s" % b])) for ref in REFS
                    for b in cfg.planners.anytime_budgets_s for q in range(cfg.queries.per_map)
                    for s in range(cfg.planners.anytime_seeds)]
            res = list(pool.imap_unordered(run_one, jobs, chunksize=1))
            df = pd.DataFrame([r for r, _ in res])
            paths = {k: v for _, p in res for k, v in p.items()}
            np.savez_compressed(os.path.join(out, "%s_paths.tmp.npz" % mid), **paths)
            os.replace(os.path.join(out, "%s_paths.tmp.npz" % mid), os.path.join(out, "%s_paths.npz" % mid))
            df.to_csv(fp + ".tmp", index=False)
            os.replace(fp + ".tmp", fp)
            print("  done %s (%d rows) at %.0f s" % (mid, len(df), time.time() - t0), flush=True)
    return 0
