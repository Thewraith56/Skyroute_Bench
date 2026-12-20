"""Sharded, resumable runner for the standard experiments (one row set per (map, query)).

Shard K of N gets the experiment's maps ids[K::N] (sorted order). After each map finishes, its rows are
written atomically to <root>/raw/<experiment>/shard_<K>/<map_id>.csv (with improvement curves in
curves_<map_id>.csv and returned paths in paths/<map_id>.npz); maps whose CSV exists are skipped, so an
interrupted shard resumes where it stopped. Parallel over (map, query) pairs with spawn workers and
numba threading set to 1 per worker. A query that raises is reported as an explicit failure row, never
dropped.
"""
from __future__ import annotations

import os

os.environ.setdefault("NUMBA_NUM_THREADS", "1")  # must be set before numba is imported

import importlib  # noqa: E402
import multiprocessing as mp  # noqa: E402
import time  # noqa: E402
from collections import defaultdict  # noqa: E402

import pandas as pd  # noqa: E402

from ..config import load_config  # noqa: E402
from ..utils.sharding import atomic_write_csv, raw_dir, shard_maps  # noqa: E402
from .common import COLUMNS, split_paths, split_rows, warmup  # noqa: E402

_CFG = None
_MOD = None


def _init(cfg_path, module_name):
    global _CFG, _MOD
    os.environ["NUMBA_NUM_THREADS"] = "1"
    _CFG = load_config(cfg_path)
    _MOD = importlib.import_module(module_name)
    warmup(_CFG)  # JIT compile before any timed run


def _work(args):
    name, map_id, qidx = args
    t0 = time.perf_counter()
    try:
        rows = _MOD.run_query(map_id, qidx, _CFG)
        err = ""
    except Exception as e:  # never silently drop a run: report it as a failure row
        rows, err = [], "%s: %s" % (type(e).__name__, e)
    return name, map_id, qidx, rows, err, time.perf_counter() - t0


def run_standard(module, cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    """Run one shard of a standard experiment module (it defines NAME, maps(cfg), query_indices(cfg),
    run_query(map_id, qidx, cfg) and optionally EXTRA_COLUMNS)."""
    cfg = load_config(cfg_path)
    name = module.NAME
    ids = module.maps(cfg)
    if maps:
        ids = [m for m in ids if m in set(maps)]
    mine = shard_maps(ids, shard, num_shards)
    d = raw_dir(name, shard, root)
    todo = [m for m in mine if not os.path.exists(os.path.join(d, "%s.csv" % m))]
    print("%s shard %d/%d: %d maps assigned, %d already done, %d to run -> %s" % (
        name, shard, num_shards, len(mine), len(mine) - len(todo), len(todo), d), flush=True)
    if not todo:
        return 0
    cols = COLUMNS + list(getattr(module, "EXTRA_COLUMNS", ()))
    qids = module.query_indices(cfg)
    jobs = [(name, m, q) for m in todo for q in qids]
    pending = {m: len(qids) for m in todo}
    got, curves, paths = defaultdict(list), defaultdict(list), defaultdict(dict)
    t_start = time.perf_counter()
    ctx = mp.get_context("spawn")
    with ctx.Pool(workers, initializer=_init, initargs=(cfg_path, module.__name__)) as pool:
        for nm, m, q, rows, err, dt in pool.imap_unordered(_work, jobs, chunksize=1):
            if err:
                print("ERROR %s q%d: %s" % (m, q, err), flush=True)
                rows = [{"experiment": nm, "map_id": m, "query_id": "%s_q%02d" % (m, q),
                         "success": False, "fail_reason": "exception: " + err}]
            rows, pth = split_paths(rows)
            paths[m].update(pth)
            res, cur = split_rows(rows)
            got[m].extend(res)
            curves[m].extend(cur)
            pending[m] -= 1
            if pending[m] == 0:
                df = pd.DataFrame(got.pop(m)).reindex(columns=cols)
                df = df.sort_values(["query_id", "impl", "planner", "planner_seed", "budget_s"], na_position="first")
                if curves[m]:
                    atomic_write_csv(pd.DataFrame(curves.pop(m)), os.path.join(d, "curves_%s.csv" % m))
                if paths.get(m):
                    from ..utils.pathstore import save_paths
                    save_paths(os.path.join(d, "paths", "%s.npz" % m), paths.pop(m))
                atomic_write_csv(df, os.path.join(d, "%s.csv" % m))
                print("  done %s: %d rows (%d valid) at %.0f s" % (
                    m, len(df), int(df["success"].astype(bool).sum()), time.perf_counter() - t_start), flush=True)
    print("%s shard %d finished in %.1f s" % (name, shard, time.perf_counter() - t_start), flush=True)
    return 0
