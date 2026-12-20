"""Runner for the OMPL 1.7.0 experiments (ompl_reference, ompl_planners, ompl_prm_amortised). Runs under
the separate Python 3.12 that has `ompl==1.7.0` (no 3.13 wheels; no Windows build).

Work units are (map, block of 10 queries) (ompl_prm_amortised: one unit per map with 6 roadmap jobs).
ompl_reference assigns units round-robin; the others balance units across shards by expected cost
(longest processing time first). Persistent worker processes take one item at a time and write that
item's rows (and paths) atomically as soon as it finishes, so a crash cannot lose finished items.
OMPL 1.7.0 can crash when a process exits (a known, harmless double free); the runner counts non-zero
worker exit codes, retries items without rows once with fresh workers, and writes explicit failure rows
for anything still missing (never dropped). At the end each unit's item files are combined into
<root>/raw/<experiment>/shard_K/<map>__b<block>.csv and a run_log.txt line records the counts.
"""
from __future__ import annotations

import os

os.environ.setdefault("NUMBA_NUM_THREADS", "1")

import glob  # noqa: E402
import importlib  # noqa: E402
import multiprocessing as mp  # noqa: E402
import time  # noqa: E402

import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

from ..config import load_config  # noqa: E402
from ..utils.sharding import output_root  # noqa: E402


def shard_units_lpt(units, weight, shard, num_shards):
    """Longest-processing-time-first assignment of units to shards (deterministic)."""
    load = [0.0] * num_shards
    assign = [[] for _ in range(num_shards)]
    for u in sorted(units, key=lambda u: (-weight(u), u)):
        k = min(range(num_shards), key=lambda i: (load[i], i))
        assign[k].append(u)
        load[k] += weight(u)
    return sorted(assign[shard])


def unit_dir(root, name, shard, unit):
    return os.path.join(root, "raw", name, "shard_%d" % shard, "items", "%s__b%d" % unit)


def _worker(module_name, cfg_path, jobs_q, root, shard, wid):
    os.environ["NUMBA_NUM_THREADS"] = "1"
    mod = importlib.import_module(module_name)
    cfg = load_config(cfg_path)
    from ..planners.ompl_adapter import seed_once
    seed_once(1000 * shard + wid + 1)
    cache = {}
    while True:
        item = jobs_q.get()
        if item is None:
            break
        unit, idx = item
        try:
            qid, rows, paths = mod.run_item(unit[0], idx, cfg, cache)
            err = ""
        except Exception as e:  # report, never drop
            qid, rows, paths, err = mod.item_name(unit, idx), [], {}, "%s: %s" % (type(e).__name__, e)
        d = unit_dir(root, mod.NAME, shard, unit)
        os.makedirs(d, exist_ok=True)
        if err:
            rows = [{"experiment": mod.NAME, "map_id": unit[0], "query_id": qid, "success": False,
                     "fail_reason": "exception: " + err}]
        if paths:
            tmp = os.path.join(d, qid + ".tmp.npz")
            np.savez_compressed(tmp, **paths)
            os.replace(tmp, os.path.join(d, qid + ".npz"))
        tmp = os.path.join(d, qid + ".csv.tmp")
        pd.DataFrame(rows).to_csv(tmp, index=False)
        os.replace(tmp, os.path.join(d, qid + ".csv"))
        print("  %s done (%d rows)%s" % (qid, len(rows), (" ERROR " + err) if err else ""), flush=True)


def _run_pool(module_name, cfg_path, items, root, shard, workers):
    ctx = mp.get_context("spawn")
    q = ctx.Queue()
    for it in items:
        q.put(it)
    for _ in range(workers):
        q.put(None)
    procs = [ctx.Process(target=_worker, args=(module_name, cfg_path, q, root, shard, w)) for w in range(workers)]
    for p in procs:
        p.start()
    for p in procs:
        p.join()
    return [p.exitcode for p in procs]


def run_ompl(module, cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None, queries=None):
    """module defines NAME, units(cfg, maps), shard_units(units, shard, num_shards), wanted(unit, queries),
    item_name(unit, idx) and run_item(map_id, idx, cfg, cache)."""
    cfg = load_config(cfg_path)
    root = root or output_root()
    units = module.shard_units(module.units(cfg, maps), shard, num_shards)

    def missing():
        out = []
        for u in units:
            d = unit_dir(root, module.NAME, shard, u)
            for i in module.wanted(u, queries):
                if not os.path.exists(os.path.join(d, module.item_name(u, i) + ".csv")):
                    out.append((u, i))
        return out

    t0 = time.time()
    todo = missing()
    print("%s shard %d/%d: %d units, %d items to run" % (module.NAME, shard, num_shards, len(units), len(todo)),
          flush=True)
    crashes = 0
    if todo:
        crashes += sum(1 for c in _run_pool(module.__name__, cfg_path, todo, root, shard, workers) if c != 0)
    retry = missing()
    if retry:
        print("retrying %d items without rows" % len(retry), flush=True)
        crashes += sum(1 for c in _run_pool(module.__name__, cfg_path, retry, root, shard,
                                            min(workers, len(retry))) if c != 0)
    still = missing()
    for u, i in still:   # explicit failure rows, never silently dropped
        d = unit_dir(root, module.NAME, shard, u)
        os.makedirs(d, exist_ok=True)
        qid = module.item_name(u, i)
        pd.DataFrame([{"experiment": module.NAME, "map_id": u[0], "query_id": qid, "success": False,
                       "fail_reason": "worker_crash_after_retry"}]).to_csv(os.path.join(d, qid + ".csv"), index=False)
    sd = os.path.join(root, "raw", module.NAME, "shard_%d" % shard)
    os.makedirs(sd, exist_ok=True)
    for u in units:
        files = sorted(glob.glob(os.path.join(unit_dir(root, module.NAME, shard, u), "*.csv")))
        if files:
            df = pd.concat([pd.read_csv(f) for f in files], ignore_index=True)
            out = os.path.join(sd, "%s__b%d.csv" % u)
            df.to_csv(out + ".tmp", index=False)
            os.replace(out + ".tmp", out)
    with open(os.path.join(sd, "run_log.txt"), "a", encoding="utf-8") as f:
        f.write("%s shard %d: %d items run, %d retried, %d failed after retry, %d worker processes exited with a "
                "non-zero code (crash at exit), %.0f s\n" % (module.NAME, shard, len(todo), len(retry), len(still),
                                                             crashes, time.time() - t0))
    print("finished: %d retried, %d failed after retry, %d non-zero worker exits, %.0f s" % (
        len(retry), len(still), crashes, time.time() - t0), flush=True)
    return 0
