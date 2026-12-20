"""Iteration-capped replay of every informed RRT* run (full_map_informed_rrt_star) that also counts
OMPL-equivalent state checks (skyroute.planners._kernels.rrt_star_replay). Given the same seed and
iteration count the replay builds exactly the same tree as the timed run, which is checked against the
stored segment-check counts and lengths. Outputs per (query, seed, budget) the equivalent state checks
at the iteration the timed run had reached (the check-matched targets of ompl_planners are their median
over seeds), and per (query, seed) the best-so-far length against cumulative equivalent checks (the
curves behind the reverse match). Not time-sensitive: may run alongside other work."""
from __future__ import annotations

import os

os.environ.setdefault("NUMBA_NUM_THREADS", "1")

from concurrent.futures import ProcessPoolExecutor  # noqa: E402

import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

from ..config import REPO_ROOT, load_config  # noqa: E402
from .common import all_map_ids, get_map, get_queries, planner_rng_seed  # noqa: E402

NAME = "informed_rrt_star_replay"
DESCRIPTION = "Iteration-capped replay of informed RRT* counting OMPL-equivalent state checks"
SECTION = "ompl"
WHERE = "laptop"
KIND = "custom"
_CFG, _STORE, _OUT = None, None, None


def _init(cfg_path, store_path, out):
    global _CFG, _STORE, _OUT
    _CFG = load_config(cfg_path)
    _STORE = pd.read_csv(store_path, usecols=["map_id", "query_id", "planner_seed", "budget_s", "expansions",
                                              "segment_checks", "length", "success"], low_memory=False)
    _OUT = out


def replay(mb, q, cfgp, seed, ck_iters, res):
    from ..planners._kernels.rrt_star_replay import rrt_star_count_nb
    from ..planners.sampling import _rotation_to_world, sampling_bounds
    lo, hi = sampling_bounds(mb)
    s = np.asarray(q.start, dtype=np.float64)
    g = np.asarray(q.goal, dtype=np.float64)
    vol = float(np.prod(hi - lo))
    gamma = 2.0 * (1.0 + 1.0 / 3.0) ** (1.0 / 3.0) * (vol / (4.0 / 3.0 * np.pi)) ** (1.0 / 3.0)
    C = _rotation_to_world(s, g)
    boxes = np.ascontiguousarray(mb.boxes_inflated, dtype=np.float64)
    if len(boxes) == 0:
        boxes = np.full((1, 6), -1e9)
        boxes[0, 3:] = -1e9 + 1
    return rrt_star_count_nb(s, g, lo, hi, boxes, float(cfgp.rrt_range_m), 1e12, int(max(ck_iters)),
                             int(seed) % (2 ** 32), 0.05, gamma, C, 1e-9, 400_000,
                             np.array([1e12]), 1, True, 0.05, float(res),
                             np.array(sorted(ck_iters), dtype=np.int64))


def do_map(map_id):
    res = float(_CFG.section("ompl")["resolution_m"])
    _city, mb = get_map(map_id, _CFG)
    st = _STORE[_STORE.map_id == map_id]
    rows, curves = [], {}
    for q in get_queries(map_id, _CFG):
        for s_ in range(_CFG.planners.anytime_seeds):
            r = st[(st.query_id == q.query_id) & (st.planner_seed == s_)].sort_values("budget_s")
            its = r.expansions.astype(np.int64).values
            it, seg, eq, ci_eq, ci_seg, ci_len, cv_eq, cv_best, cv_it = replay(
                mb, q, _CFG.planners, planner_rng_seed(q.query_id, "informed_rrt_star", s_), its, res)
            key = "%s|%d" % (q.query_id, s_)
            curves[key + "|eq"] = cv_eq
            curves[key + "|best"] = cv_best
            curves[key + "|eqmax"] = np.array([eq], dtype=np.int64)
            order = np.argsort(its, kind="mergesort")
            for k, (_, row) in enumerate(r.iterrows()):
                j = int(np.where(order == k)[0][0])
                ok_len = (not row.success and not np.isfinite(ci_len[j])) or \
                         (row.success and abs(ci_len[j] - row.length) <= 1e-6 * max(1.0, row.length))
                rows.append({"map_id": map_id, "query_id": q.query_id, "planner_seed": s_,
                             "budget_s": row.budget_s, "iterations": int(row.expansions),
                             "segment_checks_stored": int(row.segment_checks),
                             "segment_checks_replay": int(ci_seg[j]), "eq_state_checks": int(ci_eq[j]),
                             "length_stored": row.length, "best_cost_replay": ci_len[j],
                             "replay_matches": bool(ok_len and int(ci_seg[j]) == int(row.segment_checks))})
    df = pd.DataFrame(rows)
    os.makedirs(_OUT, exist_ok=True)
    tmpz = os.path.join(_OUT, "curves_" + map_id + ".tmp.npz")
    np.savez_compressed(tmpz, **curves)
    os.replace(tmpz, os.path.join(_OUT, "curves_" + map_id + ".npz"))
    tmp = os.path.join(_OUT, map_id + ".csv.tmp")
    df.to_csv(tmp, index=False)
    os.replace(tmp, os.path.join(_OUT, map_id + ".csv"))
    return map_id, len(df), int(df.replay_matches.sum())


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None, store=None):
    """store: the informed RRT* data file (default results/data/full_map_informed_rrt_star.csv.gz)."""
    from ..utils.sharding import raw_dir, shard_maps
    cfg = load_config(cfg_path)
    store = store or os.path.join(REPO_ROOT, "results", "data", "full_map_informed_rrt_star.csv.gz")
    ids = shard_maps([m for m in all_map_ids(cfg) if not maps or m in set(maps)], shard, num_shards)
    out = raw_dir(NAME, shard, root)
    with ProcessPoolExecutor(workers, initializer=_init, initargs=(cfg_path, store, out)) as ex:
        for m, n, ok in ex.map(do_map, ids):
            print("  %s: %d rows, replay matches %d" % (m, n, ok), flush=True)
    return 0
