"""Reproduction check: rerun experiments with the current code and compare with results/data.

    python scripts/reproduce_check.py deterministic [--maps EASY HARD] [--workers 4]
    python scripts/reproduce_check.py timed [--map ID]           (informed RRT*, RRT-Connect replanning, clearance-matched)
    python scripts/reproduce_check.py ompl [--map ID]            (Linux/WSL with OMPL 1.7; Python 3.12)
    python scripts/reproduce_check.py gcs [--map ID]             (Linux/WSL with Drake)

Deterministic planners must match the stored lengths to 1e-9 and expansions exactly; the informed RRT*
replay must match exactly; time-budgeted, OMPL and GCS runs must be valid and lie within the stored
distribution (reported, not an exact match). Writes results/checks/reproduction_<mode>.csv.
"""
from __future__ import annotations

import os

os.environ.setdefault("NUMBA_NUM_THREADS", "1")

import argparse  # noqa: E402
import multiprocessing as mp  # noqa: E402
import sys  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

from skyroute.config import REPO_ROOT, load_config  # noqa: E402

DATA = os.path.join(REPO_ROOT, "results", "data")
OUT = os.path.join(REPO_ROOT, "results", "checks")
os.makedirs(OUT, exist_ok=True)
_CFG = None


def stored(name):
    return pd.read_csv(os.path.join(DATA, name + ".csv.gz"), low_memory=False)


def _init(uncapped=False):
    """uncapped: lift only the 10 s wall-clock cap (the 2-million-expansion cap stays). A run that
    finished inside 10 s in the published data is unaffected; a slower machine then reproduces it."""
    global _CFG
    import dataclasses
    from skyroute.experiments.common import warmup
    _CFG = load_config()
    if uncapped:
        _CFG = dataclasses.replace(_CFG, planners=dataclasses.replace(_CFG.planners, cap_seconds=1e9))
    warmup(_CFG)


def _work(args):
    import importlib
    modname, map_id, qidx, skip = args
    mod = importlib.import_module("skyroute.experiments." + modname)
    if modname == "map_free_agents" and skip:
        orig = mod._jobs
        if skip == "only_rrtc":
            mod._jobs = lambda cfg: [j for j in orig(cfg) if j[1] == "rrt_connect_replan"]
        else:
            mod._jobs = lambda cfg: [j for j in orig(cfg) if j[1] != "rrt_connect_replan"]
        rows = mod.run_query(map_id, qidx, _CFG)
        mod._jobs = orig
    else:
        rows = mod.run_query(map_id, qidx, _CFG)
    return [r for r in rows if "__path__" not in r and "__curve__" not in r]


def rerun(modname, maps, workers, skip=False, qids=None, uncapped=False):
    cfg = load_config()
    qids = qids if qids is not None else range(cfg.queries.per_map)
    jobs = [(modname, m, q, skip) for m in maps for q in qids]
    with mp.get_context("spawn").Pool(workers, initializer=_init, initargs=(uncapped,)) as pool:
        out = [r for rows in pool.imap_unordered(_work, jobs) for r in rows]
    return pd.DataFrame(out)


KEYS = ["query_id", "planner", "planner_seed", "sensor_range", "budget_s"]


def exact_compare(name, new, old, maps):
    old = old[old.map_id.isin(maps)]
    keys = [k for k in KEYS if k in new.columns and k in old.columns]
    for d in (new, old):
        for k in ("sensor_range", "budget_s", "planner_seed"):
            if k in d:
                d[k] = d[k].astype(float).fillna(-1)
    j = new.merge(old, on=keys, suffixes=("_new", "_old"))
    j = j[j.planner.isin(new.planner.unique())]
    rows = []
    for p, g in j.groupby("planner"):
        same_ok = (g.success_new.astype(bool) == g.success_old.astype(bool)).mean()
        L = np.isclose(g.length_new, g.length_old, rtol=0, atol=1e-9) | (g.length_new.isna() & g.length_old.isna())
        E = (g.expansions_new == g.expansions_old) | (g.expansions_new.isna() & g.expansions_old.isna())
        rows.append({"experiment": name, "planner": p, "runs_compared": len(g), "success_identical": same_ok,
                     "length_identical_1e-9": L.mean(), "expansions_identical": E.mean(),
                     "result": "IDENTICAL" if (same_ok == 1 and L.all() and E.all()) else "DIFFERENT"})
    return rows


def mode_deterministic(args):
    maps = args.maps
    rows = []
    for name, skip in (("full_map_grid", False), ("full_map_field_dstar", False), ("full_map_rrt_connect", False),
                       ("map_free_agents", True), ("map_free_dstar_check", False), ("grid_resolution", False)):
        mp_ = maps
        qids = None
        if name == "grid_resolution":
            mp_ = ["d0.4_h30_cv0.0_s0"]
        if name == "map_free_dstar_check":
            from skyroute.experiments.map_free_dstar_check import check_items
            items = check_items(load_config())
            mp_, qids = sorted({m for m, _ in items}), sorted({q for _, q in items})
        print("rerunning", name, mp_, flush=True)
        new = rerun(name, mp_, args.workers, skip=skip, qids=qids)
        rows += exact_compare(name, new, stored(name), mp_)
    # Field D* is deterministic but its 10 s wall-clock cap depends on machine speed: rerun without it
    print("rerunning full_map_field_dstar without the wall-clock cap", flush=True)
    new = rerun("full_map_field_dstar", maps, args.workers, uncapped=True)
    old = stored("full_map_field_dstar")
    old = old[old.map_id.isin(maps) & old.success.astype(bool)]
    for r in exact_compare("full_map_field_dstar (no wall-clock cap)", new, old, maps):
        rows.append(r)
    rows += replay_check(maps, args.workers)
    rows += visgraph_check(maps, args.workers)
    t = pd.DataFrame(rows)
    t.to_csv(os.path.join(OUT, "reproduction_deterministic.csv"), index=False)
    print(t.to_string(index=False))


def replay_check(maps, workers):
    from skyroute.experiments import informed_rrt_star_replay as rp
    from concurrent.futures import ProcessPoolExecutor
    import tempfile
    tmp = tempfile.mkdtemp()
    with ProcessPoolExecutor(workers, initializer=rp._init,
                             initargs=(None, os.path.join(DATA, "full_map_informed_rrt_star.csv.gz"), tmp)) as ex:
        list(ex.map(rp.do_map, maps))
    new = pd.concat([pd.read_csv(os.path.join(tmp, m + ".csv")) for m in maps])
    old = stored("informed_rrt_star_replay")
    old = old[old.map_id.isin(maps)]
    j = new.merge(old, on=["query_id", "planner_seed", "budget_s"], suffixes=("_new", "_old"))
    eq = (j.eq_state_checks_new == j.eq_state_checks_old) & (j.segment_checks_replay_new == j.segment_checks_replay_old)
    cost = np.isclose(j.best_cost_replay_new, j.best_cost_replay_old, rtol=0, atol=1e-9) | \
        (j.best_cost_replay_new.isna() & j.best_cost_replay_old.isna())
    ok = (eq & cost).all() and new.replay_matches.all()
    return [{"experiment": "informed_rrt_star_replay", "planner": "informed_rrt_star (iteration-capped replay)",
             "runs_compared": len(j), "success_identical": float(new.replay_matches.mean()),
             "length_identical_1e-9": float(cost.mean()), "expansions_identical": float(eq.mean()),
             "result": "IDENTICAL" if ok else "DIFFERENT"}]


def visgraph_check(maps, workers):
    from skyroute.experiments import visibility_graph_reference as vg
    ub = vg.upper_bounds(os.path.join(DATA, "reference_lengths.csv.gz"))
    with mp.get_context("spawn").Pool(workers, initializer=vg._init, initargs=(ub, 2.0, True, None)) as pool:
        rows = [r for rs, _ in pool.imap_unordered(vg.run_map, maps) for r in rs]
    new = pd.DataFrame(rows)
    old = stored("visibility_graph_reference")
    j = new.merge(old[old.map_id.isin(maps)], on="query_id", suffixes=("_new", "_old"))
    L = np.isclose(j.candidate_length_new, j.candidate_length_old, rtol=0, atol=1e-9)
    V = np.isclose(j.visgraph_length_new, j.visgraph_length_old, rtol=0, atol=1e-9)
    E = j.expansions_new == j.expansions_old
    return [{"experiment": "visibility_graph_reference", "planner": "visibility graph 2 m + refinement",
             "runs_compared": len(j), "success_identical": float((j.valid_new == j.valid_old).mean()),
             "length_identical_1e-9": float((L & V).mean()), "expansions_identical": float(E.mean()),
             "result": "IDENTICAL" if (L & V & E).all() else "DIFFERENT"}]


def distribution_rows(name, new, old, label, keycols=("query_id",)):
    """New per-query median length vs the stored per-query median and seed range."""
    o = old[old.success.astype(bool)].groupby(list(keycols)).length.agg(["median", "min", "max"])
    n = new[new.success.astype(bool)].groupby(list(keycols)).length.median().rename("new")
    j = o.join(n, how="inner")
    within = ((j.new >= j["min"] * 0.98) & (j.new <= j["max"] * 1.02)).mean()
    return {"experiment": name, "planner": label, "queries": len(j),
            "new_valid": float(new.success.astype(bool).mean()),
            "new_invalid_paths_returned": int(new.get("fail_reason", pd.Series(dtype=str)).astype(str)
                                              .str.contains("invalid").sum()), "stored_valid": float(old.success.astype(bool).mean()),
            "median_new_over_stored": float((j.new / j["median"]).median()),
            "share_within_stored_seed_range_pm2pct": float(within)}


def mode_timed(args):
    m = args.map
    rows = []
    new = rerun("full_map_informed_rrt_star", [m], args.workers)
    old = stored("full_map_informed_rrt_star")
    old = old[old.map_id == m]
    for b in (0.5, 2.0, 5.0):
        rows.append(distribution_rows("full_map_informed_rrt_star", new[new.budget_s == b], old[old.budget_s == b],
                                      "informed_rrt_star %g s" % b))
    new = rerun("map_free_agents", [m], args.workers, skip="only_rrtc")
    old = stored("map_free_agents")
    old = old[(old.map_id == m) & (old.planner == "rrt_connect_replan")]
    for R in (20.0, 40.0, 80.0):
        rows.append(distribution_rows("map_free_agents", new[new.sensor_range == R], old[old.sensor_range == R],
                                      "rrt_connect_replan %g m" % R))
    rows += clearance_rows(m, args.workers)
    t = pd.DataFrame(rows)
    t.to_csv(os.path.join(OUT, "reproduction_timed.csv"), index=False)
    print(t.to_string(index=False))


def clearance_rows(m, workers):
    from skyroute.experiments import clearance_matched as cm
    from skyroute.experiments.common import seed0_map_ids
    cfg = load_config()
    mid = m if m in seed0_map_ids(cfg) else seed0_map_ids(cfg)[5]
    infl = cfg.section("clearance_matched")["inflations_m"]
    jobs = [(mid, q, s_, ref, b, float(infl[ref]["%s" % b])) for ref in cm.REFS for b in cfg.planners.anytime_budgets_s
            for q in range(cfg.queries.per_map) for s_ in range(cfg.planners.anytime_seeds)]
    with mp.get_context("spawn").Pool(workers, initializer=cm._init) as pool:
        new = pd.DataFrame([r for r, _ in pool.imap_unordered(cm.run_one, jobs)])
    old = stored("clearance_matched")
    old = old[old.map_id == mid]
    rows = []
    for (ref, b), g in new.groupby(["reference", "budget_s"]):
        col = "raw_length" if ref == "raw" else "sc_length"
        o = old[(old.reference == ref) & (old.budget_s == b)]
        rows.append(distribution_rows("clearance_matched", g.assign(length=g[col]), o.assign(length=o[col]),
                                      "%s %g s (%s)" % (ref, b, mid)))
    return rows


def _ompl_rows(module, m, workers, root):
    import glob
    from skyroute.experiments.ompl_runner import run_ompl
    run_ompl(module, maps=[m], root=root, workers=workers)
    files = glob.glob(os.path.join(root, "raw", module.NAME, "shard_0", "items", "*", "*.csv"))
    return pd.concat([pd.read_csv(f) for f in files], ignore_index=True)


def mode_ompl(args):
    """OMPL 1.7 on one map (not a seed-0 map, so only time-budgeted rows): ompl_reference, ompl_planners,
    ompl_prm_amortised, run through the same persistent-worker runner as the published runs."""
    import tempfile
    from skyroute.experiments import ompl_planners, ompl_prm_amortised, ompl_reference
    m = args.map
    root = tempfile.mkdtemp()
    rows = []
    for mod in (ompl_reference, ompl_planners, ompl_prm_amortised):
        print("rerunning", mod.NAME, m, flush=True)
        new = _ompl_rows(mod, m, args.workers, root)
        old = stored(mod.NAME)
        old = old[old.map_id == m]
        keys = ["planner", "budget_s"] + (["budget_mode"] if "budget_mode" in new else [])
        for k, g in new.groupby(keys):
            sel = np.ones(len(old), bool)
            for c, v in zip(keys, k):
                sel &= (old[c] == v).values
            rows.append(distribution_rows(mod.NAME, g, old[sel], " ".join(str(x) for x in k)))
    t = pd.DataFrame(rows)
    t.to_csv(os.path.join(OUT, "reproduction_ompl.csv"), index=False)
    print(t.to_string(index=False))


def mode_gcs(args):
    from skyroute.experiments import gcs
    import tempfile
    tmp = tempfile.mkdtemp()
    print("rerunning gcs", args.map, flush=True)
    gcs.do_map((args.map, None, tmp, "local"))
    new = pd.read_csv(os.path.join(tmp, args.map + ".csv"))
    old = stored("gcs")
    old = old[old.map_id == args.map]
    t = pd.DataFrame([distribution_rows("gcs", new, old, "gcs"),
                      distribution_rows("gcs", new.assign(length=new.sc_length), old.assign(length=old.sc_length),
                                        "gcs + shortcut")])
    t.to_csv(os.path.join(OUT, "reproduction_gcs.csv"), index=False)
    print(t.to_string(index=False))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("deterministic", "timed", "ompl", "gcs"))
    ap.add_argument("--maps", nargs=2, default=["d0.2_h30_cv0.0_s0", "d0.6_h60_cv1.0_s0"])
    ap.add_argument("--map", default="d0.4_h30_cv0.5_s1")
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()
    {"deterministic": mode_deterministic, "timed": mode_timed, "ompl": mode_ompl, "gcs": mode_gcs}[args.mode](args)


if __name__ == "__main__":
    main()
