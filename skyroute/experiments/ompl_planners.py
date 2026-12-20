"""OMPL 1.7.0 planners: RRT*, Informed RRT*, BIT*, ABIT*, AIT*, EIT*, RRT, PRM*, LazyPRM* (single query)
and FMT* (sample ladder), 3 seeds, every query. Every row is time-budgeted (budget_mode = time,
0.5 / 2 / 5 s); on q00-q09 of the seed-0 map of each city type it is also check-matched (budget_mode =
checks: stopped when the state checks reach our informed RRT*'s OMPL-equivalent count for that query
and budget, cap 60 s, see informed_rrt_star_replay). One collision unit for every planner: state-validity
calls at 0.19 m edge resolution (motion-validator calls as a secondary column). Runs under Python 3.12
+ OMPL 1.7.0 (Linux/WSL)."""
from __future__ import annotations

import os

import numpy as np
import pandas as pd

from ..config import REPO_ROOT
from .common import all_map_ids, base_row, fill_row, get_map, get_queries, with_shortcut

NAME = "ompl_planners"
DESCRIPTION = "OMPL 1.7: RRT*, Informed RRT*, BIT*, ABIT*, AIT*, EIT*, RRT, PRM*, LazyPRM*, FMT* (time + check-matched)"
SECTION = "ompl"
WHERE = "linux"
KIND = "ompl"
DUAL_PLANNERS = ("RRTstar", "InformedRRTstar", "BITstar", "ABITstar", "AITstar", "EITstar", "RRT")
SEPARATE_PLANNERS = ("PRMstar", "LazyPRMstar")       # no intermediate solutions: one run per budget / target
ALL_PLANNERS = tuple(p.lower() + "_ompl17" for p in DUAL_PLANNERS + SEPARATE_PLANNERS) + ("fmt_ompl17",)
TARGETS_FILE = os.path.join(REPO_ROOT, "skyroute", "data", "check_matched_targets.csv")
_TARGETS = None


def check_subset(cfg, map_id, qidx):
    return map_id.endswith("_s0") and qidx < int(cfg.section("ompl")["check_matched_queries_per_map"])


def targets_for(query_id, budgets):
    """Check-matched stopping counts: our informed RRT*'s OMPL-equivalent state checks at each budget
    (median over its 3 seeds)."""
    global _TARGETS
    if _TARGETS is None:
        t = pd.read_csv(TARGETS_FILE)
        _TARGETS = {(r.query_id, float(r.budget_s)): float(r.eq_state_checks_median) for r in t.itertuples()}
    return [_TARGETS[(query_id, float(b))] for b in budgets]


def units(cfg, maps=None):
    ids = all_map_ids(cfg)
    if maps:
        ids = [m for m in ids if m in set(maps)]
    return [(m, b) for m in ids for b in range(cfg.queries.per_map // 10)]


def unit_weight(unit):
    """Expected CPU-seconds of a unit (from the pilot), used only to balance shards."""
    return 10 * (1400.0 if (unit[0].endswith("_s0") and unit[1] == 0) else 200.0)


def shard_units(units_, shard, num_shards):
    from .ompl_runner import shard_units_lpt
    return shard_units_lpt(units_, unit_weight, shard, num_shards)


def wanted(unit, queries=None):
    return [qi for qi in range(unit[1] * 10, unit[1] * 10 + 10) if queries is None or qi in queries]


def item_name(unit, idx):
    return "%s_q%02d" % (unit[0], idx)


def expected_keys(cfg):
    for m in all_map_ids(cfg):
        for qi in range(cfg.queries.per_map):
            modes = ["time"] + (["checks"] if check_subset(cfg, m, qi) else [])
            for p in ALL_PLANNERS:
                for s in range(cfg.planners.anytime_seeds):
                    for b in cfg.planners.anytime_budgets_s:
                        for md in modes:
                            yield (m, "%s_q%02d" % (m, qi), "ompl17", p, s, b, np.nan, md)


def run_item(map_id, qidx, cfg, prob_cache):
    from ..planners.ompl_adapter import (OmplProblem, fmt_ladder, pick_ladder, solve_dual, solve_once,
                                         solve_until_checks)
    o = cfg.section("ompl")
    budgets = tuple(cfg.planners.anytime_budgets_s)
    seeds = cfg.planners.anytime_seeds
    city, mb = get_map(map_id, cfg)
    q = get_queries(map_id, cfg)[qidx]
    if map_id not in prob_cache:
        prob_cache.clear()
        prob_cache[map_id] = OmplProblem(mb, cfg.world.clearance_m, check_end=True)
    prob = prob_cache[map_id]
    rows, paths = [], {}
    subset = check_subset(cfg, map_id, qidx)
    tg = targets_for(q.query_id, budgets) if subset else []
    cap = float(o["check_matched_cap_s"]) if subset else max(budgets)

    def emit(pname, seed, mode, budget, target, path, t, sc, mc, extra_cols):
        row = base_row(NAME, city, q)
        row.update(planner=pname, impl="ompl17", planner_seed=seed, budget_s=budget, budget_mode=mode,
                   check_subset=subset, check_target=target,
                   target_share=(sc / target) if (mode == "checks" and target and np.isfinite(sc)) else np.nan,
                   expansions=np.nan, cell_checks=0, segment_checks=0, state_checks=sc, motion_calls=mc,
                   wall_s=t, ompl_resolution_m=prob.resolution_m(), **extra_cols)
        row = fill_row(row, path, path is not None, "no_path_by_budget", mb, city)
        row, sm = with_shortcut(row, path, mb, city)
        rows.append(row)
        if path is not None:
            key = "%s|%s|%d|%s%g" % (q.query_id, pname, seed, mode, budget)
            paths[key + "|raw"] = path
            if sm is not None:
                paths[key + "|sc"] = sm

    for oname in DUAL_PLANNERS:
        pname = oname.lower() + "_ompl17"
        for seed in range(seeds):
            out = solve_dual(prob, oname, q.start, q.goal, budgets, tg, cfg.planners, cap_s=cap)
            cs = out["cb_stats"]
            ex = {"time_to_first_s": out["curve"][0][0] if out["curve"] else np.nan,
                  "intermediate_callbacks": out["intermediate_callbacks"],
                  "cb_total": cs.get("total", 0), "cb_reoriented": cs.get("reoriented", 0),
                  "cb_completed": cs.get("completed", 0), "cb_rejected": cs.get("rejected", 0),
                  "cb_accepted": cs.get("accepted", 0), "cb_max_rel_diff": cs.get("max_rel_diff", np.nan)}
            for b, sn in zip(budgets, out["time"]):
                emit(pname, seed, "time", b, np.nan, sn["path"], sn["t"], sn["state_checks"], sn["motion_calls"],
                     dict(ex, snap_reached=sn["reached"]))
            for b, x, sn in zip(budgets, tg, out["checks"]):
                emit(pname, seed, "checks", b, x, sn["path"], sn["t"], sn["state_checks"], sn["motion_calls"],
                     dict(ex, snap_reached=sn["reached"]))
    for oname in SEPARATE_PLANNERS:
        pname = oname.lower() + "_ompl17"
        for seed in range(seeds):
            for b in budgets:
                r = solve_once(prob, oname, q.start, q.goal, b, cfg.planners)
                emit(pname, seed, "time", b, np.nan, r["path"], r["wall_s"], r["state_checks"], r["motion_calls"],
                     {"snap_reached": True})
            for b, x in zip(budgets, tg):
                r = solve_until_checks(prob, oname, q.start, q.goal, x, cfg.planners, cap_s=cap)
                emit(pname, seed, "checks", b, x, r["path"], r["wall_s"], r["state_checks"], r["motion_calls"],
                     {"snap_reached": r["reached"]})
    for seed in range(seeds):
        runs = fmt_ladder(prob, q.start, q.goal, max(budgets), max(tg) if tg else 0.0, cfg.planners, cap_s=cap,
                          ladder=tuple(int(x) for x in o["fmt_ladder"]))
        picks = [("time", b, np.nan, pick_ladder(runs, "wall_s", b)) for b in budgets]
        picks += [("checks", b, x, pick_ladder(runs, "state_checks", x)) for b, x in zip(budgets, tg)]
        for mode, b, x, r in picks:
            if r is None:
                emit("fmt_ompl17", seed, mode, b, x, None, np.nan, np.nan, np.nan,
                     {"fmt_samples": np.nan, "snap_reached": True})
            else:
                emit("fmt_ompl17", seed, mode, b, x, r["path"], r["wall_s"], r["state_checks"], r["motion_calls"],
                     {"fmt_samples": r["num_samples"], "snap_reached": True})
    return q.query_id, rows, paths


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    import sys
    from .ompl_runner import run_ompl
    return run_ompl(sys.modules[__name__], cfg_path, shard, num_shards, workers, maps, root)
