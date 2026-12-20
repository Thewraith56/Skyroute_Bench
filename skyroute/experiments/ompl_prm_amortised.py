"""Amortised roadmaps with OMPL 1.7.0: per map and seed, one PRM* roadmap grown in stages (growth time
30 x budget, and roadmap state checks = the sum of the map's 30 check-matched targets), with all 30
queries answered from the roadmap at each stage (per-query cost = roadmap cost / 30 + query cost); and
LazyPRM* with its roadmap reused across the map's queries (OMPL has no growRoadmap for LazyPRM*)."""
from __future__ import annotations

import numpy as np

from .common import all_map_ids, base_row, fill_row, get_map, get_queries, with_shortcut
from .ompl_planners import targets_for

NAME = "ompl_prm_amortised"
DESCRIPTION = "OMPL 1.7 PRM* amortised roadmaps and LazyPRM* roadmap reuse, 3 seeds per map"
SECTION = "ompl"
WHERE = "linux"
KIND = "ompl"
PRM_JOBS = [(p, sd) for p in ("PRMstar", "LazyPRMstar") for sd in range(3)]   # per map


def units(cfg, maps=None):
    ids = all_map_ids(cfg)
    if maps:
        ids = [m for m in ids if m in set(maps)]
    return [(m, 0) for m in ids]


def shard_units(units_, shard, num_shards):
    from .ompl_runner import shard_units_lpt
    return shard_units_lpt(units_, lambda u: 6 * 260.0, shard, num_shards)


def wanted(unit, queries=None):
    return list(range(len(PRM_JOBS)))


def item_name(unit, idx):
    return "%s_job%02d" % (unit[0], idx)


def expected_keys(cfg):
    for m in all_map_ids(cfg):
        for qi in range(cfg.queries.per_map):
            qid = "%s_q%02d" % (m, qi)
            for s in range(3):
                for b in cfg.planners.anytime_budgets_s:
                    for md in ("time", "checks"):
                        yield (m, qid, "ompl17", "prmstar_amortised_ompl17", s, b, np.nan, md)
                    yield (m, qid, "ompl17", "lazyprmstar_amortised_ompl17", s, b, np.nan, "time")


def run_item(map_id, job, cfg, prob_cache):
    from ..planners.ompl_adapter import OmplProblem, lazyprm_reuse, prm_amortised
    budgets = tuple(cfg.planners.anytime_budgets_s)
    city, mb = get_map(map_id, cfg)
    qs = get_queries(map_id, cfg)
    if map_id not in prob_cache:
        prob_cache.clear()
        prob_cache[map_id] = OmplProblem(mb, cfg.world.clearance_m, check_end=True)
    prob = prob_cache[map_id]
    oname, seed = PRM_JOBS[job]
    pname = oname.lower() + "_amortised_ompl17"
    rows, paths = [], {}

    def keep(row, q, p, mode, b):
        row = fill_row(row, p, p is not None, "no_path_by_budget", mb, city)
        row, sm = with_shortcut(row, p, mb, city)
        rows.append(row)
        if p is not None:
            key = "%s|%s|%d|%s%g" % (q.query_id, pname, seed, mode, b)
            paths[key + "|raw"] = p
            if sm is not None:
                paths[key + "|sc"] = sm

    if oname == "LazyPRMstar":
        for b in budgets:
            for r in lazyprm_reuse(prob, qs, b, cfg.planners):
                q = r["query"]
                row = base_row(NAME, city, q)
                row.update(planner=pname, impl="ompl17", planner_seed=seed, budget_s=b, budget_mode="time",
                           check_target=np.nan, stage_reached=True, expansions=np.nan, cell_checks=0,
                           segment_checks=0, state_checks=r["state_checks"], motion_calls=r["motion_calls"],
                           wall_s=r["query_s"], query_s=r["query_s"], query_state_checks=r["state_checks"],
                           milestones=r["milestones"], ompl_resolution_m=prob.resolution_m())
                keep(row, q, r["path"], "time", b)
        return item_name((map_id, 0), job), rows, paths
    nq = len(qs)
    stages = [("time", nq * b) for b in budgets]
    stages += [("checks", sum(targets_for(q.query_id, budgets)[i] for q in qs)) for i in range(len(budgets))]
    recs = prm_amortised(prob, oname, qs, stages, cfg.planners, growth_cap_s=nq * max(budgets),
                         query_cap_s=float(cfg.section("ompl")["prm_query_cap_s"]))
    for r in recs:
        kind, lim = r["stage"]
        i = [st for st in stages if st[0] == kind].index(r["stage"])
        b = budgets[i]
        q = r["query"]
        mode = "time" if kind == "time" else "checks"
        row = base_row(NAME, city, q)
        row.update(planner=pname, impl="ompl17", planner_seed=seed, budget_s=b, budget_mode=mode,
                   check_target=lim / nq if kind == "checks" else np.nan, stage_reached=r["stage_reached"],
                   expansions=np.nan, cell_checks=0, segment_checks=0,
                   state_checks=r["roadmap_state_checks"] / nq + r["query_state_checks"],
                   motion_calls=r["roadmap_motion_calls"] / nq + r["query_motion_calls"],
                   wall_s=r["roadmap_s"] / nq + r["query_s"], query_s=r["query_s"],
                   query_state_checks=r["query_state_checks"], roadmap_s=r["roadmap_s"],
                   roadmap_state_checks=r["roadmap_state_checks"], milestones=r["milestones"],
                   ompl_resolution_m=prob.resolution_m())
        keep(row, q, r["path"], mode, b)
    return item_name((map_id, 0), job), rows, paths


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    import sys
    from .ompl_runner import run_ompl
    return run_ompl(sys.modules[__name__], cfg_path, shard, num_shards, workers, maps, root)
