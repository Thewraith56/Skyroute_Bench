"""Reference candidates from OMPL 1.7.0: EIT* and BIT* for 60 s (seed 0) on every query; on a fixed,
hash-selected ~10% of queries two extra EIT* seeds for the seed check. Raw and exact-shortcut lengths.
Runs under Python 3.12 + OMPL 1.7.0 (Linux/WSL)."""
from __future__ import annotations

import hashlib

import numpy as np

from .common import all_map_ids, base_row, fill_row, get_map, get_queries, with_shortcut

NAME = "ompl_reference"
DESCRIPTION = "OMPL 1.7 EIT* and BIT* for 60 s (reference candidates and seed check)"
SECTION = "ompl"
WHERE = "linux"
KIND = "ompl"


def seed_check_selected(query_id: str, mod: int = 10) -> bool:
    return int(hashlib.sha256(query_id.encode()).hexdigest(), 16) % mod == 0


def units(cfg, maps=None):
    ids = all_map_ids(cfg)
    if maps:
        ids = [m for m in ids if m in set(maps)]
    return [(m, b) for m in ids for b in range(cfg.queries.per_map // 10)]


def shard_units(units_, shard, num_shards):
    return units_[shard::num_shards]


def wanted(unit, queries=None):
    return [qi for qi in range(unit[1] * 10, unit[1] * 10 + 10) if queries is None or qi in queries]


def item_name(unit, idx):
    return "%s_q%02d" % (unit[0], idx)


def expected_keys(cfg):
    o = cfg.section("ompl")
    for m in all_map_ids(cfg):
        for qi in range(cfg.queries.per_map):
            qid = "%s_q%02d" % (m, qi)
            for p in ("eitstar_ref", "bitstar_ref"):
                yield (m, qid, "ompl17", p, 0, float(o["reference_budget_s"]), np.nan, "")
            if seed_check_selected(qid, int(o["reference_seed_check_mod"])):
                for s in (1, 2):
                    yield (m, qid, "ompl17", "eitstar_ref", s, float(o["reference_budget_s"]), np.nan, "")


def run_item(map_id, qidx, cfg, prob_cache):
    from ..planners.ompl_adapter import OmplProblem, solve
    o = cfg.section("ompl")
    budget = float(o["reference_budget_s"])
    city, mb = get_map(map_id, cfg)
    q = get_queries(map_id, cfg)[qidx]
    if map_id not in prob_cache:
        prob_cache.clear()
        prob_cache[map_id] = OmplProblem(mb, cfg.world.clearance_m, check_end=False)
    prob = prob_cache[map_id]
    rows, paths = [], {}
    jobs = [("EITstar", "eitstar_ref", 0), ("BITstar", "bitstar_ref", 0)]
    if seed_check_selected(q.query_id, int(o["reference_seed_check_mod"])):
        jobs += [("EITstar", "eitstar_ref", 1), ("EITstar", "eitstar_ref", 2)]
    for oname, pname, seed in jobs:
        out = solve(prob, oname, q.start, q.goal, budget, [budget], cfg.planners)
        snap = out["snapshots"][-1]
        row = base_row(NAME, city, q)
        row.update(planner=pname, impl="ompl17", planner_seed=seed, budget_s=budget, expansions=np.nan,
                   cell_checks=0, segment_checks=0, state_checks=snap["state_checks"],
                   motion_calls=snap["motion_calls"], wall_s=out["wall_s"],
                   time_to_first_s=out["curve"][0][0] if out["curve"] else np.nan,
                   ompl_resolution_m=out["resolution_m"])
        p = snap["path"]
        row = fill_row(row, p, p is not None, "no_path_by_budget", mb, city)
        row, sm = with_shortcut(row, p, mb, city)
        rows.append(row)
        if p is not None:
            paths["%s|%s|%d|raw" % (q.query_id, pname, seed)] = p
        if sm is not None:
            paths["%s|%s|%d|sc" % (q.query_id, pname, seed)] = sm
    return q.query_id, rows, paths


def run(cfg_path=None, shard=0, num_shards=1, workers=4, maps=None, root=None):
    import sys
    from .ompl_runner import run_ompl
    return run_ompl(sys.modules[__name__], cfg_path, shard, num_shards, workers, maps, root)
