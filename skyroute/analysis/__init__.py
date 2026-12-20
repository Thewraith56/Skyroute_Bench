"""`skyroute analyse`: regenerate every table (results/tables), figure (results/figures) and check
(results/CHECKS.md) from results/data alone."""
from __future__ import annotations

import json
import os
import time

import pandas as pd

from .common import Checks, Paths, data_path, load, save_table


def _cities(cfg):
    import matplotlib.pyplot as plt
    from ..experiments.common import get_map, get_queries
    from ..planners.grid import GRID_PLANNERS
    from .cities import DEFAULT_IDS, draw_city
    from .common import PLANNER_STYLE, savefig
    fig = plt.figure(figsize=(12, 10))
    for i, mid in enumerate(DEFAULT_IDS):
        city, _mb = get_map(mid, cfg)
        st = city.stats
        ax = fig.add_subplot(2, 2, i + 1, projection="3d")
        draw_city(ax, city, cfg.world.ceiling_m, title="%s\nrealised d=%.2f, mean h=%.1f m, cv=%.2f" % (
            mid, st["realised_density"], st["realised_mean_h"], st["realised_cv"]))
    fig.tight_layout()
    savefig(fig, "cities")
    # example paths on two cities (the long street-level query where Lazy Theta* gains most over A*)
    g = load("full_map_grid")
    fig = plt.figure(figsize=(13, 6))
    for i, cv in enumerate((0.0, 1.0)):
        mid = "d0.4_h60_cv%s_s0" % repr(cv)
        city, mb = get_map(mid, cfg)
        qs = get_queries(mid, cfg)
        piv = g[g.map_id == mid].pivot_table(index="query_id", columns="planner", values="length")
        cand = [q for q in qs if q.stratum == "long" and q.street_level]
        q = max(cand, key=lambda q: piv.loc[q.query_id, "astar"] - piv.loc[q.query_id, "lazy_theta"])
        paths = []
        for k in ("astar", "lazy_theta", "astar25"):
            r = GRID_PLANNERS[k](mb, q.start, q.goal, cfg.planners)
            lab, col = PLANNER_STYLE["own:" + k]
            paths.append((lab, r.path_world, col))
        ax = fig.add_subplot(1, 2, i + 1, projection="3d")
        draw_city(ax, city, cfg.world.ceiling_m, paths=paths,
                  title="%s, cv = %.1f (realised %.2f)\nquery %s, straight %.0f m" % (
                      mid, cv, city.stats["realised_cv"], q.query_id.split("_")[-1], q.straight_dist))
    fig.tight_layout()
    savefig(fig, "example_paths")
    from ..config import all_map_specs
    from ..world.city import generate_city
    rows = []
    for d_, h, cv, s in all_map_specs(cfg):
        c = generate_city(d_, h, cv, s, cfg)
        r = {"map_id": c.map_id, "density": d_, "mean_h": h, "cv": cv, "seed": s}
        r.update(c.stats)
        rows.append(r)
    df = pd.DataFrame(rows)
    t = df.groupby(["density", "mean_h", "cv"]).agg(
        maps=("map_id", "size"), realised_density=("realised_density", "mean"),
        realised_mean_h=("realised_mean_h", "mean"), realised_cv=("realised_cv", "mean"),
        realised_cv_eff=("realised_cv_eff", "mean"), frac_above_ceiling=("frac_above_ceiling", "mean"),
        n_buildings=("n_buildings", "mean"), height_target_met=("height_target_met", "sum")).reset_index()
    save_table(t, "city_types", floatfmt=".3f",
               note="Target vs realised statistics of the 18 city types (mean over 3 seeds).")


def _row_counts(cfg):
    from .. import experiments as ex
    files = {"visibility_graph_reference": ["visibility_graph_reference", "visibility_graph_check"]}
    rows = []
    for name in ex.EXPERIMENTS:
        exp = ex.expected_rows(name, cfg)
        got = sum(len(load(f)) for f in files.get(name, [name]))
        d = load(name) if name not in files else None
        fails = int((~d.success.astype(bool)).sum()) if d is not None and "success" in d else None
        rows.append({"experiment": name, "expected_rows": exp, "rows": got, "missing": exp - got,
                     "failed_runs": fails})
        Checks.add("Data", "PASS" if got == exp else "FAIL", "%s: %d rows (expected %d)%s" % (
            name, got, exp, "" if fails is None else ", %d failed runs (explicit rows, never dropped)" % fails))
    save_table(pd.DataFrame(rows), "row_counts")


def _replay_check():
    rp = load("informed_rrt_star_replay")
    m = rp.replay_matches.astype(bool).mean()
    Checks.add("Fairness", "PASS" if m == 1 else "FAIL",
               "informed RRT* replay reproduces every timed run (segment checks and length) on %.4f of %d (query, "
               "seed, budget) rows" % (m, len(rp)))
    r = (rp.eq_state_checks / rp.segment_checks_replay.clip(lower=1)).groupby(rp.budget_s).median()
    Checks.add("Fairness", "INFO", "OMPL-equivalent state checks per exact segment check of our RRT*, median: %s" % (
        ", ".join("%.1f at %g s" % (v, b) for b, v in r.items())))


def _run_logs():
    p = data_path("ompl_run_logs.json")
    if not os.path.exists(p):
        return
    logs = json.load(open(p))
    df = pd.DataFrame(logs)
    save_table(df, "ompl_run_logs")
    for name, g in df.groupby("experiment"):
        Checks.add("Runs", "PASS" if g.failed_after_retry.sum() == 0 else "FAIL",
                   "%s: %d shards, %d items run, %d retried, %d failed after retry, %d worker exit crashes (the known, "
                   "harmless OMPL 1.7 double free at process exit, after rows are written)" % (
                       name, len(g), g.items_run.sum(), g.retried.sum(), g.failed_after_retry.sum(),
                       g.worker_exit_crashes.sum()))


def write_checks(path):
    lines = ["# CHECKS", "", "Every check of SkyRoute Bench with its status and numbers. Regenerated by `skyroute "
             "analyse` from results/data (run-time logs of the OMPL experiments are stored in "
             "results/data/ompl_run_logs.json).", "",
             "Status: PASS = the check holds; FAIL = it does not; FLAG = a known exception, explained; INFO = a "
             "measured number that is not a pass/fail gate.", ""]
    sections = []
    for it in Checks.items:
        if it["section"] not in sections:
            sections.append(it["section"])
    n = {s: 0 for s in ("PASS", "FAIL", "FLAG", "INFO")}
    for it in Checks.items:
        n[it["status"]] = n.get(it["status"], 0) + 1
    lines.append("Summary: %d PASS, %d FAIL, %d FLAG, %d INFO." % (n["PASS"], n["FAIL"], n["FLAG"], n["INFO"]))
    lines.append("")
    for s in sections:
        lines += ["## %s" % s, ""]
        for it in Checks.items:
            if it["section"] == s:
                lines.append("- **%s** %s" % (it["status"], it["text"]))
        lines.append("")
    lines += ["## Identical-query guard log", ""] + ["- %s" % x for x in Checks.guard_log] + [""]
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    return n


def run(cfg, figures=True):
    from . import clearance, full_map, map_free, ompl, planner_families, reference
    t0 = time.time()
    Checks.reset()
    os.makedirs(Paths.tables, exist_ok=True)
    os.makedirs(Paths.figures, exist_ok=True)
    _row_counts(cfg)
    reference.run()
    _replay_check()
    _run_logs()
    curves = full_map.replay_curves()
    om = ompl.run(curves)
    full_map.run(om["reverse_runs"], curves)
    clearance.run()
    planner_families.run(cfg)
    map_free.run(cfg)
    if figures:
        _cities(cfg)
    n = write_checks(os.path.join(os.path.dirname(Paths.tables), "CHECKS.md"))
    print("analyse: %d tables, %d figures, checks %s, %.0f s" % (
        len([f for f in os.listdir(Paths.tables) if f.endswith(".csv")]),
        len([f for f in os.listdir(Paths.figures) if f.endswith(".png")]), n, time.time() - t0))
    return n
