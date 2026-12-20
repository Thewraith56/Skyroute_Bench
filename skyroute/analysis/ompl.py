"""OMPL analysis: reverse match (the main equal-effort comparison), check-matched subset, time-budgeted
results (dominated by OMPL 1.7 Python-binding overhead), PRM* amortised vs single query, OMPL 2.x vs 1.7
cross-version check, and the OMPL checks (edge resolution, intermediate-solution normalisation)."""
from __future__ import annotations

import numpy as np
import pandas as pd

from .common import Checks, load, save_table

NAMES = {"rrtstar_ompl17": "RRT*", "informedrrtstar_ompl17": "Informed RRT*", "bitstar_ompl17": "BIT*",
         "abitstar_ompl17": "ABIT*", "aitstar_ompl17": "AIT*", "eitstar_ompl17": "EIT*", "rrt_ompl17": "RRT",
         "prmstar_ompl17": "PRM*", "lazyprmstar_ompl17": "LazyPRM*", "fmt_ompl17": "FMT*",
         "prmstar_amortised_ompl17": "PRM* amortised", "lazyprmstar_amortised_ompl17": "LazyPRM* reuse",
         "informed_rrt_star": "Our informed RRT*"}


def ours_at(curve, n):
    """(length, beyond_replay) of our run after n equivalent checks; inf if no path yet."""
    eq, best, eqmax = curve["eq"], curve["best"], int(curve["eqmax"][0])
    i = np.searchsorted(eq, n, side="right") - 1
    L = float(best[i]) if i >= 0 else np.inf
    return L, n > eqmax


def reverse_match(e, curves):
    """For every time-budgeted OMPL run: its length at each budget vs our informed RRT*'s best-so-far
    length after the same number of OMPL-equivalent state checks (median over our 3 seeds), raw vs raw."""
    d = e[(e.budget_mode == "time")].copy()
    d["success"] = d.success.astype(bool)
    recs = []
    for map_id, g in d.groupby("map_id"):
        for r in g.itertuples():
            n = float(r.state_checks) if np.isfinite(r.state_checks) else np.nan
            ours, beyond = [], []
            for s_ in range(3):
                c = curves.get((r.query_id, s_))
                if c is None or not np.isfinite(n):
                    continue
                L, b = ours_at(c, n)
                ours.append(L)
                beyond.append(b)
            if not ours:
                continue
            recs.append({"map_id": map_id, "query_id": r.query_id, "stratum": r.stratum, "planner": r.planner,
                         "planner_seed": r.planner_seed, "budget_s": r.budget_s, "state_checks": n,
                         "ompl_length": float(r.length) if r.success else np.inf,
                         "ours_length_at_checks": float(np.median(ours)),
                         "beyond_replay": bool(np.mean(beyond) > 0.5)})
    x = pd.DataFrame(recs)

    def per_query(g):
        both = np.isfinite(g.ompl_length) & np.isfinite(g.ours_length_at_checks)
        ratio = (g.ompl_length / g.ours_length_at_checks).where(both)
        om_only = np.isfinite(g.ompl_length) & ~np.isfinite(g.ours_length_at_checks)
        ours_only = ~np.isfinite(g.ompl_length) & np.isfinite(g.ours_length_at_checks)
        sh_both = (both & (g.ompl_length < g.ours_length_at_checks - 1e-12)).mean()
        return pd.Series({"ratio": ratio.median(), "both": both.mean(),
                          "ompl_shorter_both": sh_both, "ours_shorter_or_equal_both": both.mean() - sh_both,
                          "ompl_only": om_only.mean(), "ours_only": ours_only.mean(),
                          "neither": (~np.isfinite(g.ompl_length) & ~np.isfinite(g.ours_length_at_checks)).mean(),
                          "ompl_success": np.isfinite(g.ompl_length).mean(),
                          "ours_success": np.isfinite(g.ours_length_at_checks).mean(),
                          "beyond": g.beyond_replay.mean(), "checks": g.state_checks.median(),
                          "stratum": g.stratum.iloc[0]})

    pq = x.groupby(["planner", "budget_s", "query_id"]).apply(per_query, include_groups=False).reset_index()
    rows = []
    for (p, b), g in pq.groupby(["planner", "budget_s"]):
        r = {"planner": p, "budget_s": b, "queries": len(g), "queries_both_solved": int(g.ratio.notna().sum()),
             "median_ratio_ompl_over_ours": g.ratio.median(),
             "share_ompl_shorter_both_solved": g.ompl_shorter_both.mean(),
             "share_ours_shorter_or_equal_both_solved": g.ours_shorter_or_equal_both.mean(),
             "share_only_ompl_solved": g.ompl_only.mean(), "share_only_ours_solved": g.ours_only.mean(),
             "share_neither_solved": g.neither.mean(),
             "ompl_success_at_equal_checks": g.ompl_success.mean(), "ours_success_at_equal_checks": g.ours_success.mean(),
             "ompl_checks_median": g.checks.median(), "share_beyond_replay": g.beyond.mean()}
        for st in ("short", "medium", "long"):
            r["median_ratio_%s" % st] = g[g.stratum == st].ratio.median()
        rows.append(r)
    t = pd.DataFrame(rows)
    save_table(t, "ompl_reverse_match", style="g",
               note="Reverse match (main equal-effort comparison, all 1,620 queries): OMPL length at each budget vs our "
                    "informed RRT*'s length after the same number of OMPL-equivalent state checks (raw vs raw). The "
                    "outcome shares partition the runs; \"only OMPL solved\" mostly means our RRT* had no path yet at "
                    "that small check count. share_beyond_replay: OMPL spent more checks than the replay covers, our "
                    "side then uses its 5 s length (can only favour OMPL).")
    return t, x, pq


def run(curves):
    e = load("ompl_planners")
    pr = load("ompl_prm_amortised")
    own = load("full_map_informed_rrt_star")
    for d in (e, pr, own):
        d["success"] = d.success.astype(bool)
        d["sc_ratio"] = np.where(d.success & d.sc_valid.astype(bool), d.sc_length / d.reference_length, np.nan)
    allrows = pd.concat([e, pr], ignore_index=True)
    fails = allrows.loc[~allrows.success, "fail_reason"].value_counts().to_dict()
    Checks.add("OMPL", "PASS" if set(fails) <= {"no_path_by_budget"} else "FAIL",
               "rows: ompl_planners %d, ompl_prm_amortised %d; failures are only no_path_by_budget (%s): every "
               "returned OMPL path is valid on exact geometry" % (len(e), len(pr), fails))
    res = allrows.ompl_resolution_m.dropna().round(6).unique()
    Checks.add("OMPL", "PASS" if len(res) == 1 else "FAIL",
               "OMPL edge resolution identical across all OMPL 1.7 planners: %s m" % [float(x) for x in res])
    cb = e[(e.budget_mode == "time") & (e.budget_s == 0.5) & e.cb_total.notna()]
    cbs = cb.groupby("planner")[["cb_total", "cb_reoriented", "cb_completed", "cb_accepted", "cb_rejected"]].sum()
    cbs["max_rel_diff"] = cb.groupby("planner").cb_max_rel_diff.max()
    cbs = cbs[cbs.cb_total > 0]
    ok_cost = bool((cbs.max_rel_diff.fillna(0) <= 1e-6).all())
    Checks.add("OMPL", "INFO", "intermediate solutions (per planner: total / reoriented / completed with start+goal / "
               "accepted / rejected, max |length - cost| / cost): " + "; ".join(
                   "%s %d / %d / %d / %d / %d, %.1e" % (NAMES[p], r.cb_total, r.cb_reoriented, r.cb_completed,
                                                       r.cb_accepted, r.cb_rejected, r.max_rel_diff)
                   for p, r in cbs.iterrows()))
    Checks.add("OMPL", "PASS" if ok_cost else "FAIL",
               "every accepted intermediate path's length equals OMPL's reported cost within 1e-6")
    t = e[e.budget_mode == "time"]
    rows = []
    for (p, b), g in t.groupby(["planner", "budget_s"]):
        q = g.groupby(["query_id", "stratum"]).agg(r=("length_ratio", "median"), s=("sc_ratio", "median"),
                                                   ok=("success", "mean"), c=("state_checks", "median")).reset_index()
        r = {"planner": NAMES[p], "budget_s": b, "success": g.success.mean(), "ratio_raw": q.r.median(),
             "ratio_shortcut": q.s.median(), "state_checks_median": q.c.median()}
        for st in ("short", "medium", "long"):
            r["raw_%s" % st] = q[q.stratum == st].r.median()
        rows.append(r)
    for b, g in own.groupby("budget_s"):
        q = g.groupby(["query_id", "stratum"]).agg(r=("length_ratio", "median"), s=("sc_ratio", "median")).reset_index()
        r = {"planner": NAMES["informed_rrt_star"], "budget_s": b, "success": g.success.mean(),
             "ratio_raw": q.r.median(), "ratio_shortcut": q.s.median(), "state_checks_median": np.nan}
        for st in ("short", "medium", "long"):
            r["raw_%s" % st] = q[q.stratum == st].r.median()
        rows.append(r)
    T = pd.DataFrame(rows)
    save_table(T, "ompl_time_budgeted", style="g",
               note="OMPL 1.7 at 0.5 / 2 / 5 s on all queries. Caveat: dominated by Python-binding overhead in OMPL 1.7 "
                    "(about 1.5k motion checks per second for Informed RRT*); compare by checks, not time.")
    c = e[e.budget_mode == "checks"]
    rows = []
    sub_q = set(c.query_id)
    for (p, b), g in c.groupby(["planner", "budget_s"]):
        q = g.groupby("query_id").agg(r=("length_ratio", "median"), s=("sc_ratio", "median")).reset_index()
        rows.append({"planner": NAMES[p], "budget_s": b, "queries": len(q), "success": g.success.mean(),
                     "share_runs_reaching_target": (g.target_share >= 0.9999).mean(),
                     "median_share_of_target_used": g.target_share.median(), "ratio_raw": q.r.median(),
                     "ratio_shortcut": q.s.median()})
    os_ = own[own.query_id.isin(sub_q)]
    for b, g in os_.groupby("budget_s"):
        q = g.groupby("query_id").agg(r=("length_ratio", "median"), s=("sc_ratio", "median")).reset_index()
        rows.append({"planner": NAMES["informed_rrt_star"] + " (defines the target)", "budget_s": b,
                     "queries": len(q), "success": g.success.mean(), "share_runs_reaching_target": 1.0,
                     "median_share_of_target_used": 1.0, "ratio_raw": q.r.median(), "ratio_shortcut": q.s.median()})
    C = pd.DataFrame(rows)
    save_table(C, "ompl_check_matched", style="g",
               note="Check-matched (forward) comparison on q00-q09 of the 18 seed-0 maps, 60 s cap: each OMPL run stops "
                    "when its state checks reach our informed RRT*'s OMPL-equivalent count; runs that hit the cap report "
                    "their length at the cap and the share of the target used.")
    rows = []
    for (p, m, b), g in pd.concat([pr, e[e.planner.isin(["prmstar_ompl17", "lazyprmstar_ompl17"])]]).groupby(
            ["planner", "budget_mode", "budget_s"]):
        rows.append({"planner": NAMES[p], "budget_mode": m, "budget_s": b, "success": g.success.mean(),
                     "ratio_raw_median": g.groupby("query_id").length_ratio.median().median(),
                     "per_query_s_median": g.wall_s.median(),
                     "per_query_state_checks_median": g.state_checks.median(),
                     "roadmap_s": g.roadmap_s.median() if "roadmap_s" in g else np.nan,
                     "stage_reached": g.stage_reached.astype(float).mean()
                     if "stage_reached" in g and g.stage_reached.notna().any() else np.nan})
    P = pd.DataFrame(rows)
    save_table(P, "ompl_prm_amortised", style="g",
               note="PRM* with one roadmap per map amortised over its 30 queries (per-query cost = roadmap / 30 + query) vs "
                    "single-query PRM*; LazyPRM* with its roadmap reused across queries.")
    old = load("ompl_cross_version")
    old["success"] = old.success.astype(bool)
    near = load("reference_lengths").set_index("query_id").ref_length_nearopt
    xv = []
    for o_p, n_p in (("bitstar", "bitstar_ompl17"), ("informed_rrt_star", "informedrrtstar_ompl17")):
        a = old[old.planner == o_p]
        n = t[(t.planner == n_p) & t.query_id.isin(set(a.query_id))]
        for b in (0.5, 2.0, 5.0):
            aq = a[a.budget_s == b].groupby("query_id").length.median() / near
            nq = n[n.budget_s == b].groupby("query_id").length.median() / near
            j = pd.concat([aq.rename("v2x"), nq.rename("v17")], axis=1).dropna()
            xv.append({"planner": o_p, "budget_s": b, "shared_queries": len(j),
                       "ratio_ompl_2x": j.v2x.median(), "ratio_ompl_1_7": j.v17.median(),
                       "median_1_7_over_2x": (j.v17 / j.v2x).median(),
                       "success_ompl_2x": a[a.budget_s == b].success.mean(),
                       "success_ompl_1_7": n[n.budget_s == b].success.mean(),
                       "state_checks_ompl_1_7_median": n[n.budget_s == b].state_checks.median()})
    X = pd.DataFrame(xv)
    save_table(X, "ompl_cross_version", style="g",
               note="OMPL 2.0.3 vs 1.7.0 on shared queries at equal time budgets (length / ref_length_nearopt).")
    for r in X.itertuples():
        Checks.add("OMPL", "INFO", "cross-version %s %.1f s on %d shared queries: length/ref OMPL 2.0.3 %.4f vs 1.7.0 %.4f "
                   "(median per-query 1.7/2.x %.4f); success %.3f vs %.3f" % (
                       r.planner, r.budget_s, r.shared_queries, r.ratio_ompl_2x, r.ratio_ompl_1_7,
                       r.median_1_7_over_2x, r.success_ompl_2x, r.success_ompl_1_7))
    R, runs, rq = reverse_match(e, curves)
    return {"reverse_match": R, "reverse_runs": runs, "time": T, "checks": C, "prm": P, "cross": X}
