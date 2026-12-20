"""Planner families on the full map: A* family (A*, weighted A*, ARA*, JPS-3D, 2.5D A*), any-angle (Lazy
Theta*, Theta*, Field D*), sampling (RRT-Connect, informed RRT*), GCS; shortcut effects; grid resolution
(2 m); time for informed RRT* to match Lazy Theta*; OLS of the length ratio on city features; the
energy-weighted ranking; length ratio by height CV; the correctness checks of each family."""
from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from scipy import stats  # noqa: E402

from .common import GCS_LABEL, PLANNER_STYLE, Checks, check_scope, load, save_table, savefig, style_axes  # noqa: E402

LABEL = {"astar": "A*", "wastar": "Weighted A*", "lazy_theta": "Lazy Theta*", "astar25": "2.5D A*",
         "theta": "Theta*", "ara": "ARA*", "jps3d": "JPS-3D", "field_dstar": "Field D*",
         "field_dstar_climb": "Field D* (climb cost)", "informed_rrt_star": "Our informed RRT* 5 s",
         "rrt_connect": "RRT-Connect", "gcs": GCS_LABEL}
ENERGY_K = (0, 2, 5, 10)


def _prep(d):
    d = d.copy()
    d["success"] = d.success.astype(bool)
    if "sc_valid" in d:
        d["sc_ratio"] = np.where(d.success & d.sc_valid.astype(bool), d.sc_length / d.reference_length, np.nan)
    return d


def family_table(d, planners, name, note):
    rows = []
    for p in planners:
        g = d[d.planner == p]
        ok = g[g.success]
        q = ok.groupby(["query_id", "stratum"]).agg(r=("length_ratio", "median"), s=("sc_ratio", "median"),
                                                     c=("climb", "median")).reset_index()
        r = {"planner": LABEL[p], "runs": len(g), "success": g.success.mean()}
        for st in ("short", "medium", "long"):
            r["raw_%s" % st] = q[q.stratum == st].r.median()
        r.update(raw_all=q.r.median(), shortcut_all=q.s.median(), climb_m_median=q.c.median(),
                 wall_s_median=ok.wall_s.median(), wall_s_p95=ok.wall_s.quantile(0.95),
                 expansions_median=ok.expansions.median(), cell_checks_median=ok.cell_checks.median(),
                 segment_checks_median=ok.segment_checks.median())
        rows.append(r)
    t = pd.DataFrame(rows)
    save_table(t, name, style="g", note=note)
    return t


def grid_checks(d):
    piv = d[d.success].pivot_table(index="query_id", columns="planner", values="length")
    for p in ("jps3d", "ara"):
        eq = (np.abs(piv[p] - piv["astar"]) <= 1e-6 * piv["astar"]).mean()
        Checks.add("A* family", "PASS" if eq == 1 else "FAIL",
                   "%s length equals A* length (both optimal on the same 26-connected grid): %.4f of %d queries"
                   % (LABEL[p], eq, piv[p].notna().sum()))
    le = (piv["theta"] <= piv["astar"] + 1e-9).mean()
    Checks.add("Any-angle", "PASS" if le == 1 else "FAIL", "Theta* length <= A* length: %.4f of %d queries" % (
        le, piv["theta"].notna().sum()))
    rt = piv["theta"] / piv["lazy_theta"]
    Checks.add("Any-angle", "INFO", "Theta* / Lazy Theta* length: median %.4f, min %.4f, max %.4f; Theta* shorter on "
               "%.1f%%" % (rt.median(), rt.min(), rt.max(), 100 * (rt < 1 - 1e-9).mean()))
    ok = d.success.all()
    Checks.add("A* family", "PASS" if ok else "FAIL", "every grid planner returned a path valid on exact geometry "
               "on every query (%d of %d runs)" % (int(d.success.sum()), len(d)))
    Checks.add("Shortcut", "PASS" if d[d.success].sc_valid.astype(bool).all() else "FAIL",
               "every shortcut path of the grid planners is valid on exact geometry (%.4f)"
               % d[d.success].sc_valid.astype(bool).mean())
    jr = d[d.planner == "jps3d"].set_index("query_id").wall_s / d[d.planner == "astar"].set_index("query_id").wall_s
    Checks.add("A* family", "INFO", "JPS-3D / A* wall time median %.2f (p95 %.2f); expansions JPS-3D median %.0f vs A* "
               "%.0f (speed is a property of this numba implementation)" % (
                   jr.median(), jr.quantile(0.95), d[d.planner == "jps3d"].expansions.median(),
                   d[d.planner == "astar"].expansions.median()))


def field_dstar(fd, grid):
    for p in ("field_dstar", "field_dstar_climb"):
        g = fd[fd.planner == p]
        Checks.add("Any-angle", "INFO", "%s: %d runs, path returned and valid on exact geometry %.4f; fail reasons %s "
                   "(extraction fallback count not stored in the published rows)" % (
                       LABEL[p], len(g), g.success.mean(), g.loc[~g.success, "fail_reason"].value_counts().to_dict()))
    d = pd.concat([grid, fd], ignore_index=True)
    piv = d[d.success].pivot_table(index="query_id", columns="planner", values="length", aggfunc="median")
    le = piv.field_dstar <= piv.astar + 1e-9
    n = int(piv.field_dstar.notna().sum())
    exc = piv[~le & piv.field_dstar.notna()][["field_dstar", "astar", "lazy_theta"]].reset_index()
    save_table(exc, "field_dstar_longer_than_astar", floatfmt=".4f")
    Checks.add("Any-angle", "PASS" if le[piv.field_dstar.notna()].mean() >= 0.95 else "FAIL",
               "Field D* length <= A* length on %d of %d solved queries (%.4f; required >= 0.95)%s" % (
                   int(le.sum()), n, le[piv.field_dstar.notna()].mean(),
                   "" if len(exc) == 0 else "; exceptions at most %.4f x A* (field_dstar_longer_than_astar)"
                   % (exc.field_dstar / exc.astar).max()))
    rlt = piv.field_dstar / piv.lazy_theta
    Checks.add("Any-angle", "INFO", "Field D* / Lazy Theta* length: median %.4f, min %.4f, max %.4f; Field D* shorter "
               "on %.1f%%" % (rlt.median(), rlt.min(), rlt.max(), 100 * (rlt < 1 - 1e-9).mean()))


def energy_ranking(d):
    """cost = length + k x climb, per query relative to the cheapest planner; same variant on both sides;
    planners within 0.1% of the best median cost ratio are tied winners."""
    ep = ["astar", "wastar", "lazy_theta", "astar25", "theta", "ara", "jps3d", "field_dstar", "field_dstar_climb",
          "informed_rrt_star"]
    out = {}
    for variant, lc, cc in (("raw", "length", "climb"), ("shortcut", "sc_length", "sc_climb")):
        e = d[d.success & d.planner.isin(ep)].copy()
        if variant == "shortcut":
            e = e[e.sc_valid.astype(bool)]
        rows = []
        for k in ENERGY_K:
            cost = (e[lc] + k * e[cc]).rename("cost")
            pq = pd.concat([e[["cv", "query_id", "planner"]], cost], axis=1).groupby(
                ["cv", "query_id", "planner"]).cost.median().unstack("planner").dropna()
            pq = pq.div(pq.min(axis=1), axis=0)
            for cv, g in pq.groupby(level="cv"):
                med = g.median().sort_values()
                tied = [LABEL[p] for p in med.index if med[p] <= med.iloc[0] * 1.001 + 1e-12]
                row = {"variant": variant, "k": k, "cv": cv, "queries": len(g),
                       "winners (within 0.1%)": ", ".join(tied), "best_cost_ratio": med.iloc[0]}
                for p in ("field_dstar", "field_dstar_climb", "lazy_theta", "theta", "astar25", "informed_rrt_star"):
                    row[LABEL[p]] = med[p]
                rows.append(row)
        t = pd.DataFrame(rows)
        save_table(t, "energy_ranking_%s" % variant, style="g",
                   note="Energy-weighted ranking (cost = length + k x climb), %s vs %s: per query relative to the "
                        "cheapest of A*, weighted A*, Lazy Theta*, 2.5D A*, Theta*, ARA*, JPS-3D, Field D*, Field D* "
                        "(climb cost), our informed RRT* 5 s; median over queries per height CV; ties within 0.1%%."
                        % (variant, variant))
        out[variant] = t
    return out


def gcs(g, others):
    d = pd.concat([g, others], ignore_index=True)
    names = {"gcs": GCS_LABEL, "astar": "A*", "lazy_theta": "Lazy Theta*", "field_dstar": "Field D*",
             "informed_rrt_star": "Our informed RRT* 5 s"}
    rows = []
    for p in ("gcs", "lazy_theta", "field_dstar", "astar", "informed_rrt_star"):
        x = d[d.planner == p]
        ok = x[x.success]
        q = ok.groupby(["query_id", "stratum"]).agg(r=("length_ratio", "median"), s=("sc_ratio", "median")).reset_index()
        r = {"planner": names[p], "success_valid": x.success.mean()}
        for st in ("short", "medium", "long"):
            r["raw_%s" % st] = q[q.stratum == st].r.median()
        r.update(raw_all=q.r.median(), raw_p95=q.r.quantile(0.95), shortcut_all=q.s.median(),
                 shortcut_p95=q.s.quantile(0.95), wall_s_median=ok.wall_s.median(), wall_s_p95=ok.wall_s.quantile(0.95))
        rows.append(r)
    T = pd.DataFrame(rows)
    save_table(T, "gcs_vs_others", style="g",
               note="%s vs other planners. Limitations: the convex relaxation is loose with the open-source solver (no "
                    "MOSEK), and a GCS path cannot revisit a box of the greedy decomposition." % GCS_LABEL)
    pm = g.groupby("map_id").agg(boxes=("gcs_boxes", "first"), box_adjacencies=("gcs_box_edges", "first"),
                                 decompose_s=("gcs_decompose_s", "first"), solve_s_median=("wall_s", "median"),
                                 solve_s_max=("wall_s", "max"), valid=("success", "mean"),
                                 machine=("machine", "first")).reset_index()
    save_table(pm, "gcs_per_map", floatfmt=".3f")
    bm = g.groupby("machine").agg(maps=("map_id", "nunique"), queries=("query_id", "count"),
                                  solve_s_median=("wall_s", "median"), solve_s_p95=("wall_s", lambda s: s.quantile(.95)),
                                  ratio_raw_median=("length_ratio", "median"), valid=("success", "mean")).reset_index()
    save_table(bm, "gcs_by_machine", floatfmt=".3f",
               note="The 13 densest maps (d0.6) ran on a cloud machine, the rest on the laptop (WSL); same code and settings.")
    piv = d[d.success].pivot_table(index="query_id", columns="planner", values="length", aggfunc="median")
    rl = piv.gcs / piv.lazy_theta
    Checks.add("GCS", "PASS" if g.success.all() else "FAIL",
               "%s: %d runs; path returned and valid on exact geometry %.4f; shortcut paths valid %.4f" % (
                   GCS_LABEL, len(g), g.success.mean(), g[g.success].sc_valid.astype(bool).mean()))
    Checks.add("GCS", "INFO", "boxes per map median %d (min %d, max %d); solve time per query median %.1f s, p95 %.1f s, "
               "max %.1f s; rounding limits %d rounded paths, %d trials (trials used are not exposed by Drake)" % (
                   pm.boxes.median(), pm.boxes.min(), pm.boxes.max(), g.wall_s.median(), g.wall_s.quantile(0.95),
                   g.wall_s.max(), g.gcs_max_rounded_paths.iloc[0], g.gcs_max_rounding_trials.iloc[0]))
    Checks.add("GCS", "INFO", "GCS / Lazy Theta* raw length: median %.4f, GCS shorter on %.1f%%, more than 10%% longer "
               "on %.1f%%" % (rl.median(), 100 * (rl < 1 - 1e-9).mean(), 100 * (rl > 1.1).mean()))
    return T


def shortcut_effect(d):
    """Effect of the exact shortcut pass on every planner (median ratio raw vs shortcut, clearance change)."""
    rows = []
    for p in sorted(d.planner.unique(), key=lambda p: list(LABEL).index(p) if p in LABEL else 99):
        g = d[(d.planner == p) & d.success]
        q = g.groupby("query_id").agg(raw=("length_ratio", "median"), sc=("sc_ratio", "median"),
                                      cl=("min_clearance", "median"), scl=("sc_min_clearance", "median"),
                                      chk=("sc_segment_checks", "median")).dropna(subset=["sc"])
        rows.append({"planner": LABEL.get(p, p), "queries": len(q), "raw_median": q.raw.median(),
                     "shortcut_median": q.sc.median(), "shortcut_over_raw_median": (q.sc / q.raw).median(),
                     "clearance_raw_m_median": q.cl.median(), "clearance_shortcut_m_median": q.scl.median(),
                     "shortcut_segment_checks_median": q.chk.median()})
    t = pd.DataFrame(rows)
    save_table(t, "shortcut_effect", style="g",
               note="The exact shortcut pass applied to every planner's path: length ratio before and after, and the "
                    "minimum clearance to the real buildings.")
    return t


def grid_resolution(res, grid):
    g3 = grid[grid.planner.isin(["astar", "lazy_theta"]) & grid.success]
    rows = []
    for p in ("astar", "lazy_theta"):
        a = res[(res.planner == p + "_2m") & res.success].set_index("query_id")
        b = g3[g3.planner == p].set_index("query_id").reindex(a.index)
        rows.append({"planner": LABEL[p], "queries": len(a), "ratio_2m_median": a.length_ratio.median(),
                     "ratio_3m_same_queries_median": b.length_ratio.median(),
                     "length_2m_over_3m_median": (a.length / b.length).median(),
                     "expansions_2m_median": a.expansions.median(), "expansions_3m_median": b.expansions.median(),
                     "clearance_2m_median": a.min_clearance.median(), "clearance_3m_median": b.min_clearance.median()})
    t = pd.DataFrame(rows)
    save_table(t, "grid_resolution", style="g",
               note="A* and Lazy Theta* on the 2 m grid vs the 3 m grid, six seed-0 maps at density 0.4 (180 queries).")
    return t


def time_to_match(grid, curves):
    """First point of informed RRT*'s improvement curve with best_length <= (1 + tol) x Lazy Theta*'s length
    (curves logged at every improvement, so this is the exact first time)."""
    lt = grid[(grid.planner == "lazy_theta") & grid.success].set_index("query_id")
    c = curves.sort_values(["query_id", "planner_seed", "t"])
    rows = []
    for tol in (0.0, 0.01):
        e = []
        for (qid, s_), g in c.groupby(["query_id", "planner_seed"]):
            if qid not in lt.index:
                continue
            L = lt.loc[qid, "length"]
            hit = g[g.best_length <= (1.0 + tol) * L + 1e-9]
            e.append({"reached": len(hit) > 0, "rrt_t": hit.t.iloc[0] if len(hit) else np.nan,
                      "rrt_checks": hit.segment_checks.iloc[0] if len(hit) else np.nan,
                      "lt_t": lt.loc[qid, "wall_s"], "lt_checks": lt.loc[qid, "cell_checks"]})
        e = pd.DataFrame(e)
        ok = e[e.reached]
        rows.append({"tolerance": "<= LT length" if tol == 0 else "<= %.0f%% above LT length" % (100 * tol),
                     "runs": len(e), "matched_within_5s": e.reached.mean(), "matched_within_0.5s": (e.rrt_t <= 0.5).mean(),
                     "time_to_match_s_median": ok.rrt_t.median(), "time_to_match_s_p75": ok.rrt_t.quantile(0.75),
                     "time_to_match_s_p95": ok.rrt_t.quantile(0.95), "lt_time_s_median": ok.lt_t.median(),
                     "time_ratio_rrt_over_lt_median": (ok.rrt_t / ok.lt_t).median(),
                     "rrt_segment_checks_median": ok.rrt_checks.median(),
                     "lt_voxel_lookups_median": ok.lt_checks.median()})
    t = pd.DataFrame(rows)
    save_table(t, "informed_rrt_star_time_to_match", floatfmt=".4g",
               note="Time for our informed RRT* (logged improvement curves, 1,620 queries x 3 seeds) to reach Lazy "
                    "Theta*'s length (raw vs raw, standard inflation).")
    return t


def ols(d):
    rows = []
    for k, g in d[d.success].groupby("planner"):
        X = np.column_stack([np.ones(len(g)), g.density.values, g.mean_h.values / 10.0, g.cv.values])
        y = g.length_ratio.values
        beta, *_ = np.linalg.lstsq(X, y, rcond=None)
        res = y - X @ beta
        n, p_ = X.shape
        s2 = res @ res / (n - p_)
        se = np.sqrt(np.diag(s2 * np.linalg.inv(X.T @ X)))
        pv = 2 * stats.t.sf(np.abs(beta / se), n - p_)
        r2 = 1 - (res @ res) / ((y - y.mean()) @ (y - y.mean()))
        for name, b_, s_, p__ in zip(["intercept", "density", "mean_h (per 10 m)", "cv"], beta, se, pv):
            rows.append({"planner": LABEL.get(k, k), "term": name, "coef": b_, "se": s_, "p": p__, "n": n, "r2": r2})
    t = pd.DataFrame(rows)
    save_table(t, "ols_length_ratio_on_city", floatfmt=".4g",
               note="OLS of the raw length ratio on density, mean height and height CV, per planner (all runs; RRT* at "
                    "5 s).")
    return t


def ratio_by_cv(grid):
    keys = ["astar", "lazy_theta", "astar25"]
    r = grid[grid.planner.isin(keys) & grid.success]
    cvs = sorted(r.cv.unique())
    fig, ax = plt.subplots(figsize=(8, 4.5))
    w = 0.25
    for i, k in enumerate(keys):
        lab, col = PLANNER_STYLE["own:" + k]
        data = [r[(r.planner == k) & (r.cv == cv)].length_ratio.dropna().values for cv in cvs]
        bp = ax.boxplot(data, positions=np.arange(len(cvs)) + (i - 1) * w, widths=w * 0.85, patch_artist=True,
                        showfliers=True, flierprops=dict(marker=".", ms=2, alpha=0.4, markeredgecolor=col),
                        medianprops=dict(color="black", lw=1.2))
        for b in bp["boxes"]:
            b.set_facecolor(col)
            b.set_alpha(0.75)
            b.set_edgecolor("white")
        ax.plot([], [], "s", color=col, label=lab)
    ax.set_xticks(np.arange(len(cvs)))
    ax.set_xticklabels(["%.1f" % c for c in cvs])
    ax.set_xlabel("Height CV (target)")
    ax.set_ylabel("Length / ref_length_nearopt (raw)")
    ax.set_title("Length ratio by height spread (all maps, all queries)")
    ax.legend(frameon=False)
    style_axes(ax)
    savefig(fig, "length_ratio_by_cv")


def run(cfg):
    grid = _prep(load("full_map_grid"))
    rrtc = _prep(load("full_map_rrt_connect"))
    fd = _prep(load("full_map_field_dstar"))
    rr = _prep(load("full_map_informed_rrt_star"))
    rr5 = rr[rr.budget_s == 5.0]
    g = _prep(load("gcs"))
    check_scope(grid.assign(key=grid.planner), list(grid.planner.unique()),
                set(zip(grid.map_id, grid.query_id)), "grid planners")
    family_table(grid, ["astar", "wastar", "ara", "jps3d", "astar25"], "astar_family",
                 "A* family on the 3 m grid, all 1,620 queries (ratios = median length / ref_length_nearopt).")
    family_table(pd.concat([grid, fd, rr5]), ["lazy_theta", "theta", "field_dstar", "field_dstar_climb", "astar",
                                               "astar25", "informed_rrt_star"], "anyangle_family",
                 "Any-angle planners (Lazy Theta*, Theta*, Field D*) with A*, 2.5D A* and our informed RRT* at 5 s.")
    family_table(pd.concat([rrtc, rr5]), ["rrt_connect", "informed_rrt_star"], "sampling_family",
                 "Own sampling planners: RRT-Connect (5 seeds) and informed RRT* at 5 s (3 seeds); median over seeds per "
                 "query.")
    grid_checks(grid)
    field_dstar(fd, grid)
    allown = pd.concat([grid[grid.planner != "rrt_connect"], fd, rr5], ignore_index=True)
    E = energy_ranking(allown)
    gcs(g, pd.concat([grid[grid.planner.isin(["astar", "lazy_theta"])], fd[fd.planner == "field_dstar"], rr5]))
    S = shortcut_effect(pd.concat([grid, fd, rrtc, rr5, g], ignore_index=True))
    R = grid_resolution(_prep(load("grid_resolution")), grid)
    M = time_to_match(grid, load("informed_rrt_star_time_curves"))
    O = ols(pd.concat([grid, rrtc, rr5], ignore_index=True))
    ratio_by_cv(grid)
    return {"energy": E, "shortcut": S, "resolution": R, "match": M, "ols": O}
