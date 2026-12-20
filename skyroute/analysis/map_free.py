"""Map-free analysis: every agent (lengths, success, worst per-step compute, total effort, replans), the
penalty-vs-compute trade-off, the D* Lite penalty distributions by sensor range, stratum and height CV,
tail rate, worst runs, D* Lite effort vs one full-map A*, the logistic regression of the tail and the
tail-risk tree. Penalty = executed length / full-map A* length of the same query on the same grid."""
from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from scipy import stats  # noqa: E402

from .common import (RANGE_COLOURS, RANGE_MARKERS, TAIL, Checks, load, save_table, savefig,  # noqa: E402
                     style_axes, wilson)

LABEL = {"dstar_lite": "D* Lite", "repeated_astar": "Repeated A*", "repeated_lazy_theta": "Repeated Lazy Theta*",
         "rrt_connect_replan": "RRT-Connect replanning", "rtaa_L10": "RTAA* L=10", "rtaa_L100": "RTAA* L=100",
         "rtaa_L1000": "RTAA* L=1000", "lss_lrta_L10": "LSS-LRTA* L=10", "lss_lrta_L100": "LSS-LRTA* L=100",
         "lss_lrta_L1000": "LSS-LRTA* L=1000", "vfh": "VFH"}
ORDER = list(LABEL)


def agents(d, astar):
    d = d.copy()
    d["success"] = d.success.astype(bool)
    d["penalty"] = d.length / d.query_id.map(astar.length)
    d["extra_m"] = d.length - d.query_id.map(astar.length)
    rows = []
    for (p, R), g in d.groupby(["planner", "sensor_range"]):
        ok = g[g.success]
        fr = g.loc[~g.success, "fail_reason"].value_counts().to_dict()
        rows.append({"agent": LABEL.get(p, p), "sensor_range_m": R, "runs": len(g),
                     "success_rate": g.success.mean(),
                     "fail_reasons": "; ".join("%s %d" % kv for kv in fr.items()) or "-",
                     "penalty_median": ok.penalty.median(), "penalty_p95": ok.penalty.quantile(0.95),
                     "extra_m_median": ok.extra_m.median(),
                     "tail_rate_gt_%.1f" % TAIL: (ok.penalty > TAIL).mean(),
                     "ratio_nearopt_median": ok.length_ratio.median(),
                     "max_step_ms_median": 1000 * ok.max_step_s.median(),
                     "max_step_ms_p95": 1000 * ok.max_step_s.quantile(0.95),
                     "max_step_expansions_median": ok.max_step_expansions.median(),
                     "total_wall_s_median": ok.wall_s.median(), "_o": ORDER.index(p) if p in ORDER else 99})
    t = pd.DataFrame(rows).sort_values(["_o", "sensor_range_m"]).drop(columns="_o")
    save_table(t, "map_free_agents", style="g",
               note="Map-free agents. Penalty = executed length / full-map A* length (same query, same grid). All agents "
                    "see the same sensed map. RRT-Connect replanning: 3 seeds, 0.1 s per replan.")
    extra = d[d.success].groupby("planner").agg(replans_median=("replans", "median"),
                                               total_expansions_median=("expansions", "median"),
                                               total_cell_checks_median=("cell_checks", "median"))
    extra.index = [LABEL.get(i, i) for i in extra.index]
    extra = extra.loc[[LABEL[p] for p in ORDER if LABEL[p] in extra.index]].reset_index().rename(columns={"index": "agent"})
    save_table(extra, "map_free_agents_effort", style="g",
               note="Total effort per flight of each map-free agent (all sensor ranges, successful runs).")
    by_stratum = (d[d.success].groupby(["planner", "stratum"]).penalty.median()
                  .unstack().reindex(columns=["short", "medium", "long"]))
    by_stratum.index = [LABEL.get(i, i) for i in by_stratum.index]
    by_stratum = by_stratum.loc[[LABEL[p] for p in ORDER if LABEL[p] in by_stratum.index]].reset_index() \
        .rename(columns={"index": "agent"})
    save_table(by_stratum, "map_free_agents_penalty_by_stratum", style="g")
    # checks
    n = d[d.planner == "dstar_lite"].set_index(["query_id", "sensor_range"])
    ra = d[d.planner == "repeated_astar"].set_index(["query_id", "sensor_range"])
    jj = n.join(ra[["length", "success"]], rsuffix="_ra", how="inner")
    same2 = ((jj.success.astype(bool) == jj.success_ra.astype(bool)) &
             (np.isclose(jj.length, jj.length_ra, rtol=0, atol=1e-6) | (~jj.success.astype(bool)))).mean()
    Checks.add("Map-free", "PASS" if same2 == 1 else "FAIL",
               "D* Lite executed paths equal repeated A* on the same sensed map (%.4f of %d runs)" % (same2, len(jj)))
    r_ = d[d.planner == "rtaa_L1000"].set_index(["query_id", "sensor_range"])
    k = ra.join(r_[["length", "success"]], rsuffix="_r", how="inner")
    sm = ((k.success.astype(bool) == k.success_r.astype(bool)) &
          (np.isclose(k.length, k.length_r, rtol=1e-6, atol=1e-6) | (~k.success.astype(bool)))).mean()
    Checks.add("Map-free", "INFO", "RTAA* L=1000 vs repeated A* (coincide only when the lookahead covers the whole "
               "search): %.4f of %d runs identical" % (sm, len(k)))
    Checks.add("Map-free", "INFO", "map_free_agents: %d rows; failed runs %d (%s)" % (
        len(d), int((~d.success).sum()), d.loc[~d.success, "fail_reason"].value_counts().to_dict()))
    return t


def penalty_vs_compute(t):
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.6), sharey=True)
    for a, (R, g) in zip(ax, t.groupby("sensor_range_m")):
        a.scatter(g.max_step_ms_median, g.penalty_median, s=30, color="#6a4c93")
        for _, r in g.iterrows():
            a.annotate(r.agent, (r.max_step_ms_median, r.penalty_median), fontsize=7, xytext=(3, 3),
                       textcoords="offset points")
        a.set_xscale("log")
        a.set_title("sensor range %g m" % R)
        a.set_xlabel("median worst per-step compute (ms)")
        a.grid(alpha=0.3)
    ax[0].set_ylabel("median penalty (executed / full-map A*)")
    fig.tight_layout()
    savefig(fig, "map_free_penalty_vs_step_compute")
    s = t.pivot_table(index="agent", columns="sensor_range_m", values="success_rate", sort=False).reset_index()
    s.columns = ["agent"] + ["success @ %g m" % c for c in s.columns[1:]]
    save_table(s, "map_free_success", style="g")


# ------------------------------------------------------------------ D* Lite penalty distributions

def dstar_frame(d, astar):
    r = d[d.planner == "dstar_lite"].copy()
    r["success"] = r.success.astype(bool)
    r["astar_length"] = r.query_id.map(astar.length)
    r["astar_expansions"] = r.query_id.map(astar.expansions)
    r["penalty"] = r.length / r.astar_length
    r["extra_m"] = r.length - r.astar_length
    return r


def penalty_tables(r):
    def agg(g):
        ok = g[g.success]
        return pd.Series({
            "runs": len(g), "success_rate": g.success.mean(),
            "ratio_median": ok.penalty.median(), "ratio_p95": ok.penalty.quantile(0.95),
            "ratio_max": ok.penalty.max(), "extra_m_median": ok.extra_m.median(),
            "extra_m_p95": ok.extra_m.quantile(0.95), "extra_m_max": ok.extra_m.max(),
            "tail_rate_gt_%.1f" % TAIL: (ok.penalty > TAIL).mean()})
    by_s = r.groupby(["stratum", "sensor_range"]).apply(agg, include_groups=False).reset_index()
    by_s["stratum"] = pd.Categorical(by_s.stratum, ["short", "medium", "long"], ordered=True)
    by_s = by_s.sort_values(["stratum", "sensor_range"])
    save_table(by_s, "dstar_lite_penalty_by_stratum")
    by_cv = r.groupby(["cv", "sensor_range"]).apply(agg, include_groups=False).reset_index()
    save_table(by_cv, "dstar_lite_penalty_by_cv")
    by_dcv = r.groupby(["density", "cv", "sensor_range"]).apply(agg, include_groups=False).reset_index()
    save_table(by_dcv, "dstar_lite_penalty_by_density_cv")
    return by_s, by_cv


def figure_penalty_vs_cv(r):
    dens = sorted(r.density.unique())
    fig, axes = plt.subplots(1, len(dens) + 1, figsize=(4.2 * (len(dens) + 1), 4), sharey=True)
    panels = [("all densities", r)] + [("density %.1f" % de, r[r.density == de]) for de in dens]
    for ax, (title, g) in zip(axes, panels):
        for R in sorted(g.sensor_range.unique()):
            gr = g[(g.sensor_range == R) & g.success]
            s = gr.groupby("cv").penalty
            cvs = np.array(sorted(gr.cv.unique()))
            m = s.median().reindex(cvs).values
            lo = s.quantile(0.25).reindex(cvs).values
            hi = s.quantile(0.75).reindex(cvs).values
            ax.plot(cvs, m, marker=RANGE_MARKERS[R], color=RANGE_COLOURS[R], lw=2, ms=8, label="sensor %g m" % R)
            ax.fill_between(cvs, lo, hi, color=RANGE_COLOURS[R], alpha=0.10, lw=0)
            ax.plot(cvs, hi, color=RANGE_COLOURS[R], lw=0.8, ls=":")
        ax.set_title(title)
        ax.set_xlabel("Height CV (target)")
        style_axes(ax)
    axes[0].set_ylabel("Executed length / full-map A* length")
    axes[0].legend(frameon=False)
    fig.suptitle("Map-free penalty (D* Lite) vs height spread: median (solid) with IQR band (dotted = 75th percentile)")
    fig.tight_layout()
    savefig(fig, "dstar_lite_penalty_vs_cv")


def figure_cdf(r):
    fig, axes = plt.subplots(2, 3, figsize=(15, 8), sharex=True, sharey=True)
    groups = [("stratum", s) for s in ("short", "medium", "long")] + [("cv", c) for c in sorted(r.cv.unique())]
    for ax, (col, val) in zip(axes.ravel(), groups):
        g = r[(r[col] == val) & r.success]
        for R in sorted(g.sensor_range.unique()):
            x = np.sort(g[g.sensor_range == R].penalty.values)
            y = 1.0 - np.arange(1, len(x) + 1) / len(x)
            ax.step(x, y, where="post", color=RANGE_COLOURS[R], lw=2, label="sensor %g m" % R)
            ax.plot([np.quantile(x, 0.95)], [0.05], marker=RANGE_MARKERS[R], color=RANGE_COLOURS[R], ms=8)
        ax.axvspan(TAIL, max(2.0, r.penalty.max() * 1.02), color="#d9d9d9", alpha=0.5, lw=0)
        ax.axvline(TAIL, color="#666666", lw=1, ls="--")
        ax.text(TAIL + 0.01, 0.6, "tail: ratio > %.1f" % TAIL, fontsize=8, color="#444444")
        ax.set_yscale("log")
        ax.set_ylim(1.0 / len(g) * 0.8, 1.05)
        ax.set_title("%s = %s (n = %d per range)" % (col, val, len(g) // max(1, g.sensor_range.nunique())))
        style_axes(ax)
    for ax in axes[1]:
        ax.set_xlabel("Executed length / full-map A* length")
    for ax in axes[:, 0]:
        ax.set_ylabel("Share of runs with a larger penalty (log)")
    axes[0, 0].legend(frameon=False, fontsize=8)
    fig.suptitle("Distribution of the map-free penalty per stratum (top) and per height CV (bottom); markers = 95th "
                 "percentile; shaded = tail")
    fig.tight_layout()
    savefig(fig, "dstar_lite_penalty_ccdf")


def figure_tail(r):
    rows = []
    for (cv, R), g in r[r.success].groupby(["cv", "sensor_range"]):
        k = int((g.penalty > TAIL).sum())
        lo, hi = wilson(k, len(g))
        rows.append({"cv": cv, "sensor_range": R, "runs": len(g), "tail_runs": k, "tail_rate": k / len(g),
                     "ci95_low": lo, "ci95_high": hi})
    t = pd.DataFrame(rows)
    save_table(t, "dstar_lite_tail_rate", floatfmt=".4f")
    fig, ax = plt.subplots(figsize=(6.5, 4.2))
    for R in sorted(t.sensor_range.unique()):
        g = t[t.sensor_range == R]
        off = {20.0: -0.03, 40.0: 0.0, 80.0: 0.03}.get(R, 0.0)
        ax.errorbar(g.cv + off, g.tail_rate * 100, yerr=[(g.tail_rate - g.ci95_low) * 100, (g.ci95_high - g.tail_rate) * 100],
                    marker=RANGE_MARKERS[R], color=RANGE_COLOURS[R], ms=8, lw=2, capsize=3, label="sensor %g m" % R)
    ax.set_xlabel("Height CV (target)")
    ax.set_ylabel("Runs with penalty > %.1f, %% (95%% Wilson CI)" % TAIL)
    ax.set_title("Tail rate of the map-free penalty (D* Lite)")
    ax.legend(frameon=False)
    style_axes(ax)
    savefig(fig, "dstar_lite_tail_rate")
    return t


def figure_worst(r, cfg):
    """The three worst D* Lite runs (deterministic reruns of A* and D* Lite for the drawing)."""
    from ..experiments.common import get_map, get_queries
    from ..online.dstar_lite import run_map_free
    from ..planners.grid import plan_astar
    from .cities import draw_city, draw_plan
    worst = r[r.success].sort_values("penalty", ascending=False).head(3)
    fig = plt.figure(figsize=(18, 11))
    for i, (_, w) in enumerate(worst.iterrows()):
        city, mb = get_map(w.map_id, cfg)
        q = [x for x in get_queries(w.map_id, cfg) if x.query_id == w.query_id][0]
        a = plan_astar(mb, q.start, q.goal, cfg.planners)
        m = run_map_free(mb, q.start, q.goal, w.sensor_range, cfg.map_free.n_rays, q.astar_length,
                         cfg.map_free.max_path_factor)
        paths = [("full-map A* (%.0f m)" % w.astar_length, a.path_world, "#0072B2"),
                 ("D* Lite, sensor %g m (%.0f m)" % (w.sensor_range, w.length), m.path_world, "#D55E00")]
        ax = fig.add_subplot(2, 3, i + 1, projection="3d")
        draw_city(ax, city, cfg.world.ceiling_m, paths=paths, building_alpha=0.35,
                  title="%s %s (%s)\npenalty %.2f, +%.0f m, %d replans" % (
                      w.map_id, w.query_id.split("_")[-1], w.stratum, w.penalty, w.extra_m, w.replans))
        allp = np.vstack([a.path_world, m.path_world])
        pad = 40.0
        cx, cy = (allp[:, 0].min() + allp[:, 0].max()) / 2, (allp[:, 1].min() + allp[:, 1].max()) / 2
        half = max(np.ptp(allp[:, 0]), np.ptp(allp[:, 1])) / 2 + pad
        ax2 = fig.add_subplot(2, 3, i + 4)
        draw_plan(ax2, city, paths=paths, bounds=(cx - half, cx + half, cy - half, cy + half),
                  title="top view (roof heights in m; circle = start, square = goal)")
    fig.suptitle("The three worst map-free runs: executed path over the full-map A* path", y=0.99)
    fig.subplots_adjust(left=0.03, right=0.98, top=0.93, bottom=0.05, wspace=0.15, hspace=0.12)
    savefig(fig, "dstar_lite_worst_runs")
    return worst


def figure_expansions(r):
    r = r[r.success].copy()
    r["exp_ratio"] = r.expansions / r.astar_expansions
    t = r.groupby(["sensor_range", "stratum"]).agg(
        runs=("exp_ratio", "size"), dstar_expansions_median=("expansions", "median"),
        astar_expansions_median=("astar_expansions", "median"),
        ratio_median=("exp_ratio", "median"), ratio_p95=("exp_ratio", lambda s: s.quantile(0.95)),
        ratio_max=("exp_ratio", "max")).reset_index()
    save_table(t, "dstar_lite_expansions")
    fig, ax = plt.subplots(figsize=(6.5, 5))
    for R in sorted(r.sensor_range.unique()):
        g = r[r.sensor_range == R]
        ax.scatter(g.astar_expansions, g.expansions, s=10, alpha=0.4, marker=RANGE_MARKERS[R], color=RANGE_COLOURS[R],
                   label="sensor %g m (median x%.1f)" % (R, g.exp_ratio.median()))
    lim = [max(1, r.astar_expansions.min() * 0.8), r.expansions.max() * 1.2]
    for f in (1, 10, 100):
        ax.plot(lim, [lim[0] * f, lim[1] * f], color="#999999", lw=0.8, ls=":")
        ax.text(lim[0] * 1.5, lim[0] * 1.5 * f * 1.3, "x%d" % f, fontsize=8, color="#666666")
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlabel("Expansions of one full-map A* (log)")
    ax.set_ylabel("Total D* Lite expansions over the flight (log)")
    ax.set_title("Map-free planning effort vs one full-map A*")
    ax.legend(frameon=False, fontsize=8)
    style_axes(ax)
    savefig(fig, "dstar_lite_expansions")
    return t


# ------------------------------------------------------------------ logistic regression and tree

def features(r):
    return pd.DataFrame({
        "stratum_medium": (r.stratum == "medium").astype(float),
        "stratum_long": (r.stratum == "long").astype(float),
        "density (per +0.2)": r.density / 0.2,
        "mean height (per +30 m)": r.mean_h / 30.0,
        "height cv (per +0.5)": r.cv / 0.5,
        "sensor range (per +20 m)": r.sensor_range / 20.0,
        "blocked fraction (per +0.1)": r.blocked_frac / 0.1,
    }, index=r.index)


def logit_fit(X, y, groups, iters=100):
    """Logistic regression by Newton-Raphson; standard errors clustered by `groups` (each query appears at
    3 sensor ranges). Returns (beta, se_cluster, se_naive)."""
    Xm = np.column_stack([np.ones(len(X)), X.values])
    beta = np.zeros(Xm.shape[1])
    for _ in range(iters):
        p = 1.0 / (1.0 + np.exp(-Xm @ beta))
        W = p * (1 - p)
        H = Xm.T @ (Xm * W[:, None])
        step = np.linalg.solve(H, Xm.T @ (y - p))
        beta += step
        if np.max(np.abs(step)) < 1e-10:
            break
    p = 1.0 / (1.0 + np.exp(-Xm @ beta))
    H = Xm.T @ (Xm * (p * (1 - p))[:, None])
    Hinv = np.linalg.inv(H)
    se_naive = np.sqrt(np.diag(Hinv))
    sc = Xm * (y - p)[:, None]
    G = pd.DataFrame(sc).groupby(np.asarray(groups)).sum().values
    m = G.shape[0]
    meat = G.T @ G * m / (m - 1)
    se_cl = np.sqrt(np.diag(Hinv @ meat @ Hinv))
    return beta, se_cl, se_naive


def logistic(r):
    r = r[r.success].copy()
    X = features(r)
    y = (r.penalty > TAIL).astype(float).values
    beta, se, se0 = logit_fit(X, y, r.query_id.values)
    rows = []
    for n, b_, s_, s0 in zip(["intercept"] + list(X.columns), beta, se, se0):
        z = b_ / s_
        rows.append({"term": n, "odds_ratio": np.exp(b_), "ci95_low": np.exp(b_ - 1.96 * s_),
                     "ci95_high": np.exp(b_ + 1.96 * s_), "p": 2 * stats.norm.sf(abs(z)),
                     "coef": b_, "se_cluster": s_, "se_naive": s0})
    t = pd.DataFrame(rows)
    save_table(t, "dstar_lite_tail_logistic", floatfmt=".4g",
               note="**Logistic regression of P(penalty > %.1f)** on %d D* Lite runs (%d tail runs, base rate %.2f%%). "
                    "Odds ratios per the stated step; 95%% CIs from standard errors clustered by query (each query is "
                    "flown at 3 sensor ranges). Reference stratum: short." % (TAIL, len(y), int(y.sum()), 100 * y.mean()))
    fig, ax = plt.subplots(figsize=(7, 4))
    tt = t[t.term != "intercept"].iloc[::-1]
    ax.errorbar(tt.odds_ratio, range(len(tt)), xerr=[tt.odds_ratio - tt.ci95_low, tt.ci95_high - tt.odds_ratio],
                fmt="o", color="#0072B2", ms=7, capsize=3)
    ax.axvline(1.0, color="#666666", lw=1, ls="--")
    ax.set_yticks(range(len(tt)))
    ax.set_yticklabels(tt.term)
    ax.set_xscale("log")
    from matplotlib.ticker import FixedLocator, FuncFormatter, NullLocator
    ax.xaxis.set_major_locator(FixedLocator([0.1, 0.2, 0.5, 1, 2, 5, 10]))
    ax.xaxis.set_minor_locator(NullLocator())
    ax.xaxis.set_major_formatter(FuncFormatter(lambda v, _: "%g" % v))
    ax.set_xlabel("Odds ratio for penalty > %.1f (log; 95%% CI, clustered by query)" % TAIL)
    ax.set_title("What drives the map-free tail")
    style_axes(ax)
    savefig(fig, "dstar_lite_tail_logistic")
    return t, y.mean()


def tree(r):
    from sklearn.metrics import average_precision_score, precision_score, recall_score
    from sklearn.tree import DecisionTreeClassifier, plot_tree
    r = r[r.success].copy()
    X = pd.DataFrame({
        "stratum (0 short, 1 medium, 2 long)": r.stratum.map({"short": 0, "medium": 1, "long": 2}),
        "density": r.density, "mean height m": r.mean_h, "height cv": r.cv,
        "sensor range m": r.sensor_range, "blocked fraction": r.blocked_frac})
    y = (r.penalty > TAIL).astype(int).values
    groups = (r.density.astype(str) + "_" + r.mean_h.astype(str) + "_" + r.cv.astype(str)).values
    params = dict(max_depth=4, min_samples_leaf=30, class_weight="balanced", random_state=0)
    pred = np.zeros(len(y), dtype=int)
    prob = np.zeros(len(y))
    for gname in np.unique(groups):
        te = groups == gname
        m = DecisionTreeClassifier(**params).fit(X[~te], y[~te])
        pred[te] = m.predict(X[te])
        prob[te] = m.predict_proba(X[te])[:, 1]
    base = y.mean()
    res = {"runs": len(y), "tail_runs": int(y.sum()), "base_rate": base, "flagged_share": pred.mean(),
           "precision": precision_score(y, pred, zero_division=0), "recall": recall_score(y, pred, zero_division=0),
           "precision_lift_over_base": precision_score(y, pred, zero_division=0) / base,
           "average_precision": average_precision_score(y, prob),
           "average_precision_lift": average_precision_score(y, prob) / base, "cv_folds": len(np.unique(groups))}
    per = []
    for gname in np.unique(groups):
        te = groups == gname
        per.append({"city_type (density_meanh_cv)": gname, "runs": int(te.sum()), "tail_runs": int(y[te].sum()),
                    "flagged": int(pred[te].sum()), "true_positives": int((pred[te] & y[te]).sum())})
    save_table(pd.DataFrame(per), "dstar_lite_tail_tree_per_city_type")
    t = pd.DataFrame([res])
    save_table(t, "dstar_lite_tail_tree_cv", floatfmt=".4g")
    final = DecisionTreeClassifier(**params).fit(X, y)
    fig, ax = plt.subplots(figsize=(22, 9))
    plot_tree(final, feature_names=list(X.columns), class_names=["penalty <= 1.2", "penalty > 1.2"],
              filled=True, rounded=True, impurity=False, proportion=False, fontsize=7, ax=ax, precision=2)
    ax.set_title("Tail-risk tree (depth <= 4, balanced class weights, min 30 runs per leaf), fitted on all runs; "
                 "leave-one-city-type-out CV: precision %.2f, recall %.2f, base rate %.3f"
                 % (res["precision"], res["recall"], base))
    savefig(fig, "dstar_lite_tail_tree")
    imp = pd.DataFrame({"feature": X.columns, "importance": final.feature_importances_}).sort_values(
        "importance", ascending=False)
    save_table(imp, "dstar_lite_tail_tree_importance")
    return t, imp


def dstar_check():
    c = load("map_free_dstar_check")
    ok = c.check_identical.astype(bool).all()
    Checks.add("Map-free", "PASS" if ok else "FAIL",
               "D* Lite and repeated A* execute identical cell sequences on the first %d queries x 3 sensor ranges "
               "(%d rows)" % (c.query_id.nunique(), len(c)))


def run(cfg):
    d = load("map_free_agents")
    g = load("full_map_grid")
    astar = g[(g.planner == "astar") & g.success.astype(bool)].set_index("query_id")
    t = agents(d, astar)
    penalty_vs_compute(t)
    r = dstar_frame(d, astar)
    by_s, by_cv = penalty_tables(r)
    figure_penalty_vs_cv(r)
    figure_cdf(r)
    tail = figure_tail(r)
    expt = figure_expansions(r)
    worst = figure_worst(r, cfg)
    logit, base = logistic(r)
    tr, imp = tree(r)
    dstar_check()
    return {"agents": t, "by_stratum": by_s, "by_cv": by_cv, "tail": tail, "expansions": expt, "worst": worst,
            "logistic": logit, "tree": tr}
