"""Full-map comparison across every planner: T1 (all planners, raw and shortcut, by stratum and by city
type) behind the identical-query guard, paired Wilcoxon + Holm for the main pairs, best planner per
city type (ties within 0.1%), the quality-vs-effort figure and the anytime-by-checks figure."""
from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from scipy.stats import wilcoxon  # noqa: E402

from .common import GCS_LABEL, Checks, holm, load, save_table, savefig  # noqa: E402

TIE = 0.001
OWN = {"astar": "A*", "wastar": "Weighted A*", "lazy_theta": "Lazy Theta*", "astar25": "2.5D A*",
       "theta": "Theta*", "ara": "ARA*", "jps3d": "JPS-3D", "field_dstar": "Field D*",
       "field_dstar_climb": "Field D* (climb cost)", "rrt_connect": "RRT-Connect", "gcs": GCS_LABEL}
OMPL = {"rrtstar_ompl17": "RRT*", "informedrrtstar_ompl17": "Informed RRT*", "bitstar_ompl17": "BIT*",
        "abitstar_ompl17": "ABIT*", "aitstar_ompl17": "AIT*", "eitstar_ompl17": "EIT*", "rrt_ompl17": "RRT",
        "prmstar_ompl17": "PRM*", "lazyprmstar_ompl17": "LazyPRM*", "fmt_ompl17": "FMT*",
        "prmstar_amortised_ompl17": "PRM* amortised", "lazyprmstar_amortised_ompl17": "LazyPRM* roadmap reuse"}
KEEP = ["map_id", "query_id", "stratum", "density", "mean_h", "cv", "planner", "planner_seed", "budget_s",
        "success", "length", "length_ratio", "sc_valid", "sc_length", "climb", "sc_climb", "reference_length",
        "expansions", "cell_checks", "segment_checks", "state_checks", "wall_s"]


def _keep(x):
    return x[[c for c in KEEP if c in x.columns]].copy()


def load_runs():
    """All full-map runs with a planner label `key` and a `family`."""
    parts = []
    for name in ("full_map_grid", "full_map_rrt_connect", "full_map_field_dstar"):
        x = _keep(load(name))
        x["key"] = x.planner.map(OWN)
        x["family"] = np.where(x.planner == "rrt_connect", "own_sampling", "own_grid")
        parts.append(x)
    g = _keep(load("gcs"))
    g["key"] = GCS_LABEL
    g["family"] = "gcs"
    parts.append(g)
    a = _keep(load("full_map_informed_rrt_star"))
    a["key"] = a.budget_s.map(lambda b: "Our informed RRT* %g s" % b)
    a["family"] = "own_sampling"
    parts.append(a)
    for name in ("ompl_planners", "ompl_prm_amortised"):
        x = load(name)
        x = _keep(x[x.budget_mode == "time"])
        x["key"] = [("OMPL %s %g s" % (OMPL[p], b)) for p, b in zip(x.planner, x.budget_s)]
        x["family"] = "ompl"
        parts.append(x)
    r = _keep(load("ompl_reference"))
    r = r[r.planner_seed == 0]
    r["key"] = r.planner.map({"eitstar_ref": "OMPL EIT* 60 s", "bitstar_ref": "OMPL BIT* 60 s"})
    r["family"] = "ompl"
    parts.append(r)
    d = pd.concat(parts, ignore_index=True)
    d["success"] = d.success.astype(bool)
    d["sc_ok"] = d.success & d.sc_valid.fillna(False).astype(bool)
    d["sc_ratio"] = np.where(d.sc_ok, d.sc_length / d.reference_length, np.nan)
    d["city"] = ["d%.1f h%d cv%.1f" % (a_, b_, c_) for a_, b_, c_ in zip(d.density, d.mean_h, d.cv)]
    return d


def per_query(d, cols=("length", "length_ratio", "sc_length", "sc_ratio", "climb", "sc_climb")):
    """Median over seeds per (key, query); success share per query."""
    agg = {c: (c, "median") for c in cols}
    agg["success"] = ("success", "mean")
    agg["stratum"] = ("stratum", "first")
    agg["city"] = ("city", "first")
    agg["family"] = ("family", "first")
    return d.groupby(["key", "query_id"]).agg(**agg).reset_index()


def guard(d):
    """Identical-query guard: every planner key must have rows for exactly the same query set."""
    qsets = d.groupby("key").query_id.apply(lambda s: frozenset(s))
    ref = max(qsets, key=len)
    bad = {k: len(ref - v) for k, v in qsets.items() if v != ref}
    Checks.add("Fairness", "PASS" if not bad else "FAIL",
               "identical-query guard: every planner (%d planner/budget rows) covers the same %d queries%s" % (
                   len(qsets), len(ref), "" if not bad else "; missing per planner: %s" % bad))
    if bad:
        raise SystemExit("identical-query guard failed: %s" % bad)


def t1(pq, d):
    rows = []
    fam_order = {"own_grid": 0, "gcs": 1, "own_sampling": 2, "ompl": 3}
    for k, g in pq.groupby("key"):
        r = {"planner": k, "family": g.family.iloc[0], "queries": len(g), "success": d[d.key == k].success.mean()}
        ok = g[g.success > 0]
        r["raw_median"] = ok.length_ratio.median()
        r["raw_iqr"] = "%.4f-%.4f" % (ok.length_ratio.quantile(0.25), ok.length_ratio.quantile(0.75))
        r["shortcut_median"] = ok.sc_ratio.median()
        r["shortcut_iqr"] = "%.4f-%.4f" % (ok.sc_ratio.quantile(0.25), ok.sc_ratio.quantile(0.75))
        for st in ("short", "medium", "long"):
            r["raw_%s" % st] = ok[ok.stratum == st].length_ratio.median()
        for st in ("short", "medium", "long"):
            r["shortcut_%s" % st] = ok[ok.stratum == st].sc_ratio.median()
        rows.append(r)
    t = pd.DataFrame(rows)
    t["_o"] = t.family.map(fam_order)
    t = t.sort_values(["_o", "raw_median"]).drop(columns="_o")
    save_table(t, "t1_all_planners", style="g",
               note="T1. Every full-map planner against ref_length_nearopt; raw and shortcut (the exact shortcut "
                    "pass) as separate columns; sampling planners: median over seeds per query.")
    for var, col in (("raw", "length_ratio"), ("shortcut", "sc_ratio")):
        c = pq[pq.success > 0].pivot_table(index="key", columns="city", values=col, aggfunc="median")
        c = c.reindex(t.planner).reset_index().rename(columns={"key": "planner"})
        save_table(c, "t1_by_city_%s" % var, style="g")
    return t


def tests(pq, reverse_runs):
    """Paired Wilcoxon signed-rank tests (two-sided) with Holm correction."""
    res = []

    def pair(name, a, b, note):
        j = pd.concat([a.rename("a"), b.rename("b")], axis=1).dropna()
        if len(j) < 10:
            return
        st = wilcoxon(j.a, j.b, zero_method="wilcox")
        res.append({"comparison": name, "n_pairs": len(j), "median_a_over_b": float((j.a / j.b).median()),
                    "share_a_shorter": float((j.a < j.b - 1e-12).mean()), "p_raw": float(st.pvalue), "note": note})

    v = pq.set_index(["key", "query_id"])
    L = lambda k, c="length": v.loc[k][c] if k in v.index.get_level_values(0) else pd.Series(dtype=float)  # noqa: E731
    pair("Lazy Theta* vs A* (raw lengths)", L("Lazy Theta*"), L("A*"), "all 1,620 queries")
    for b in (0.5, 2.0, 5.0):
        pair("Lazy Theta* + shortcut vs our informed RRT* %g s + shortcut (standard inflation)" % b,
             L("Lazy Theta*", "sc_length"), L("Our informed RRT* %g s" % b, "sc_length"), "all 1,620 queries")
    cm = load("clearance_matched")
    cm = cm[(cm.reference == "shortcut") & cm.sc_valid.fillna(False).astype(bool)]
    for b in (0.5, 2.0, 5.0):
        rrt = cm[cm.budget_s == b].groupby("query_id").sc_length.median()
        pair("Lazy Theta* + shortcut vs our informed RRT* %g s + shortcut (matched clearance)" % b,
             L("Lazy Theta*", "sc_length").reindex(rrt.index), rrt,
             "18 seed-0 maps x 30 queries; RRT* box inflation calibrated so its median clearance matches")
    rv = reverse_runs[np.isfinite(reverse_runs.ompl_length) & np.isfinite(reverse_runs.ours_length_at_checks)]
    for p, nm in (("bitstar_ompl17", "BIT*"), ("abitstar_ompl17", "ABIT*"), ("aitstar_ompl17", "AIT*"),
                  ("eitstar_ompl17", "EIT*")):
        x = rv[(rv.planner == p) & (rv.budget_s == 5.0)].groupby("query_id")[["ompl_length", "ours_length_at_checks"]].median()
        pair("OMPL %s 5 s vs our informed RRT* at the same state checks (raw)" % nm, x.ompl_length,
             x.ours_length_at_checks, "reverse match; queries where both had a path")
    t = pd.DataFrame(res)
    t["p_holm"] = holm(t.p_raw.values)
    t["significant_0.05"] = t.p_holm < 0.05
    save_table(t, "wilcoxon_holm", style="g",
               note="Paired Wilcoxon signed-rank tests (two-sided) with Holm correction over the main pairs. "
                    "Statistical significance is not practical relevance: see median_a_over_b.")
    Checks.add("Statistics", "INFO", "paired Wilcoxon signed-rank + Holm over %d comparisons: %d significant at 0.05"
               % (len(t), int(t["significant_0.05"].sum())))
    return t


def best_per_city(pq):
    """Own-code planners (grid, Field D*, GCS, RRT-Connect, our RRT* 5 s); tied winners within 0.1%."""
    keys = [k for k in pq.key.unique() if not k.startswith("OMPL") and not (k.startswith("Our informed RRT*")
                                                                         and not k.endswith(" 5 s"))]
    out = {}
    for var, col in (("raw", "length_ratio"), ("shortcut", "sc_ratio")):
        x = pq[pq.key.isin(keys) & (pq.success > 0)]
        piv = x.pivot_table(index=["city", "query_id"], columns="key", values=col).dropna()
        rows = []
        for city, g in piv.groupby(level="city"):
            med = g.median().sort_values()
            tied = [k for k in med.index if med[k] <= med.iloc[0] * (1 + TIE) + 1e-12]
            ru = [k for k in med.index if k not in tied]
            rows.append({"city type": city, "queries": len(g), "winners (within 0.1%)": ", ".join(tied),
                         "best_median_ratio": med.iloc[0], "next_planner": ru[0] if ru else "",
                         "next_median_ratio": med[ru[0]] if ru else np.nan})
        t = pd.DataFrame(rows)
        save_table(t, "best_per_city_%s" % var, style="g",
                   note="Best own-code planner per city type, %s vs %s; planners within 0.1%% of the best median "
                        "ratio are tied winners. OMPL is left out (its time budgets are dominated by Python-binding "
                        "overhead)." % (var, var))
        out[var] = t
    return out


def quality_vs_effort(d, pq):
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.8))
    g = d[(d.family.isin(["own_grid"])) & d.success]
    s = g.groupby("key").agg(e=("expansions", "median"), r=("length_ratio", "median"))
    ax[0].scatter(s.e, s.r, s=30, color="#2a6f97")
    for k, r in s.iterrows():
        ax[0].annotate(k, (r.e, r.r), fontsize=7, xytext=(3, 3), textcoords="offset points")
    ax[0].set_xscale("log")
    ax[0].set_xlabel("median node expansions (own code, 3 m grid)")
    ax[0].set_ylabel("median length / ref_length_nearopt (raw)")
    ax[0].set_title("Own-code grid planners")
    g = d[(d.family == "own_sampling") & d.success]
    s = g.groupby("key").agg(e=("segment_checks", "median"), r=("length_ratio", "median"))
    ax[1].scatter(s.e, s.r, s=30, color="#bc4749")
    for k, r in s.iterrows():
        ax[1].annotate(k.replace("Our informed ", ""), (r.e, r.r), fontsize=7, xytext=(3, 3), textcoords="offset points")
    ax[1].set_xscale("log")
    ax[1].set_xlabel("median exact segment checks (own code)")
    ax[1].set_title("Own-code sampling planners")
    g = d[(d.family == "ompl") & d.success & d.state_checks.notna() & ~d.key.str.contains("60 s")]
    g = g.assign(base=g.key.str.replace(r" [0-9.]+ s$", "", regex=True))
    cols = plt.cm.tab20(np.linspace(0, 1, 20))
    for i, (base, x) in enumerate(g.groupby("base")):
        s = x.groupby("budget_s").agg(e=("state_checks", "median"), r=("length_ratio", "median"))
        ax[2].plot(s.e, s.r, marker="o", lw=1.2, ms=4, color=cols[(2 * i) % 20 if i < 10 else (2 * i + 1) % 20],
                   label=base.replace("OMPL ", ""))
    tg = load("informed_rrt_star_replay_targets").groupby("budget_s").eq_state_checks_median.median()
    own = pq[pq.key.str.startswith("Our informed RRT*") & (pq.success > 0)]
    own_r = own.groupby(own.key.str.extract(r"([0-9.]+) s$")[0].astype(float)).length_ratio.median()
    ax[2].plot(tg.reindex(own_r.index).values, own_r.values, marker="s", color="k", lw=2, label="our informed RRT*")
    ax[2].set_xscale("log")
    ax[2].set_xlabel("median state checks (OMPL; ours: OMPL-equivalent)")
    ax[2].set_title("OMPL 1.7 planners at 0.5 / 2 / 5 s")
    ax[2].legend(fontsize=6, ncol=2)
    for a in ax:
        a.grid(alpha=0.3)
    fig.suptitle("Quality vs effort (separate panels: effort units differ; no wall-clock comparison across "
                 "implementations; GCS has no comparable effort counter and is not shown)", fontsize=10)
    fig.tight_layout()
    savefig(fig, "quality_vs_effort")


def replay_curves():
    """{(query_id, seed): {"eq", "best", "eqmax"}} from results/data/informed_rrt_star_replay_curves.npz."""
    from .common import data_path
    out = {}
    with np.load(data_path("informed_rrt_star_replay_curves.npz")) as z:
        for k in z.files:
            qid, seed, kind = k.rsplit("|", 2)
            out.setdefault((qid, int(seed)), {})[kind] = z[k]
    return out


def anytime_curves(d, curves):
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.8))
    ref = load("reference_lengths").set_index("query_id").ref_length_nearopt
    grid = np.logspace(4, np.log10(3e6), 40)
    vals = []
    for (q, _s), c in sorted(curves.items()):
        eq, best = c["eq"], c["best"]
        idx = np.searchsorted(eq, grid, side="right") - 1
        v = np.where(idx >= 0, best[np.clip(idx, 0, None)] / ref[q], np.nan)
        v[grid > c["eqmax"][0]] = np.nan
        vals.append(v)
    V = np.array(vals)
    med = np.array([np.nanmedian(c) if np.isfinite(c).sum() > 0.5 * len(c) else np.nan for c in V.T])
    ax[0].plot(grid, med, color="k", lw=2, label="our informed RRT* (median where >50% solved)")
    g = d[(d.family == "ompl") & d.success & d.state_checks.notna() & ~d.key.str.contains("60 s")]
    g = g.assign(base=g.key.str.replace(r" [0-9.]+ s$", "", regex=True))
    for base in ("OMPL RRT*", "OMPL Informed RRT*", "OMPL BIT*", "OMPL ABIT*", "OMPL AIT*", "OMPL EIT*"):
        x = g[g.base == base]
        s = x.groupby("budget_s").agg(e=("state_checks", "median"), r=("length_ratio", "median"))
        ax[0].plot(s.e, s.r, marker="o", lw=1.2, label=base + " (0.5/2/5 s)")
    ax[0].set_xscale("log")
    ax[0].set_xlabel("state checks (OMPL) / OMPL-equivalent state checks (ours)")
    ax[0].set_ylabel("median length / ref_length_nearopt (raw)")
    ax[0].set_title("Anytime quality by collision checks")
    ax[0].legend(fontsize=7)
    c = load("full_map_grid_ara_log")
    c["eps_i"] = c.groupby(["query_id"]).cumcount()
    c["r"] = c.best_length / c.query_id.map(ref)
    s = c.groupby("eps_i").agg(e=("segment_checks", "median"), r=("r", "median"))
    ax[1].plot(s.e, s.r, marker="o", color="#2a6f97")
    for i, (e_, r_) in enumerate(zip(s.e, s.r)):
        ax[1].annotate("eps %.1f" % (3.0 - 0.5 * i), (e_, r_), fontsize=7, xytext=(3, 3), textcoords="offset points")
    ax[1].set_xscale("log")
    ax[1].set_xlabel("cumulative node expansions (own code)")
    ax[1].set_title("ARA* (epsilon 3.0 to 1.0)")
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    savefig(fig, "anytime_by_checks")


def run(reverse_runs, curves):
    d = load_runs()
    guard(d)
    pq = per_query(d)
    T = t1(pq, d)
    W = tests(pq, reverse_runs)
    B = best_per_city(pq)
    quality_vs_effort(d, pq)
    anytime_curves(d, curves)
    return {"t1": T, "wilcoxon": W, "best": B, "runs": d, "per_query": pq}
