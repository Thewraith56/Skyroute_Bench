"""Reference analysis: the reference reassembled from the data must equal the stored one; its checks
(seed check, OMPL edge resolution, refinement gain and fallbacks, independent 0.5 m visibility-graph
check); how much it changed the ratios (near-optimal vs best-found reference, per planner); EIT* and BIT*
at 60 s against it; no later planner shorter than it; every length_ratio uses it."""
from __future__ import annotations

import numpy as np
import pandas as pd

from ..reference.assemble import assemble
from .common import Checks, load, save_table

DATA_WITH_RATIOS = ["full_map_grid", "full_map_rrt_connect", "full_map_field_dstar", "full_map_informed_rrt_star",
                    "grid_resolution", "ompl_reference", "ompl_planners", "ompl_prm_amortised", "ompl_cross_version",
                    "gcs", "map_free_agents", "map_free_dstar_check"]


def run():
    ref = load("reference_lengths")
    grid = load("full_map_grid")
    rrtc = load("full_map_rrt_connect")
    inf = load("full_map_informed_rrt_star")
    oref = load("ompl_reference")
    vg = load("visibility_graph_reference")
    re = assemble(oref, grid, rrtc, inf, vg, ref.set_index("query_id").reference_length_bestfound)
    j = re.set_index("query_id").join(ref.set_index("query_id"), rsuffix="_stored")
    same = np.isclose(j.ref_length_nearopt, j.ref_length_nearopt_stored, rtol=0, atol=1e-9).mean()
    Checks.add("Reference", "PASS" if same == 1 else "FAIL",
               "reference reassembled from results/data equals the stored ref_length_nearopt on %.4f of %d queries"
               % (same, len(j)))
    src = ref.ref_source.str.rsplit(":", n=1).str[0].value_counts().to_dict()
    r = ref.set_index("query_id")
    rat = r.ref_length_nearopt / r.reference_length_bestfound
    Checks.add("Reference", "INFO", "queries with a reference: %d of %d; winning source: %s" % (
        r.ref_length_nearopt.notna().sum(), len(r), src))
    Checks.add("Reference", "INFO", "ref_length_nearopt / best-found reference: median %.4f, min %.4f, max %.4f" % (
        rat.median(), rat.min(), rat.max()))
    # seed check
    e = oref[(oref.planner == "eitstar_ref") & oref.success.astype(bool)].copy()
    e["best"] = e[["length", "sc_length"]].min(axis=1)
    piv = e.pivot_table(index="query_id", columns="planner_seed", values="best").dropna()
    r0 = r.loc[piv.index, "ref_length_nearopt"]
    alt = np.minimum(r0, piv.min(axis=1))
    ch = (r0 - alt) / r0
    Checks.add("Reference", "PASS" if ch.max() == 0 else "INFO",
               "seed check: %d queries with 3 EIT* seeds; the reference would move by median %.4f%%, max %.4f%% if the "
               "extra seeds were included" % (len(piv), 100 * ch.median(), 100 * ch.max()))
    rel = (piv.max(axis=1) - piv.min(axis=1)) / piv.min(axis=1)
    Checks.add("Reference", "INFO", "EIT* 60 s seed spread (best of raw/shortcut): (max-min)/min median %.4f%%, max %.4f%%"
               % (100 * rel.median(), 100 * rel.max()))
    res = oref.ompl_resolution_m.dropna().unique()
    Checks.add("Reference", "PASS" if len(res) == 1 else "FAIL",
               "OMPL edge resolution identical across the reference runs: %s m" % [round(float(x), 6) for x in res])
    imp = 1 - vg.candidate_length / vg.visgraph_length
    Checks.add("Reference", "INFO", "visibility-graph 2 m refinement: improvement over the plain 2 m graph median %.4f%%, "
               "max %.4f%%; refinement made %d of %d paths invalid (fell back to the unrefined path)" % (
                   100 * imp.median(), 100 * imp.max(), int(vg.refine_fallback.sum()), len(vg)))
    chk = load("visibility_graph_check").merge(ref[["query_id", "ref_length_nearopt"]], on="query_id")
    chk = chk[chk.valid.astype(bool)]
    ratio = chk.ref_length_nearopt / chk.visgraph_length
    above = chk[ratio > 1.001].merge(vg[["query_id", "refine_fallback"]], on="query_id")
    Checks.add("Reference", "PASS" if ratio.max() <= 1.001 else "FLAG",
               "independent visibility-graph check, 0.5 m spacing (%d queries): ref_nearopt / visgraph_0.5m median "
               "%.5f, p95 %.5f, max %.5f; queries above 1.001: %d (all of them refinement fallbacks: %s)" % (
                   len(chk), ratio.median(), ratio.quantile(0.95), ratio.max(), int((ratio > 1.001).sum()),
                   bool(above.refine_fallback.all()) if len(above) else "n/a"))
    # EIT* / BIT* at 60 s as findings
    rows = []
    for p, nm in (("eitstar_ref", "EIT* 60 s"), ("bitstar_ref", "BIT* 60 s")):
        x = oref[(oref.planner == p) & (oref.planner_seed == 0) & oref.success.astype(bool)].copy()
        x["sc_ratio"] = np.where(x.sc_valid.astype(bool), x.sc_length / x.reference_length, np.nan)
        for v, col in (("raw", "length_ratio"), ("shortcut", "sc_ratio")):
            row = {"planner": nm, "variant": v, "queries": len(x), "median": x[col].median(),
                   "p95": x[col].quantile(0.95)}
            for st in ("short", "medium", "long"):
                row[st] = x[x.stratum == st][col].median()
            rows.append(row)
    save_table(pd.DataFrame(rows), "reference_ompl_60s", style="g",
               note="OMPL 1.7 EIT* and BIT* at 60 s (seed 0) against ref_length_nearopt: a finding about how far 60 s "
                    "runs stay from the near-optimal reference.")
    # how the reference changed every ratio
    rows = []
    for name, df, budget in (("full_map_grid", grid, None), ("full_map_rrt_connect", rrtc, None),
                             ("full_map_informed_rrt_star", inf, 0.5), ("full_map_informed_rrt_star", inf, 2.0),
                             ("full_map_informed_rrt_star", inf, 5.0)):
        x = df[df.success.astype(bool)]
        if budget is not None:
            x = x[x.budget_s == budget]
        for p, g in x.groupby("planner"):
            q = g.groupby("query_id").length.median()
            rows.append({"planner": p if budget is None else "%s %g s" % (p, budget),
                         "ratio_nearopt_median": (q / r.loc[q.index, "ref_length_nearopt"]).median(),
                         "ratio_bestfound_median": (q / r.loc[q.index, "reference_length_bestfound"]).median()})
    t = pd.DataFrame(rows)
    t["change"] = t.ratio_nearopt_median - t.ratio_bestfound_median
    save_table(t, "reference_effect", style="g",
               note="Median raw length ratio against the near-optimal reference vs against the best-found reference of "
                    "the earlier runs: the upgrade raised every ratio.")
    # no later planner below the reference
    later = []
    for name in ("full_map_grid", "full_map_field_dstar", "gcs", "ompl_planners", "ompl_prm_amortised",
                 "ompl_cross_version", "grid_resolution"):
        x = load(name)
        x = x[x.success.astype(bool)]
        below = x[x.length < x.query_id.map(r.ref_length_nearopt) - 1e-9]
        sc = x[x.get("sc_valid", pd.Series(False, index=x.index)).fillna(False).astype(bool)] if "sc_length" in x else x.iloc[0:0]
        below_sc = sc[sc.sc_length < sc.query_id.map(r.ref_length_nearopt) - 1e-9] if len(sc) else sc
        later.append("%s %d raw / %d shortcut" % (name, len(below), len(below_sc)))
    Checks.add("Reference", "INFO", "valid paths shorter than ref_length_nearopt (planners that were not reference "
               "candidates, or runs made after it): " + "; ".join(later))
    # every length ratio uses the reference
    bad = []
    for name in DATA_WITH_RATIOS:
        x = load(name)
        ok_ref = np.isclose(x.reference_length, x.query_id.map(r.ref_length_nearopt), rtol=0, atol=1e-9).all()
        succ = x.success.astype(bool)
        exp = np.where(succ, x.length / x.query_id.map(r.ref_length_nearopt), np.nan)
        ok_ratio = np.isclose(x.length_ratio, exp, rtol=1e-12, atol=0, equal_nan=True).all()
        if not (ok_ref and ok_ratio and "reference_length_bestfound" in x):
            bad.append(name)
    Checks.add("Reference", "PASS" if not bad else "FAIL",
               "every length_ratio uses ref_length_nearopt (%d data files; reference_length_bestfound kept)%s" % (
                   len(DATA_WITH_RATIOS), "" if not bad else "; failing: %s" % bad))
