"""Clearance-matched comparison of our informed RRT* with Lazy Theta*: raw vs raw and shortcut vs shortcut
against the near-optimal reference, by stratum, with the share of queries where RRT* is shorter; plus the
check that every full-run median clearance is within 0.1 m of its target."""
from __future__ import annotations

import json

import numpy as np
import pandas as pd

from .common import Checks, data_path, load, save_table

FINAL_TOL = 0.10


def run():
    rows = load("clearance_matched")
    cal = json.load(open(data_path("clearance_matched_calibration.json")))
    tg = cal["targets"]
    ref = load("reference_lengths").set_index("query_id").ref_length_nearopt
    g = load("full_map_grid")
    ok = g[g.success.astype(bool) & (g.planner == "lazy_theta")]
    lt = ok.set_index("query_id")
    lts = ok[ok.sc_valid.astype(bool)].set_index("query_id")[["sc_length", "sc_min_clearance"]].rename(
        columns={"sc_length": "length", "sc_min_clearance": "min_clearance"})
    out, calib = [], []
    for (r_, b), x in rows.groupby(["reference", "budget_s"]):
        col = "raw_min_clearance" if r_ == "raw" else "sc_min_clearance"
        okx = x[x.success & x[col].notna()]
        med = float(okx[col].median())
        calib.append({"reference": r_, "budget_s": b, "inflation_m": float(x.inflation_m.iloc[0]),
                      "median_clearance_m": med, "target_m": tg[r_], "gap_m": med - tg[r_],
                      "within_0.1m": abs(med - tg[r_]) <= FINAL_TOL})
        lcol = "raw_length" if r_ == "raw" else "sc_length"
        other = lt if r_ == "raw" else lts
        for st in ("all", "short", "medium", "long"):
            xs = okx if st == "all" else okx[okx.stratum == st]
            pq = xs.groupby("query_id")[lcol].median()
            rr = pq / ref.loc[pq.index]
            ro = other.loc[pq.index, "length"] / ref.loc[pq.index]
            out.append({"comparison": "raw RRT* vs raw Lazy Theta*" if r_ == "raw" else
                        "RRT* + shortcut vs Lazy Theta* + shortcut",
                        "budget_s": b, "stratum": st, "queries": len(pq),
                        "skipped_endpoint_inside": int((x.fail_reason == "endpoint_inside_enlarged_boxes").sum())
                        if st == "all" else np.nan,
                        "rrt_over_ref_median": rr.median(), "lazy_theta_over_ref_median": ro.median(),
                        "rrt_over_lazy_theta_median": (pq / other.loc[pq.index, "length"]).median(),
                        "share_rrt_shorter": float((pq < other.loc[pq.index, "length"]).mean())})
    t = pd.DataFrame(out)
    c = pd.DataFrame(calib)
    save_table(t, "clearance_matched", floatfmt=".4f",
               note="Clearance-matched comparison (18 seed-0 maps x 30 queries x 3 seeds): RRT* rerun with a per-budget "
                    "box inflation calibrated so its median minimum clearance matches the Lazy Theta* variant it is "
                    "compared with; ratio = RRT* / Lazy Theta* per query (median over seeds), < 1 means RRT* is shorter.")
    save_table(c, "clearance_matched_calibration", floatfmt=".4f")
    Checks.add("Fairness", "PASS" if c["within_0.1m"].all() else "FAIL",
               "clearance-matched runs: every median clearance within 0.1 m of its target (max gap %.3f m)"
               % c.gap_m.abs().max())
    sk = t[t.stratum == "all"].skipped_endpoint_inside
    Checks.add("Fairness", "INFO", "clearance-matched runs: %d-%d queries per budget skipped (start or goal inside the "
               "enlarged boxes)" % (int(sk.min()), int(sk.max())))
    return t, c
