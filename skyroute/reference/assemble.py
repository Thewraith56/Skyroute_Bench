"""Near-optimal reference per query (ref_length_nearopt): the shortest valid candidate among
* OMPL 1.7.0 EIT* and BIT* at 60 s (seed 0), raw and after the exact shortcut pass;
* the refined 2 m visibility-graph path (edge-sliding refinement + shortcut; if refinement makes the path
  invalid, the unrefined path is used and counted);
* every path of A*, weighted A*, Lazy Theta*, 2.5D A*, RRT-Connect and our informed RRT* (every budget),
  raw and after the shortcut pass.
Every candidate was validated on exact geometry when produced. The source of the winning candidate is
stored; reference_length_bestfound (the shortest valid length of the earlier full-map runs) is kept only
for comparison."""
from __future__ import annotations

import numpy as np
import pandas as pd

CANDIDATE_GRID_PLANNERS = ("astar", "wastar", "lazy_theta", "astar25")


def candidates(df, source_prefix):
    out = []
    if not len(df):
        return out
    ok = df[df.success.astype(bool)]
    for col, tag in (("length", "raw"), ("sc_length", "shortcut")):
        if col not in ok:
            continue
        x = ok[ok[col].notna()] if col == "length" else ok[ok.get("sc_valid", False).astype(bool) & ok[col].notna()]
        for _, r in x.iterrows():
            seed = int(r.planner_seed) if pd.notna(r.planner_seed) else 0
            if str(r.planner).endswith("_ref") and seed != 0:
                continue   # extra EIT* seeds are for the seed check only
            out.append((r.query_id, float(r[col]), "%s:%s:%s" % (source_prefix, r.planner, tag)))
    return out


def assemble(ompl_ref, grid, rrt_connect, informed, visgraph, bestfound):
    """Return the reference table: query_id, ref_length_nearopt, ref_source, reference_length_bestfound."""
    cands = []
    cands += candidates(ompl_ref, "ompl17")
    cands += candidates(pd.concat([grid[grid.planner.isin(CANDIDATE_GRID_PLANNERS)], rrt_connect]), "own")
    cands += candidates(informed, "own")
    vg = visgraph[visgraph.valid.astype(bool)]
    cands += [(r.query_id, float(r.candidate_length), "visgraph2m:refined+shortcut") for _, r in vg.iterrows()]
    c = pd.DataFrame(cands, columns=["query_id", "length", "source"])
    best = c.loc[c.groupby("query_id").length.idxmin()].rename(columns={"length": "ref_length_nearopt",
                                                                        "source": "ref_source"})
    out = best.set_index("query_id").join(bestfound.rename("reference_length_bestfound"), how="outer")
    return out.reset_index()


def add_ratios(df: pd.DataFrame, ref: pd.DataFrame) -> pd.DataFrame:
    """reference_length = ref_length_nearopt; length_ratio = length / reference_length for successful runs;
    reference_length_bestfound kept for comparison."""
    r = ref.set_index("query_id")
    df = df.drop(columns=[c for c in ("reference_length", "reference_length_bestfound", "length_ratio") if c in df])
    df["reference_length_bestfound"] = df.query_id.map(r.reference_length_bestfound)
    df["reference_length"] = df.query_id.map(r.ref_length_nearopt)
    df["length_ratio"] = df["length"] / df["reference_length"]
    if "success" in df:
        df.loc[~df["success"].astype(bool), "length_ratio"] = np.nan
    return df
