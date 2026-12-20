"""`skyroute merge`: turn the raw per-shard output (results/raw/<experiment>/shard_K/, or output zips copied
zips) into results/data/<experiment>.csv.gz, with expected-row and duplicate checks; then assemble the
near-optimal reference (when its candidates are present) and set reference_length / length_ratio of every
data file to ref_length_nearopt (reference_length_bestfound kept for comparison)."""
from __future__ import annotations

import glob
import io
import os
import re
import zipfile

import numpy as np
import pandas as pd

from ..config import REPO_ROOT, load_config
from ..reference.assemble import add_ratios, assemble

KEY = ["map_id", "query_id", "impl", "planner", "planner_seed", "budget_s", "sensor_range", "budget_mode"]
PAT = re.compile(r"(?:^|/)results/raw/([a-z0-9_]+)/shard_(\d+)/(.+\.(?:csv|npz|txt|json))$")


def import_zips(folders, root):
    """Unpack output zips from other machines (paths results/raw/<experiment>/shard_K/...) into <root>/raw/; refuses to
    overwrite a file whose contents differ."""
    zips = sorted(z for f in folders for z in glob.glob(os.path.join(f, "**", "*.zip"), recursive=True))
    conflicts = []
    for zp in zips:
        with zipfile.ZipFile(zp) as z:
            for n in z.namelist():
                m = PAT.search(n.replace("\\", "/"))
                if not m:
                    continue
                exp, shard, rel = m.group(1), int(m.group(2)), m.group(3)
                dst = os.path.join(root, "raw", exp, "shard_%d" % shard, rel)
                os.makedirs(os.path.dirname(dst), exist_ok=True)
                data = z.read(n)
                if os.path.exists(dst):
                    if open(dst, "rb").read() != data:
                        conflicts.append(dst)
                    continue
                with open(dst + ".tmp", "wb") as f:
                    f.write(data)
                os.replace(dst + ".tmp", dst)
        print("imported", os.path.relpath(zp))
    if conflicts:
        print("CONFLICTS (existing files differ, not overwritten):\n  " + "\n  ".join(conflicts))
    return conflicts


def _keyframe(df):
    k = df.reindex(columns=KEY).copy()
    k["planner_seed"] = k["planner_seed"].astype(float)
    for c in ("budget_s", "sensor_range"):
        k[c] = k[c].astype(float).round(6).fillna(-1.0)
    k["impl"] = k["impl"].fillna("own")
    k["budget_mode"] = k["budget_mode"].astype(object).where(k["budget_mode"].notna(), "").astype(str)
    return k


def merge_experiment(name, cfg, root, out_dir):
    from .. import experiments as ex
    files = sorted(glob.glob(os.path.join(root, "raw", name, "shard_*", "d*.csv")))
    if not files:
        print("%-28s no raw files" % name)
        return None
    df = pd.concat([pd.read_csv(f, low_memory=False) for f in files], ignore_index=True)
    mod = ex.get(name)
    if name in ("clearance_matched", "visibility_graph_reference", "informed_rrt_star_replay"):
        msg = "%-28s rows %7d (custom layout, no key check)" % (name, len(df))
    else:
        exp = pd.DataFrame([tuple(k) for k in mod.expected_keys(cfg)], columns=KEY)
        got, e = _keyframe(df), _keyframe(exp)
        dup = got.duplicated(keep=False)
        mrg = e.merge(got.drop_duplicates(), how="left", on=KEY, indicator=True)
        miss = int((mrg["_merge"] == "left_only").sum())
        fails = int((~df["success"].astype(bool)).sum())
        msg = "%-28s rows %7d expected %7d missing %5d duplicated %4d failed runs %5d" % (
            name, len(df), len(exp), miss, int(dup.sum()), fails)
    print(msg, flush=True)
    os.makedirs(out_dir, exist_ok=True)
    df.to_csv(os.path.join(out_dir, name + ".csv.gz"), index=False,
              compression={"method": "gzip", "compresslevel": 9, "mtime": 0})
    curves = sorted(glob.glob(os.path.join(root, "raw", name, "shard_*", "curves_d*.csv")))
    if curves:
        pd.concat([pd.read_csv(f) for f in curves], ignore_index=True).to_csv(
            os.path.join(out_dir, name + "_curves.csv.gz"), index=False, compression="gzip")
    return df


def run(root=None, folders=None, cfg_path=None):
    cfg = load_config(cfg_path)
    root = root or os.path.join(REPO_ROOT, "results")
    out = os.path.join(root, "data")
    if folders:
        import_zips(folders, root)
    from .. import experiments as ex
    merged = {n: merge_experiment(n, cfg, root, out) for n in ex.EXPERIMENTS}
    ref_path = os.path.join(out, "reference_lengths.csv.gz")
    need = ("ompl_reference", "full_map_grid", "full_map_rrt_connect", "full_map_informed_rrt_star",
            "visibility_graph_reference")
    if all(merged.get(n) is not None for n in need):
        bestfound = pd.concat([merged[n] for n in ("full_map_grid", "full_map_rrt_connect", "full_map_informed_rrt_star")])
        bestfound = bestfound[bestfound.success.astype(bool)].groupby("query_id").length.min()
        if os.path.exists(ref_path):   # keep the best-found reference of the published runs
            bestfound = pd.read_csv(ref_path).set_index("query_id").reference_length_bestfound
        ref = assemble(merged["ompl_reference"], merged["full_map_grid"], merged["full_map_rrt_connect"],
                       merged["full_map_informed_rrt_star"], merged["visibility_graph_reference"], bestfound)
        ref.to_csv(ref_path, index=False, compression="gzip")
        print("reference assembled for %d queries" % ref.ref_length_nearopt.notna().sum())
    if os.path.exists(ref_path):
        ref = pd.read_csv(ref_path)
        for n, df in merged.items():
            if df is not None and "length" in df and "query_id" in df and n not in ("clearance_matched",
                                                                                   "visibility_graph_reference"):
                add_ratios(df, ref).to_csv(os.path.join(out, n + ".csv.gz"), index=False, compression="gzip")
    return 0
