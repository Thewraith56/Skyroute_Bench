"""Shared analysis helpers: data access (results/data only), table and figure writers, the
identical-query guard, Holm correction, Wilson intervals, the check log and planner labels."""
from __future__ import annotations

import os
from typing import Dict, List

import numpy as np
import pandas as pd

from ..config import REPO_ROOT

DATA = os.path.join(REPO_ROOT, "results", "data")
TABLES = os.path.join(REPO_ROOT, "results", "tables")
FIGURES = os.path.join(REPO_ROOT, "results", "figures")
TAIL = 1.2
GCS_LABEL = "GCS (Drake, Clarabel, greedy box decomposition)"
RANGE_COLOURS = {20.0: "#56B4E9", 40.0: "#0072B2", 80.0: "#6A3D9A"}
RANGE_MARKERS = {20.0: "o", 40.0: "s", 80.0: "^"}
PLANNER_STYLE = {   # key -> (label, colour)
    "own:astar": ("A*", "#0072B2"), "own:wastar": ("Weighted A* (w=1.5)", "#56B4E9"),
    "own:lazy_theta": ("Lazy Theta*", "#009E73"), "own:astar25": ("2.5D A*", "#E69F00"),
    "own:dstar_lite": ("D* Lite (map-free)", "#444444"),
}


class Paths:
    data = DATA
    tables = TABLES
    figures = FIGURES


def set_paths(data=None, tables=None, figures=None):
    if data:
        Paths.data = data
    if tables:
        Paths.tables = tables
    if figures:
        Paths.figures = figures


def load(name: str, **kw) -> pd.DataFrame:
    """Read results/data/<name>.csv.gz (or .parquet / .csv)."""
    for suffix in (".csv.gz", ".csv"):
        p = os.path.join(Paths.data, name + suffix)
        if os.path.exists(p):
            return pd.read_csv(p, low_memory=False, **kw)
    p = os.path.join(Paths.data, name + ".parquet")
    if os.path.exists(p):
        return pd.read_parquet(p)
    raise FileNotFoundError("results/data/%s.csv.gz not found" % name)


def data_path(name: str) -> str:
    return os.path.join(Paths.data, name)


def to_markdown(df, floatfmt=".3f") -> str:
    cols = list(df.columns)
    lines = ["| " + " | ".join(str(c) for c in cols) + " |", "|" + "|".join("---" for _ in cols) + "|"]
    intcols = {c for c in cols if pd.api.types.is_numeric_dtype(df[c])
               and np.all(np.isnan(df[c].astype(float)) | (df[c].astype(float) % 1 == 0))
               and c not in ("density", "cv", "mean_h", "sensor_range")}
    for _, r in df.iterrows():
        cells = []
        for c in cols:
            v = r[c]
            if isinstance(v, (float, np.floating, int, np.integer)) and c in intcols:
                cells.append("" if np.isnan(float(v)) else "%d" % int(v))
            elif c in ("density", "cv", "sensor_range", "mean_h") and isinstance(v, (float, np.floating)):
                cells.append("%g" % v)
            elif isinstance(v, (float, np.floating)):
                cells.append("" if np.isnan(v) else format(v, floatfmt))
            else:
                cells.append(str(v))
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def md_g(df, fmt="%.4g") -> str:
    """Markdown with %g-style numbers (the format of the cross-planner tables)."""
    cols = list(df.columns)
    out = ["| " + " | ".join(map(str, cols)) + " |", "|" + "|".join("---" for _ in cols) + "|"]
    for _, r in df.iterrows():
        out.append("| " + " | ".join((fmt % v) if isinstance(v, (float, np.floating)) and np.isfinite(v)
                                     else ("" if isinstance(v, float) else str(v)) for v in r.values) + " |")
    return "\n".join(out) + "\n"


def save_table(df, name, floatfmt=".3f", style="fixed", note=""):
    """results/tables/<name>.csv and .md. style = fixed (floatfmt) or g (4 significant digits)."""
    os.makedirs(Paths.tables, exist_ok=True)
    df.to_csv(os.path.join(Paths.tables, name + ".csv"), index=False)
    body = md_g(df) if style == "g" else to_markdown(df, floatfmt)
    with open(os.path.join(Paths.tables, name + ".md"), "w", encoding="utf-8") as f:
        f.write((note + "\n\n" if note else "") + body)


def savefig(fig, name, formats=("png",), dpi=150):
    import matplotlib.pyplot as plt
    os.makedirs(Paths.figures, exist_ok=True)
    for fmt in formats:
        fig.savefig(os.path.join(Paths.figures, "%s.%s" % (name, fmt)), dpi=dpi, bbox_inches="tight")
    plt.close(fig)


def style_axes(ax):
    ax.grid(True, color="#e6e6e6", lw=0.6)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)


def holm(p):
    p = np.asarray(p, dtype=float)
    o = np.argsort(p)
    m = len(p)
    adj = np.empty(m)
    run = 0.0
    for i, k in enumerate(o):
        run = max(run, (m - i) * p[k])
        adj[k] = min(1.0, run)
    return adj


def wilson(k, n, z=1.96):
    if n == 0:
        return np.nan, np.nan
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return c - h, c + h


class ComparisonError(SystemExit):
    pass


class Checks:
    """Collects every check (name, PASS / FAIL / FLAG / INFO, numbers) for results/CHECKS.md."""
    items: List[Dict] = []
    guard_log: List[str] = []

    @classmethod
    def add(cls, section: str, status: str, text: str):
        cls.items.append({"section": section, "status": status, "text": text})

    @classmethod
    def reset(cls):
        cls.items = []
        cls.guard_log = []


def check_scope(df, keys, scope, context, keycol="key"):
    """Identical-query guard: every planner in `keys` must have a row (successful or not) on every
    (map, query) pair in `scope`; the comparison then uses exactly `scope`. Fails loudly otherwise."""
    scope = set(scope)
    if not scope:
        raise ComparisonError("[%s] empty comparison scope" % context)
    bad = []
    for k in keys:
        g = df[df[keycol] == k]
        missing = scope - set(zip(g.map_id, g.query_id))
        if missing:
            bad.append("%s is missing %d of %d (map, query) pairs, e.g. %s" % (k, len(missing), len(scope),
                                                                               sorted(missing)[:3]))
    if bad:
        raise ComparisonError("IDENTICAL-QUERY CHECK FAILED [%s]:\n  " % context + "\n  ".join(bad))
    out = df[df[keycol].isin(keys) & pd.Series(list(zip(df.map_id, df.query_id)), index=df.index).isin(scope)]
    Checks.guard_log.append("%s: %d planners x %d (map, query) pairs" % (context, len(keys), len(scope)))
    return out
