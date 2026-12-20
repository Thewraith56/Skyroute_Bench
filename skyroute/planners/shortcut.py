"""The exact shortcut pass applied to every planner's path (reported next to the raw path, never mixed
into it): from each kept vertex jump to the farthest later vertex reachable by a straight segment that
is free of the inflated boxes (exact slab test), then validate the result on the exact geometry."""
from __future__ import annotations

import time

import numpy as np

from ..world.collision import EffortCounter, segment_free_boxes
from ..world.metrics import path_metrics
from ..world.validate import validate_path


def shortcut_smooth(path: np.ndarray, boxes_inflated: np.ndarray,
                    counter: EffortCounter = None) -> np.ndarray:
    """Greedy shortcutting: from each kept vertex, jump to the farthest later vertex reachable by a
    free straight segment."""
    p = np.asarray(path, dtype=np.float64)
    if len(p) <= 2:
        return p.copy()
    out = [p[0]]
    i = 0
    while i < len(p) - 1:
        j = len(p) - 1
        while j > i + 1 and not segment_free_boxes(p[i], p[j], boxes_inflated, counter):
            j -= 1
        out.append(p[j])
        i = j
    return np.array(out)


def add_shortcut(row: dict, path, mb, city):
    """Apply the exact shortcut pass to a valid raw path and record the smoothed metrics next to the
    raw ones (sc_* columns). Returns (row, shortcut_path) when the raw path was valid, else row."""
    if not row.get("success") or path is None:
        row["sc_valid"] = False
        return row
    c = EffortCounter()
    t0 = time.perf_counter()
    sm = shortcut_smooth(np.asarray(path), mb.boxes_inflated, c)
    dt = time.perf_counter() - t0
    ok, _ = validate_path(sm, mb.boxes_inflated, mb.floor_m, mb.ceiling_m, mb.size_xy)
    row["sc_valid"] = bool(ok)
    row["sc_segment_checks"] = c.segment_checks
    row["sc_wall_s"] = dt
    if ok:
        m = path_metrics(sm, city.boxes)
        row.update({"sc_" + k: v for k, v in m.items()})
    return row, sm
