"""Path quality metrics: length, climb, descent, turning and minimum clearance to the real buildings.
The shortcut pass lives in skyroute.planners.shortcut."""
from __future__ import annotations

from typing import Dict

import numpy as np

# (planner, metric) pairs that figures and tables must flag as not directly comparable.
NOT_COMPARABLE = {
    ("astar25", "turning"): "2.5D A* climbs/descends vertically, adding 90-degree corners",
}


def path_length(path: np.ndarray) -> float:
    p = np.asarray(path, dtype=np.float64)
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0


def climb_descent(path: np.ndarray):
    dz = np.diff(np.asarray(path, dtype=np.float64)[:, 2])
    return float(dz[dz > 0].sum()), float(-dz[dz < 0].sum())


def turning(path: np.ndarray) -> float:
    """Sum of absolute angles (radians) between consecutive non-zero segments."""
    d = np.diff(np.asarray(path, dtype=np.float64), axis=0)
    n = np.linalg.norm(d, axis=1)
    d = d[n > 1e-12] / n[n > 1e-12, None]
    if len(d) < 2:
        return 0.0
    c = np.clip(np.einsum("ij,ij->i", d[:-1], d[1:]), -1.0, 1.0)
    return float(np.arccos(c).sum())


def resample(path: np.ndarray, step: float) -> np.ndarray:
    """Points along the polyline every `step` metres, always including every vertex."""
    p = np.asarray(path, dtype=np.float64)
    out = [p[:1]]
    for a, b in zip(p[:-1], p[1:]):
        L = float(np.linalg.norm(b - a))
        n = max(1, int(np.ceil(L / step)))
        t = np.arange(1, n + 1, dtype=np.float64)[:, None] / n
        out.append(a + t * (b - a))
    return np.vstack(out)


def point_box_distance(pts: np.ndarray, boxes: np.ndarray) -> np.ndarray:
    """Euclidean distance from each point (n,3) to the nearest box (m,6); 0 inside a box."""
    if len(boxes) == 0:
        return np.full(len(pts), np.inf)
    lo = boxes[None, :, :3]
    hi = boxes[None, :, 3:]
    q = pts[:, None, :]
    d = np.maximum(np.maximum(lo - q, 0.0), q - hi)
    return np.sqrt((d * d).sum(axis=2)).min(axis=1)


def min_clearance(path: np.ndarray, boxes_uninflated: np.ndarray, step: float = 0.5) -> float:
    pts = resample(path, step)
    out = np.inf
    for i in range(0, len(pts), 4096):
        out = min(out, float(point_box_distance(pts[i:i + 4096], boxes_uninflated).min()))
    return out


def path_metrics(path: np.ndarray, boxes_uninflated: np.ndarray) -> Dict[str, float]:
    c, d = climb_descent(path)
    return {"length": path_length(path), "climb": c, "descent": d,
            "turning": turning(path), "min_clearance": min_clearance(path, boxes_uninflated)}
