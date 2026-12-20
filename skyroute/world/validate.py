"""Validate any path against the continuous inflated boxes and the world bounds."""
from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

from .collision import EffortCounter, segment_free_boxes

_EPS = 1e-6


def validate_path(path: Optional[np.ndarray], boxes_inflated: np.ndarray, floor_m: float,
                  ceiling_m: float, size_xy: float,
                  counter: EffortCounter = None) -> Tuple[bool, str]:
    """Return (ok, fail_reason). fail_reason is "" when ok, else "invalid_path" or "no_path".

    Checks: every vertex inside [0, size_xy]^2 x [floor_m, ceiling_m], and every segment free of
    the interiors of the inflated boxes (exact slab test).
    """
    if path is None:
        return False, "no_path"
    p = np.asarray(path, dtype=np.float64)
    if p.ndim != 2 or p.shape[1] != 3 or len(p) < 2 or not np.all(np.isfinite(p)):
        return False, "invalid_path"
    if (p[:, :2].min() < -_EPS or p[:, :2].max() > size_xy + _EPS
            or p[:, 2].min() < floor_m - _EPS or p[:, 2].max() > ceiling_m + _EPS):
        return False, "invalid_path"
    for a, b in zip(p[:-1], p[1:]):
        if not segment_free_boxes(a, b, boxes_inflated, counter):
            return False, "invalid_path"
    return True, ""
