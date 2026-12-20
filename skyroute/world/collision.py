"""Shared collision checks. Every planner goes through these functions so effort is counted the
same way for all of them.

* segment_free_boxes: exact segment vs axis-aligned box test (slab method), numba.
  A segment is in collision only if it passes through the open interior of a box; touching a
  face, edge or corner is allowed (the boxes are already inflated by the clearance).
* line_of_sight_grid: 3D voxel traversal (Amanatides and Woo DDA), numba. Conservative: when the
  segment passes exactly through a voxel edge or corner, every voxel sharing that edge or corner
  is checked too ("supercover"), consistent with the no-corner-cutting rule of the grid planners.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass

import numba as nb
import numpy as np

_TIE = 1e-9


@dataclass
class EffortCounter:
    cell_checks: int = 0
    segment_checks: int = 0
    expansions: int = 0
    samples: int = 0

    def reset(self) -> None:
        self.cell_checks = self.segment_checks = self.expansions = self.samples = 0

    def as_dict(self) -> dict:
        return asdict(self)


# ---------------------------------------------------------------- segment vs boxes (continuous)

@nb.njit(cache=True)
def _segment_hits_box(px, py, pz, dx, dy, dz, b0, b1, b2, b3, b4, b5, eps):
    t0 = 0.0
    t1 = 1.0
    p = (px, py, pz)
    d = (dx, dy, dz)
    lo = (b0, b1, b2)
    hi = (b3, b4, b5)
    for a in range(3):
        if abs(d[a]) < 1e-15:
            # parallel to this slab: must lie strictly inside it
            if p[a] <= lo[a] + eps or p[a] >= hi[a] - eps:
                return False
        else:
            ta = (lo[a] - p[a]) / d[a]
            tb = (hi[a] - p[a]) / d[a]
            if ta > tb:
                ta, tb = tb, ta
            if ta > t0:
                t0 = ta
            if tb < t1:
                t1 = tb
            if t0 > t1:
                return False
    # overlap must have positive length (in metres) to count as entering the interior
    seg_len = (dx * dx + dy * dy + dz * dz) ** 0.5
    return (t1 - t0) * seg_len > eps


@nb.njit(cache=True)
def _segment_free_boxes_nb(p, q, boxes, eps):
    dx = q[0] - p[0]
    dy = q[1] - p[1]
    dz = q[2] - p[2]
    for i in range(boxes.shape[0]):
        if _segment_hits_box(p[0], p[1], p[2], dx, dy, dz, boxes[i, 0], boxes[i, 1], boxes[i, 2],
                             boxes[i, 3], boxes[i, 4], boxes[i, 5], eps):
            return False
    return True


def segment_free_boxes(p, q, boxes: np.ndarray, counter: EffortCounter = None,
                       eps: float = 1e-9) -> bool:
    """True if the segment p->q does not enter the interior of any box."""
    if counter is not None:
        counter.segment_checks += 1
    p = np.asarray(p, dtype=np.float64)
    q = np.asarray(q, dtype=np.float64)
    if boxes.shape[0] == 0:
        return True
    return bool(_segment_free_boxes_nb(p, q, np.ascontiguousarray(boxes, dtype=np.float64), eps))


@nb.njit(cache=True)
def _point_free_boxes_nb(p, boxes, eps):
    for i in range(boxes.shape[0]):
        if (boxes[i, 0] + eps < p[0] < boxes[i, 3] - eps and boxes[i, 1] + eps < p[1] < boxes[i, 4] - eps
                and boxes[i, 2] + eps < p[2] < boxes[i, 5] - eps):
            return False
    return True


def point_free_boxes(p, boxes: np.ndarray, counter: EffortCounter = None, eps: float = 1e-9) -> bool:
    """True if point p is not in the interior of any box. Counted as a (zero-length) segment check."""
    if counter is not None:
        counter.segment_checks += 1
    if boxes.shape[0] == 0:
        return True
    return bool(_point_free_boxes_nb(np.asarray(p, dtype=np.float64),
                                     np.ascontiguousarray(boxes, dtype=np.float64), eps))


# ---------------------------------------------------------------- voxel line of sight (DDA)

@nb.njit(cache=True)
def _occupied(grid, i, j, k):
    if i < 0 or j < 0 or k < 0 or i >= grid.shape[0] or j >= grid.shape[1] or k >= grid.shape[2]:
        return True
    return grid[i, j, k]


@nb.njit(cache=True)
def los_world_nb(p0, p1, grid, v):
    """DDA from world point p0 to world point p1. Returns (free, n_cells_checked)."""
    idx = np.empty(3, np.int64)
    step = np.zeros(3, np.int64)
    tmax = np.empty(3, np.float64)
    tdel = np.empty(3, np.float64)
    for a in range(3):
        idx[a] = np.int64(np.floor(p0[a] / v))
        d = p1[a] - p0[a]
        if d > 0:
            step[a] = 1
            tmax[a] = ((idx[a] + 1) * v - p0[a]) / d
            tdel[a] = v / d
        elif d < 0:
            step[a] = -1
            tmax[a] = (idx[a] * v - p0[a]) / d
            tdel[a] = -v / d
        else:
            tmax[a] = np.inf
            tdel[a] = np.inf
    checks = 1
    if _occupied(grid, idx[0], idx[1], idx[2]):
        return False, checks
    while True:
        tmin = min(tmax[0], min(tmax[1], tmax[2]))
        if tmin >= 1.0 - _TIE:
            break
        tied0 = tmax[0] <= tmin + _TIE
        tied1 = tmax[1] <= tmin + _TIE
        tied2 = tmax[2] <= tmin + _TIE
        n_tied = int(tied0) + int(tied1) + int(tied2)
        if n_tied > 1:
            # supercover: check every voxel reached by stepping a non-empty proper subset of the
            # tied axes (the voxels that share the crossed edge or corner)
            for mask in range(1, 7):
                m0 = (mask & 1) != 0
                m1 = (mask & 2) != 0
                m2 = (mask & 4) != 0
                if (m0 and not tied0) or (m1 and not tied1) or (m2 and not tied2):
                    continue
                if m0 == tied0 and m1 == tied1 and m2 == tied2:
                    continue  # that is the full step, checked below
                i = idx[0] + (step[0] if m0 else 0)
                j = idx[1] + (step[1] if m1 else 0)
                k = idx[2] + (step[2] if m2 else 0)
                checks += 1
                if _occupied(grid, i, j, k):
                    return False, checks
        if tied0:
            idx[0] += step[0]
            tmax[0] += tdel[0]
        if tied1:
            idx[1] += step[1]
            tmax[1] += tdel[1]
        if tied2:
            idx[2] += step[2]
            tmax[2] += tdel[2]
        checks += 1
        if _occupied(grid, idx[0], idx[1], idx[2]):
            return False, checks
    return True, checks


@nb.njit(cache=True)
def los_cells_nb(a, b, grid, v):
    """Line of sight between the centres of cells a and b. Returns (free, n_cells_checked)."""
    p0 = np.empty(3, np.float64)
    p1 = np.empty(3, np.float64)
    for i in range(3):
        p0[i] = (a[i] + 0.5) * v
        p1[i] = (b[i] + 0.5) * v
    return los_world_nb(p0, p1, grid, v)


def line_of_sight_grid(a, b, grid: np.ndarray, voxel_m: float = 1.0,
                       counter: EffortCounter = None) -> bool:
    """Line of sight between the centres of voxel cells a and b (integer indices)."""
    free, n = los_cells_nb(np.asarray(a, dtype=np.int64), np.asarray(b, dtype=np.int64),
                           grid, float(voxel_m))
    if counter is not None:
        counter.cell_checks += int(n)
    return bool(free)


def line_of_sight_world(p, q, grid: np.ndarray, voxel_m: float,
                        counter: EffortCounter = None) -> bool:
    """Line of sight between arbitrary world points on the voxel grid."""
    free, n = los_world_nb(np.asarray(p, dtype=np.float64), np.asarray(q, dtype=np.float64),
                           grid, float(voxel_m))
    if counter is not None:
        counter.cell_checks += int(n)
    return bool(free)


def cell_free(grid: np.ndarray, idx, counter: EffortCounter = None) -> bool:
    if counter is not None:
        counter.cell_checks += 1
    i, j, k = int(idx[0]), int(idx[1]), int(idx[2])
    return not bool(_occupied(grid, i, j, k))
