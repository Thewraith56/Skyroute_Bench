"""Map representations derived from a City: inflated boxes, voxel grid, 2.5D height map.

Conventions
-----------
* World frame: x, y in [0, size_xy], z in [0, ceiling]; metres.
* Voxel (i, j, k) covers [i*v, (i+1)*v) x [j*v, (j+1)*v) x [k*v, (k+1)*v); its centre is
  ((i+0.5)*v, (j+0.5)*v, (k+0.5)*v).
* Grid shape is (nx, ny, nz) with nx = ny = floor(size_xy / v) and nz = floor(ceiling / v), so
  every voxel lies inside the flyable volume's outer bounds.
* Occupancy is conservative: a voxel is occupied if it overlaps an inflated box with positive
  volume, or if any part of it is below floor_m.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .city import City
from ..config import Config

_EPS = 1e-9


def inflated_boxes(city: City, clearance: float) -> np.ndarray:
    """Grow every building box by `clearance` in x, y and on top (the bottom stays at z = 0)."""
    b = city.boxes.copy()
    if len(b):
        b[:, 0] -= clearance
        b[:, 1] -= clearance
        b[:, 3] += clearance
        b[:, 4] += clearance
        b[:, 5] += clearance
    return b


def grid_shape(size_xy: float, ceiling: float, voxel_m: float):
    n_xy = int(np.floor(size_xy / voxel_m + _EPS))
    nz = int(np.floor(ceiling / voxel_m + _EPS))
    return n_xy, n_xy, nz


def _overlap_range(lo: float, hi: float, v: float, n: int):
    """Indices i in [0, n) whose interval [i*v, (i+1)*v) overlaps (lo, hi) with positive length."""
    i0 = int(np.floor(lo / v + _EPS))
    i1 = int(np.ceil(hi / v - _EPS))  # exclusive
    return max(0, i0), min(n, i1)


def voxelize(boxes: np.ndarray, voxel_m: float, ceiling: float, size_xy: float,
             floor_m: float = 0.0) -> np.ndarray:
    """Boolean occupancy grid (nx, ny, nz); True = occupied."""
    nx, ny, nz = grid_shape(size_xy, ceiling, voxel_m)
    grid = np.zeros((nx, ny, nz), dtype=np.bool_)
    for xmin, ymin, zmin, xmax, ymax, zmax in boxes:
        i0, i1 = _overlap_range(xmin, xmax, voxel_m, nx)
        j0, j1 = _overlap_range(ymin, ymax, voxel_m, ny)
        k0, k1 = _overlap_range(zmin, zmax, voxel_m, nz)
        if i0 < i1 and j0 < j1 and k0 < k1:
            grid[i0:i1, j0:j1, k0:k1] = True
    # every voxel with any part below the floor is blocked
    k_floor = int(np.ceil(floor_m / voxel_m - _EPS))
    grid[:, :, :min(nz, k_floor)] = True
    return grid


def height_map(boxes: np.ndarray, voxel_m: float, size_xy: float) -> np.ndarray:
    """2D array (nx, ny) of the max inflated roof height over each cell (0 where no building)."""
    nx = int(np.floor(size_xy / voxel_m + _EPS))
    hm = np.zeros((nx, nx), dtype=np.float64)
    for xmin, ymin, zmin, xmax, ymax, zmax in boxes:
        i0, i1 = _overlap_range(xmin, xmax, voxel_m, nx)
        j0, j1 = _overlap_range(ymin, ymax, voxel_m, nx)
        if i0 < i1 and j0 < j1:
            np.maximum(hm[i0:i1, j0:j1], zmax, out=hm[i0:i1, j0:j1])
    return hm


def world_to_cell(p, voxel_m: float) -> np.ndarray:
    """World point(s) (..., D) -> integer cell index(es) (..., D) by flooring."""
    return np.floor(np.asarray(p, dtype=np.float64) / voxel_m).astype(np.int64)


def cell_to_world(idx, voxel_m: float) -> np.ndarray:
    """Cell index(es) (..., D) -> world coordinates of the cell centre(s)."""
    return (np.asarray(idx, dtype=np.float64) + 0.5) * voxel_m


def lowest_free_z(floor_m: float, voxel_m: float) -> float:
    """Bottom of the lowest voxel layer that is not blocked by the floor rule (6 m on a 3 m grid).

    The query generator samples street-level altitudes from here upward (up to 20 m).
    """
    return int(np.ceil(floor_m / voxel_m - _EPS)) * voxel_m


def in_bounds(idx, shape) -> bool:
    idx = np.asarray(idx)
    return bool(np.all(idx >= 0) and np.all(idx < np.asarray(shape[: len(idx)])))


@dataclass
class MapBundle:
    """Everything a planner may need for one city at one resolution."""
    city: City
    boxes_inflated: np.ndarray
    voxel_m: float
    grid: np.ndarray
    hmap: np.ndarray
    floor_m: float
    ceiling_m: float
    size_xy: float


def build_maps(city: City, cfg: Config, voxel_m: float = None) -> MapBundle:
    w = cfg.world
    v = float(voxel_m if voxel_m is not None else cfg.grid.voxel_m)
    boxes = inflated_boxes(city, w.clearance_m)
    return MapBundle(
        city=city,
        boxes_inflated=boxes,
        voxel_m=v,
        grid=voxelize(boxes, v, w.ceiling_m, w.size_xy_m, w.floor_m),
        hmap=height_map(boxes, v, w.size_xy_m),
        floor_m=w.floor_m,
        ceiling_m=w.ceiling_m,
        size_xy=w.size_xy_m,
    )
