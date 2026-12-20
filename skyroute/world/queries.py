"""Stratified query generation, deterministic from (map id, query seed)."""
from __future__ import annotations

from dataclasses import dataclass
from typing import List

import numpy as np

from .city import rng_for
from .collision import segment_free_boxes
from ..config import Config
from ..planners.grid import plan_astar
from .maps import MapBundle, lowest_free_z, world_to_cell
from .metrics import path_length

STREET_TOP_M = 20.0
MAX_TRIES = 200_000


@dataclass
class Query:
    query_id: str
    idx: int
    start: np.ndarray
    goal: np.ndarray
    stratum: str
    straight_dist: float
    alt_diff: float          # |goal z - start z|
    blocked_frac: float      # fraction of 1 m samples of the straight segment inside inflated boxes
    max_roof_under: float    # max (uninflated) roof height under the straight segment's xy trace
    street_level: bool
    astar_length: float      # full-map A* length on the 3 m grid (used by the map-free experiments and the check)


def _segment_features(a, b, mb: MapBundle):
    L = float(np.linalg.norm(b - a))
    n = max(2, int(np.ceil(L / 1.0)) + 1)
    t = np.linspace(0.0, 1.0, n)[:, None]
    pts = a + t * (b - a)
    bx = mb.boxes_inflated
    if len(bx):
        inside = ((pts[:, None, :] > bx[None, :, :3]) & (pts[:, None, :] < bx[None, :, 3:])).all(axis=2)
        blocked = float(inside.any(axis=1).mean())
        raw = mb.city.boxes
        over = ((pts[:, None, 0] >= raw[None, :, 0]) & (pts[:, None, 0] <= raw[None, :, 3])
                & (pts[:, None, 1] >= raw[None, :, 1]) & (pts[:, None, 1] <= raw[None, :, 4]))
        roof = np.where(over, raw[None, :, 5], 0.0).max() if over.any() else 0.0
    else:
        blocked, roof = 0.0, 0.0
    return blocked, float(roof)


def generate_queries(mb: MapBundle, cfg: Config, query_seed: int = 0,
                     mb_fine: MapBundle = None) -> List[Query]:
    """cfg.queries.per_stratum queries per distance stratum; within each stratum the first
    round(street_level_fraction * per_stratum) have both endpoints at street level
    (lowest free voxel, 6 m on the 3 m grid, up to 20 m), the rest at random free altitudes up
    to the ceiling. Rejects endpoints occupied on the 3 m grid OR on the fine (2 m) grid, so the
    resolution check runs on identical queries; also rejects trivial (already free) straight
    segments and queries the full-map A* cannot solve."""
    if mb_fine is None:
        from .maps import build_maps
        mb_fine = build_maps(mb.city, cfg, cfg.grid.voxel_m_fine)
    q = cfg.queries
    map_id = mb.city.map_id
    rng = rng_for("queries", map_id, query_seed)
    z_lo = lowest_free_z(mb.floor_m, mb.voxel_m)
    z_top = mb.ceiling_m - 1e-6
    n_street = int(round(q.street_level_fraction * q.per_stratum))
    out: List[Query] = []
    idx = 0
    for stratum, (dlo, dhi) in q.strata_m.items():
        for k in range(q.per_stratum):
            street = k < n_street
            zr = (z_lo, STREET_TOP_M) if street else (z_lo, z_top)
            for _ in range(MAX_TRIES):
                a = np.array([rng.uniform(0, mb.size_xy), rng.uniform(0, mb.size_xy), rng.uniform(*zr)])
                b = np.array([rng.uniform(0, mb.size_xy), rng.uniform(0, mb.size_xy), rng.uniform(*zr)])
                d = float(np.linalg.norm(b - a))
                if not (dlo <= d < dhi):
                    continue
                ca, cb = world_to_cell(a, mb.voxel_m), world_to_cell(b, mb.voxel_m)
                if np.any(ca >= mb.grid.shape) or np.any(cb >= mb.grid.shape):
                    continue
                if mb.grid[tuple(ca)] or mb.grid[tuple(cb)]:
                    continue
                fa, fb = world_to_cell(a, mb_fine.voxel_m), world_to_cell(b, mb_fine.voxel_m)
                if (np.any(fa >= mb_fine.grid.shape) or np.any(fb >= mb_fine.grid.shape)
                        or mb_fine.grid[tuple(fa)] or mb_fine.grid[tuple(fb)]):
                    continue
                if segment_free_boxes(a, b, mb.boxes_inflated):
                    continue  # trivial
                r = plan_astar(mb, a, b, cfg.planners)
                if not r.success:
                    continue  # unsolvable (or cap hit)
                blocked, roof = _segment_features(a, b, mb)
                out.append(Query(
                    query_id="%s_q%02d" % (map_id, idx), idx=idx, start=a, goal=b, stratum=stratum,
                    straight_dist=d, alt_diff=float(abs(b[2] - a[2])), blocked_frac=blocked,
                    max_roof_under=roof, street_level=street,
                    astar_length=path_length(r.path_world)))
                idx += 1
                break
            else:
                raise RuntimeError("could not generate query %d (%s) on %s" % (idx, stratum, map_id))
    return out
