from __future__ import annotations

import numpy as np
import pytest

from skyroute.world.collision import segment_free_boxes
from skyroute.config import load_config
from skyroute.world.maps import world_to_cell
from skyroute.experiments.common import get_map, get_queries
from skyroute.experiments import grid_resolution


@pytest.fixture(scope="module")
def cfg():
    return load_config()


@pytest.mark.parametrize("mid", ["d0.6_h60_cv1.0_s0", "d0.4_h30_cv0.5_s0"])
def test_queries_rules(cfg, mid):
    qs = get_queries(mid, cfg)
    _, mb = get_map(mid, cfg)
    _, mf = get_map(mid, cfg, cfg.grid.voxel_m_fine)
    assert len(qs) == 30
    for stratum, (lo, hi) in cfg.queries.strata_m.items():
        s = [q for q in qs if q.stratum == stratum]
        assert len(s) == 10 and sum(q.street_level for q in s) == 5
        assert all(lo <= q.straight_dist < hi for q in s)
    for q in qs:
        for p in (q.start, q.goal):
            assert not mb.grid[tuple(world_to_cell(p, mb.voxel_m))]
            assert not mf.grid[tuple(world_to_cell(p, mf.voxel_m))]   # free on BOTH grids
            assert 6.0 <= p[2] <= cfg.world.ceiling_m
            if q.street_level:
                assert p[2] <= 20.0
        assert not segment_free_boxes(q.start, q.goal, mb.boxes_inflated)   # non-trivial
        assert q.astar_length > q.straight_dist


def test_queries_deterministic(cfg):
    from skyroute.world.queries import generate_queries
    mid = "d0.2_h60_cv0.5_s1"
    _, mb = get_map(mid, cfg)
    a = generate_queries(mb, cfg, 0)
    b = generate_queries(mb, cfg, 0)
    assert all(np.array_equal(x.start, y.start) and np.array_equal(x.goal, y.goal) for x, y in zip(a, b))


def test_grid_resolution_maps(cfg):
    ids = grid_resolution.maps(cfg)
    assert len(ids) == 6
    assert all(m.startswith("d0.4_") and m.endswith("_s0") for m in ids)
