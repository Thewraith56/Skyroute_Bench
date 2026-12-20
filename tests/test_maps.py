from __future__ import annotations

import numpy as np
import pytest

from skyroute.world.city import generate_city_from_id
from skyroute.config import load_config
from skyroute.world.maps import (build_maps, cell_to_world, grid_shape, height_map, inflated_boxes,
                        voxelize, world_to_cell)


@pytest.fixture(scope="module")
def cfg():
    return load_config()


def test_world_cell_roundtrip():
    rng = np.random.default_rng(0)
    for v in (3.0, 2.0):
        idx = rng.integers(0, 100, size=(500, 3))
        assert np.array_equal(world_to_cell(cell_to_world(idx, v), v), idx)
        p = rng.uniform(0, 300, size=(500, 3))
        c = world_to_cell(p, v)
        lo = c * v
        assert np.all(lo <= p) and np.all(p < lo + v)


def test_grid_shape(cfg):
    assert grid_shape(300, 120, 3.0) == (100, 100, 40)
    assert grid_shape(300, 120, 2.0) == (150, 150, 60)


def test_inflation(cfg):
    c = generate_city_from_id("d0.4_h60_cv0.5_s0", cfg)
    b = inflated_boxes(c, 2.0)
    assert np.allclose(b[:, [0, 1]], c.boxes[:, [0, 1]] - 2.0)
    assert np.allclose(b[:, [3, 4, 5]], c.boxes[:, [3, 4, 5]] + 2.0)
    assert np.all(b[:, 2] == 0.0)


def test_voxelize_single_box_exact():
    # box exactly on voxel boundaries -> exactly the covered voxels
    boxes = np.array([[3.0, 6.0, 0.0, 9.0, 12.0, 9.0]])
    g = voxelize(boxes, 3.0, 30.0, 30.0, floor_m=0.0)
    expect = np.zeros_like(g)
    expect[1:3, 2:4, 0:3] = True
    assert np.array_equal(g, expect)
    # slightly bigger box -> conservatively grows by one voxel on each touched side
    boxes = np.array([[2.9, 6.0, 0.0, 9.1, 12.0, 9.1]])
    g = voxelize(boxes, 3.0, 30.0, 30.0, floor_m=0.0)
    expect = np.zeros_like(g)
    expect[0:4, 2:4, 0:4] = True
    assert np.array_equal(g, expect)


def test_floor_blocked(cfg):
    g = voxelize(np.zeros((0, 6)), 3.0, 120.0, 300.0, floor_m=5.0)
    assert g[:, :, :2].all() and not g[:, :, 2:].any()   # voxel 1 spans 3-6 m, touches below 5 m
    g = voxelize(np.zeros((0, 6)), 2.0, 120.0, 300.0, floor_m=5.0)
    assert g[:, :, :3].all() and not g[:, :, 3:].any()   # voxel 2 spans 4-6 m


def test_voxelize_conservative_dense_sampling(cfg):
    """Every point inside an inflated box lies in an occupied voxel."""
    for mid in ("d0.6_h60_cv1.0_s0", "d0.4_h30_cv0.5_s1"):
        c = generate_city_from_id(mid, cfg)
        mb = build_maps(c, cfg)
        rng = np.random.default_rng(1)
        for b in mb.boxes_inflated:
            p = rng.uniform(b[:3], np.minimum(b[3:], [300 - 1e-6, 300 - 1e-6, 120 - 1e-6]), size=(200, 3))
            p = p[(p >= 0).all(axis=1)]
            idx = world_to_cell(p, mb.voxel_m)
            assert mb.grid[idx[:, 0], idx[:, 1], idx[:, 2]].all()


def test_height_map_matches_grid(cfg):
    c = generate_city_from_id("d0.6_h60_cv1.0_s0", cfg)
    mb = build_maps(c, cfg)
    hm = height_map(mb.boxes_inflated, mb.voxel_m, mb.size_xy)
    assert np.array_equal(hm, mb.hmap)
    # a column is occupied above the floor iff its roof height is > floor
    k_floor = 2
    col_occ = mb.grid[:, :, k_floor:].any(axis=2)
    assert np.array_equal(col_occ, hm > k_floor * mb.voxel_m)
