from __future__ import annotations

import numpy as np
import pytest

from skyroute.config import load_config
from skyroute.online.dstar_lite import fibonacci_sphere, run_map_free
from skyroute.world.metrics import path_length
from skyroute.experiments.common import get_map, get_queries
from skyroute.experiments.map_free_dstar_check import check_items
from skyroute.world.validate import validate_path


@pytest.fixture(scope="module")
def cfg():
    return load_config()


def test_fibonacci_sphere():
    d = fibonacci_sphere(512)
    assert d.shape == (512, 3)
    assert np.allclose(np.linalg.norm(d, axis=1), 1.0)
    assert abs(d[:, 2].mean()) < 1e-2          # roughly uniform


def test_dstar_reaches_goal_and_validates(cfg):
    mid = "d0.6_h60_cv1.0_s0"
    _, mb = get_map(mid, cfg)
    for q in get_queries(mid, cfg)[:6]:
        for R in cfg.map_free.sensor_ranges_m:
            r = run_map_free(mb, q.start, q.goal, R, cfg.map_free.n_rays, q.astar_length,
                             cfg.map_free.max_path_factor)
            if r.success:
                assert validate_path(r.path_world, mb.boxes_inflated, mb.floor_m, mb.ceiling_m,
                                     mb.size_xy)[0]
                assert path_length(r.path_world) == pytest.approx(r.executed_length, rel=1e-9)
                assert r.executed_length >= q.astar_length - 1e-6
                assert r.unsensed_blocks == 0
            else:
                assert r.fail_reason == "exceeded_max_path_factor"


def test_dstar_lite_equals_repeated_astar(cfg):
    """Gate: on the identity-check queries D* Lite and A* replanning from scratch execute the same
    cell sequence (all sensor ranges)."""
    n = 0
    for mid, qidx in check_items(cfg):
        _, mb = get_map(mid, cfg)
        q = get_queries(mid, cfg)[qidx]
        for R in cfg.map_free.sensor_ranges_m:
            a = run_map_free(mb, q.start, q.goal, R, cfg.map_free.n_rays, q.astar_length,
                             cfg.map_free.max_path_factor, method="dstar")
            b = run_map_free(mb, q.start, q.goal, R, cfg.map_free.n_rays, q.astar_length,
                             cfg.map_free.max_path_factor, method="astar")
            assert a.success == b.success and a.fail_reason == b.fail_reason
            assert np.array_equal(a.cells, b.cells), (mid, qidx, R)
            assert a.executed_length == pytest.approx(b.executed_length, abs=1e-9)
            n += 1
    assert n == cfg.map_free.check_queries * len(cfg.map_free.sensor_ranges_m)
