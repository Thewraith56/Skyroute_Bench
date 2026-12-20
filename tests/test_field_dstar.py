"""3D Field D* returns paths valid on exact geometry, no longer than A* on >= 95% of test
queries (required), and the climb-cost variant never climbs more than the plain one by more than a cell."""
from __future__ import annotations

import dataclasses

import numpy as np
import pytest

from skyroute.config import load_config
from skyroute.planners.field_dstar import plan_field_dstar
from skyroute.planners.grid import GRID_PLANNERS
from skyroute.experiments.common import get_map, get_queries
from skyroute.world.validate import validate_path


def _len(p):
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def _climb(p):
    dz = np.diff(p[:, 2])
    return float(dz[dz > 0].sum())


@pytest.mark.parametrize("map_id", ["d0.2_h30_cv0.0_s0", "d0.6_h60_cv1.0_s0"])
def test_field_dstar_valid_and_not_longer_than_astar(map_id):
    cfg = load_config()
    # correctness test, not a timing test: lift the shared 10 s cap so a slow or busy machine cannot turn
    # a near-cap query into a failure (the benchmark runs keep the shared cap)
    cfg = dataclasses.replace(cfg, planners=dataclasses.replace(cfg.planners, cap_seconds=120.0))
    city, mb = get_map(map_id, cfg)
    qs = get_queries(map_id, cfg)[::3]
    shorter_or_equal = 0
    for q in qs:
        a = GRID_PLANNERS["astar"](mb, q.start, q.goal, cfg.planners)
        r = plan_field_dstar(mb, q.start, q.goal, cfg.planners)
        rc = plan_field_dstar(mb, q.start, q.goal, cfg.planners, climb=True)
        assert r.success and rc.success
        for p in (r.path_world, rc.path_world):
            ok, why = validate_path(p, mb.boxes_inflated, mb.floor_m, mb.ceiling_m, mb.size_xy)
            assert ok, why
        if _len(r.path_world) <= _len(a.path_world) + 1e-9:
            shorter_or_equal += 1
        assert _climb(rc.path_world) <= _climb(r.path_world) + mb.voxel_m + 1e-9
    assert shorter_or_equal >= 0.95 * len(qs)
