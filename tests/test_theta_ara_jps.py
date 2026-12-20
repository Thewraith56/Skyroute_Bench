from __future__ import annotations

import numpy as np
import pytest

from skyroute.config import load_config
from skyroute.planners.grid import plan_astar
from skyroute.planners.grid import plan_ara, plan_jps, plan_theta
from skyroute.world.metrics import path_length
from skyroute.experiments.common import get_map, get_queries
from skyroute.world.validate import validate_path

MAPS = ("d0.6_h60_cv1.0_s0", "d0.2_h30_cv0.0_s0", "d0.4_h60_cv0.5_s1")


@pytest.fixture(scope="module")
def cfg():
    return load_config()


def _queries(cfg, step=3):
    for mid in MAPS:
        _, mb = get_map(mid, cfg)
        for q in get_queries(mid, cfg)[::step]:
            yield mid, mb, q


def test_theta_valid_and_not_longer_than_astar(cfg):
    n = 0
    for mid, mb, q in _queries(cfg):
        a = plan_astar(mb, q.start, q.goal, cfg.planners)
        r = plan_theta(mb, q.start, q.goal, cfg.planners)
        assert r.success, (q.query_id, r.fail_reason)
        assert validate_path(r.path_world, mb.boxes_inflated, mb.floor_m, mb.ceiling_m, mb.size_xy)[0]
        assert path_length(r.path_world) <= path_length(a.path_world) + 1e-9, q.query_id
        n += 1
    assert n >= 30


def test_ara_final_equals_astar(cfg):
    for mid, mb, q in _queries(cfg):
        a = plan_astar(mb, q.start, q.goal, cfg.planners)
        r = plan_ara(mb, q.start, q.goal, cfg.planners)
        assert r.success, (q.query_id, r.fail_reason)
        assert validate_path(r.path_world, mb.boxes_inflated, mb.floor_m, mb.ceiling_m, mb.size_xy)[0]
        assert path_length(r.path_world) == pytest.approx(path_length(a.path_world), abs=1e-9), q.query_id
        log = r.extra["log"]
        assert [e for e, _, _, _ in log] == [3.0, 2.5, 2.0, 1.5, 1.0]
        lens = [L for *_, L in log]
        assert all(np.diff(lens) <= 1e-9)                       # never gets longer
        assert all(np.diff([x for _, _, x, _ in log]) >= 0)    # cumulative expansions


def test_jps_equals_astar(cfg):
    exp_ratio = []
    for mid, mb, q in _queries(cfg):
        a = plan_astar(mb, q.start, q.goal, cfg.planners)
        r = plan_jps(mb, q.start, q.goal, cfg.planners)
        assert r.success, (q.query_id, r.fail_reason)
        assert validate_path(r.path_world, mb.boxes_inflated, mb.floor_m, mb.ceiling_m, mb.size_xy)[0]
        assert path_length(r.path_world) == pytest.approx(path_length(a.path_world), abs=1e-9), q.query_id
        exp_ratio.append(r.expansions / max(1, a.expansions))
    print("\nJPS-3D expansions / A* expansions: median %.3f" % np.median(exp_ratio))
