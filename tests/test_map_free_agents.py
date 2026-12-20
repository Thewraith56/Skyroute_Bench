from __future__ import annotations

import numpy as np
import pytest

from skyroute.config import load_config
from skyroute.online.dstar_lite import run_map_free
from skyroute.world.metrics import path_length
from skyroute.online.agents import run_agent
from skyroute.experiments.common import get_map, get_queries
from skyroute.world.validate import validate_path

MAPS = ("d0.6_h60_cv1.0_s0", "d0.2_h30_cv0.0_s0")


@pytest.fixture(scope="module")
def cfg():
    return load_config()


def _pairs(cfg, n_per_map=4):
    out = []
    for mid in MAPS:
        _, mb = get_map(mid, cfg)
        for q in get_queries(mid, cfg)[::30 // n_per_map][:n_per_map]:
            out.append((mid, mb, q))
    return out


AGENT_CASES = [("dstar_lite", 0), ("repeated_astar", 0), ("rtaa", 10), ("rtaa", 1000), ("lss_lrta", 10),
               ("lss_lrta", 1000), ("repeated_lazy_theta", 0), ("vfh", 0), ("rrt_connect_replan", 0)]


@pytest.mark.parametrize("agent,L", AGENT_CASES)
def test_agents_valid_paths(cfg, agent, L):
    for mid, mb, q in _pairs(cfg, 3):
        r = run_agent(agent, mb, q.start, q.goal, 40.0, cfg.map_free.n_rays, q.astar_length,
                      cfg.map_free.max_path_factor, cfg.planners, lookahead=L, seed=0)
        if r.success:
            assert validate_path(r.path_world, mb.boxes_inflated, mb.floor_m, mb.ceiling_m, mb.size_xy)[0]
            assert path_length(r.path_world) == pytest.approx(r.executed_length, rel=1e-6)
            assert r.max_step_s > 0 and r.max_step_expansions >= 0
        else:
            assert r.fail_reason in ("exceeded_max_path_factor", "no_progress", "no_path_known_map")


def test_repeated_astar_equals_dstar(cfg):
    for mid, mb, q in _pairs(cfg):
        for R in cfg.map_free.sensor_ranges_m:
            a = run_agent("dstar_lite", mb, q.start, q.goal, R, cfg.map_free.n_rays, q.astar_length,
                          cfg.map_free.max_path_factor, cfg.planners)
            b = run_agent("repeated_astar", mb, q.start, q.goal, R, cfg.map_free.n_rays, q.astar_length,
                          cfg.map_free.max_path_factor, cfg.planners)
            assert a.success == b.success
            assert np.array_equal(a.path_world, b.path_world) if a.success else True


@pytest.mark.parametrize("agent", ["rtaa", "lss_lrta"])
def test_large_lookahead_matches_repeated_astar(cfg, agent):
    """With a lookahead that covers the whole known graph, RTAA* and LSS-LRTA* must execute a
    path of the same length as repeated A*."""
    for mid, mb, q in _pairs(cfg):
        for R in (20.0, 80.0):
            a = run_agent("repeated_astar", mb, q.start, q.goal, R, cfg.map_free.n_rays, q.astar_length,
                          cfg.map_free.max_path_factor, cfg.planners)
            b = run_agent(agent, mb, q.start, q.goal, R, cfg.map_free.n_rays, q.astar_length,
                          cfg.map_free.max_path_factor, cfg.planners, lookahead=10 ** 9)
            assert a.success == b.success
            if a.success:
                assert b.executed_length == pytest.approx(a.executed_length, abs=1e-6), (mid, q.query_id, R)


def test_all_agents_see_the_same_map(cfg):
    """Same position, same sensor: every agent's known-obstacle set must be identical. With
    goal == start each agent performs exactly one scan at the start cell."""
    for mid, mb, q in _pairs(cfg, 2):
        hashes = {}
        for agent, L in AGENT_CASES:
            r = run_agent(agent, mb, q.start, q.start, 40.0, cfg.map_free.n_rays, max(q.astar_length, 1.0),
                          cfg.map_free.max_path_factor, cfg.planners, lookahead=max(L, 1), seed=0)
            hashes[(agent, L)] = r.known_hash_start
        assert len(set(hashes.values())) == 1, hashes
