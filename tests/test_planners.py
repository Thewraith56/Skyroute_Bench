from __future__ import annotations

import numpy as np
import pytest

from skyroute.world.city import generate_city_from_id
from skyroute.world.collision import EffortCounter, line_of_sight_grid, segment_free_boxes
from skyroute.config import load_config
from skyroute.planners.grid import (GRID_PLANNERS, MOVES26, column_kmin, move_valid_nb,
                                 plan_astar, plan_astar25, plan_lazy_theta, plan_weighted_astar)
from skyroute.world.maps import build_maps, lowest_free_z, world_to_cell
from skyroute.world.metrics import path_length
from skyroute.world.validate import validate_path

TEST_MAPS = ("d0.6_h60_cv0.0_s0", "d0.6_h60_cv1.0_s0")


@pytest.fixture(scope="module")
def cfg():
    return load_config()


@pytest.fixture(scope="module")
def bundles(cfg):
    return {mid: build_maps(generate_city_from_id(mid, cfg), cfg) for mid in TEST_MAPS}


def simple_test_queries(mb, cfg, n, seed):
    """Small stand-in for queries.py (skyroute.world.queries): free endpoints, non-trivial straight segment,
    spread over the three distance strata, half at street level."""
    rng = np.random.default_rng(seed)
    strata = list(cfg.queries.strata_m.values())
    z_lo = lowest_free_z(mb.floor_m, mb.voxel_m)
    out = []
    while len(out) < n:
        lo, hi = strata[len(out) % len(strata)]
        street = len(out) % 2 == 0
        zr = (z_lo, 20.0) if street else (z_lo, mb.ceiling_m - 1e-6)
        a = np.array([*rng.uniform(0, mb.size_xy, 2), rng.uniform(*zr)])
        b = np.array([*rng.uniform(0, mb.size_xy, 2), rng.uniform(*zr)])
        d = np.linalg.norm(b - a)
        if not (lo <= d < hi):
            continue
        ca, cb = world_to_cell(a, mb.voxel_m), world_to_cell(b, mb.voxel_m)
        if mb.grid[tuple(ca)] or mb.grid[tuple(cb)]:
            continue
        if segment_free_boxes(a, b, mb.boxes_inflated) and a[2] >= mb.floor_m and b[2] >= mb.floor_m:
            continue  # trivial
        out.append((a, b))
    return out


def test_moves_match_line_of_sight(bundles):
    """Every 26-connected move is valid exactly when line_of_sight_grid says so."""
    rng = np.random.default_rng(0)
    n_checked = 0
    for mb in bundles.values():
        g = mb.grid
        shape = np.array(g.shape)
        free = np.argwhere(~g)
        cells = free[rng.choice(len(free), 3000, replace=False)]
        # also cells next to obstacles, where corner cutting matters
        occ_nb = np.argwhere(~g[1:-1, 1:-1, 1:-1] & (g[2:, 1:-1, 1:-1] | g[1:-1, 2:, 1:-1])) + 1
        cells = np.vstack([cells, occ_nb[rng.choice(len(occ_nb), 3000, replace=False)]])
        for c in cells:
            for d in MOVES26:
                e = c + d
                if np.any(e < 0) or np.any(e >= shape):
                    continue
                mv, _ = move_valid_nb(g, c[0], c[1], c[2], d[0], d[1], d[2])
                assert bool(mv) == line_of_sight_grid(c, e, g, mb.voxel_m), (c, d)
                n_checked += 1
    assert n_checked > 100000


def test_kmin_matches_grid(bundles):
    for mb in bundles.values():
        nz = mb.grid.shape[2]
        km = column_kmin(mb.hmap, mb.voxel_m, mb.floor_m, nz)
        for i in range(0, mb.grid.shape[0], 3):
            for j in range(0, mb.grid.shape[1], 3):
                col = mb.grid[i, j]
                first_free = int(np.argmin(col)) if (~col).any() else nz
                assert km[i, j] == first_free
                assert not col[first_free:].any()  # occupancy is contiguous from the ground


def run_gate(cfg, bundles, n_per_map=5):
    rows = []
    for qi_map, (mid, mb) in enumerate(bundles.items()):
        for qi, (a, b) in enumerate(simple_test_queries(mb, cfg, n_per_map, seed=100 + qi_map)):
            row = {"map": mid, "q": qi, "straight": float(np.linalg.norm(b - a))}
            for name, fn in GRID_PLANNERS.items():
                c = EffortCounter()
                r = fn(mb, a, b, cfg.planners, c)
                ok, reason = validate_path(r.path_world, mb.boxes_inflated, mb.floor_m,
                                           mb.ceiling_m, mb.size_xy) if r.success else (False, r.fail_reason)
                row[name] = path_length(r.path_world) if (r.success and ok) else np.nan
                row[name + "_ok"] = bool(r.success and ok)
                row[name + "_why"] = reason
                row[name + "_exp"] = r.expansions
                row[name + "_s"] = r.wall_s
                assert c.expansions == r.expansions and c.cell_checks == r.cell_checks
            rows.append(row)
    return rows


def test_grid_planners_solve_and_validate(cfg, bundles):
    # warm up numba compilation so timings are not dominated by JIT
    mb = next(iter(bundles.values()))
    a, b = simple_test_queries(mb, cfg, 1, seed=1)[0]
    for fn in GRID_PLANNERS.values():
        fn(mb, a, b, cfg.planners)
    rows = run_gate(cfg, bundles)
    print()
    hdr = "%-20s %2s %6s | %8s %8s %8s %8s | %7s %7s %7s %7s | %6s %6s %6s %6s"
    print(hdr % ("map", "q", "dist", "A*", "wA*", "LTheta*", "2.5D", "expA", "expW", "expLT",
                 "exp25", "sA", "sW", "sLT", "s25"))
    for r in rows:
        print("%-20s %2d %6.1f | %8.2f %8.2f %8.2f %8.2f | %7d %7d %7d %7d | %6.3f %6.3f %6.3f %6.3f" % (
            r["map"], r["q"], r["straight"], r["astar"], r["wastar"], r["lazy_theta"], r["astar25"],
            r["astar_exp"], r["wastar_exp"], r["lazy_theta_exp"], r["astar25_exp"],
            r["astar_s"], r["wastar_s"], r["lazy_theta_s"], r["astar25_s"]))
    assert len(rows) == 10
    for r in rows:
        for name in GRID_PLANNERS:
            assert r[name + "_ok"], (r["map"], r["q"], name, r[name + "_why"])
        assert r["lazy_theta"] <= r["astar"] + 1e-9, r
        assert r["wastar"] <= 1.5 * r["astar"] + 1e-9, r


def test_caps(cfg, bundles):
    from dataclasses import replace
    mb = bundles[TEST_MAPS[1]]
    a, b = simple_test_queries(mb, cfg, 3, seed=7)[2]   # a long query
    tight = replace(cfg.planners, cap_expansions=50)
    for fn in (plan_astar, plan_weighted_astar, plan_lazy_theta, plan_astar25):
        r = fn(mb, a, b, tight)
        assert not r.success and r.fail_reason == "cap_expansions" and r.path_world is None


def test_occupied_endpoint_fails(cfg, bundles):
    mb = bundles[TEST_MAPS[0]]
    inside = mb.boxes_inflated[0]
    a = np.array([(inside[0] + inside[3]) / 2, (inside[1] + inside[4]) / 2, 7.0])
    b = np.array([150.0, 150.0, 110.0])
    for fn in GRID_PLANNERS.values():
        r = fn(mb, a, b, cfg.planners)
        assert not r.success and r.fail_reason == "endpoint_occupied"


def test_open_space_optimal():
    """In empty space A* gives the octile-like optimum, Lazy Theta* the straight line."""
    from skyroute.world.city import City
    from skyroute.world.maps import MapBundle
    cfg = load_config()
    g = np.zeros((30, 30, 20), dtype=bool)
    g[:, :, :2] = True
    mb = MapBundle(city=None, boxes_inflated=np.zeros((0, 6)), voxel_m=3.0, grid=g,
                   hmap=np.zeros((30, 30)), floor_m=5.0, ceiling_m=60.0, size_xy=90.0)
    a = np.array([1.5 * 3, 1.5 * 3, 2.5 * 3])
    b = np.array([25.5 * 3, 10.5 * 3, 12.5 * 3])
    lt = plan_lazy_theta(mb, a, b, cfg.planners)
    assert len(lt.path_world) == 2
    assert path_length(lt.path_world) == pytest.approx(np.linalg.norm(b - a))
    st = plan_astar(mb, a, b, cfg.planners)
    d = np.sort(np.abs(np.array([24, 9, 10])))[::-1]
    octile = (d[0] - d[1]) + (d[1] - d[2]) * np.sqrt(2) + d[2] * np.sqrt(3)
    assert path_length(st.path_world) == pytest.approx(octile * 3.0)
    p25 = plan_astar25(mb, a, b, cfg.planners)
    assert p25.success and validate_path(p25.path_world, mb.boxes_inflated, 5, 60, 90)[0]


# ---------------------------------------------------------------- sampling planners

from skyroute.planners.sampling import (plan_informed_rrt_star, plan_rrt_connect,  # noqa: E402
                                     sampling_bounds)


def _all_queries(cfg, bundles):
    out = []
    for qi_map, (mid, mb) in enumerate(bundles.items()):
        for a, b in simple_test_queries(mb, cfg, 5, seed=100 + qi_map):
            out.append((mid, mb, a, b))
    return out


def test_rrt_connect_solves_and_validates(cfg, bundles):
    print()
    for n, (mid, mb, a, b) in enumerate(_all_queries(cfg, bundles)):
        c = EffortCounter()
        r = plan_rrt_connect(mb, a, b, cfg.planners, seed=0, counter=c)
        assert r.success, (mid, n, r.fail_reason)
        assert validate_path(r.path_world, mb.boxes_inflated, mb.floor_m, mb.ceiling_m, mb.size_xy)[0]
        assert np.array_equal(r.path_world[0], a) and np.array_equal(r.path_world[-1], b)
        lo, hi = sampling_bounds(mb)
        assert np.all(r.path_world >= lo - 1e-9) and np.all(r.path_world <= hi + 1e-9)
        assert r.segment_checks == c.segment_checks > 0 and c.samples == r.samples > 0
        print("RRT-Connect %-20s q%d  len %7.2f  iters %5d  seg checks %6d  %.3f s" % (
            mid, n % 5, path_length(r.path_world), r.expansions, r.segment_checks, r.wall_s))


def test_rrt_connect_deterministic(cfg, bundles):
    mid, mb, a, b = _all_queries(cfg, bundles)[3]
    p1 = plan_rrt_connect(mb, a, b, cfg.planners, seed=4).path_world
    p2 = plan_rrt_connect(mb, a, b, cfg.planners, seed=4).path_world
    p3 = plan_rrt_connect(mb, a, b, cfg.planners, seed=5).path_world
    assert np.array_equal(p1, p2) and not np.array_equal(p1, p3)


def test_informed_rrt_star_anytime_curve(cfg, bundles):
    print()
    qs = _all_queries(cfg, bundles)
    for mid, mb, a, b in (qs[1], qs[7], qs[9]):
        r = plan_informed_rrt_star(mb, a, b, cfg.planners, seed=0, budget_s=1.0)
        assert r.success, r.fail_reason
        ts = [t for t, _ in r.curve]
        cs = [c for _, c in r.curve]
        assert all(np.diff(ts) >= 0) and all(np.diff(cs) <= 0)          # non-increasing cost
        assert path_length(r.path_world) == pytest.approx(cs[-1])        # returned path = best
        assert np.array_equal(r.path_world[0], a) and np.array_equal(r.path_world[-1], b)
        assert validate_path(r.path_world, mb.boxes_inflated, mb.floor_m, mb.ceiling_m, mb.size_xy)[0]
        print("Informed RRT* %-20s first %.3f s (%.2f m) -> 1 s: %.2f m, %d improvements, %d iters" % (
            mid, r.time_to_first_s, cs[0], cs[-1], len(cs), r.expansions))


def test_ompl_planners_if_available(cfg, bundles):
    """Runs only where OMPL imports (Linux/WSL); skipped on Windows."""
    from skyroute.planners.ompl_adapter import ompl_available, plan_ompl
    if not ompl_available():
        pytest.skip("OMPL not importable here")
    mid, mb, a, b = _all_queries(cfg, bundles)[1]
    for name in ("BITstar", "InformedRRTstar"):
        c = EffortCounter()
        r = plan_ompl(name, mb, a, b, cfg.planners, seed=0, budget_s=1.0, checkpoints=(0.5, 1.0), counter=c)
        assert r.success and c.segment_checks == r.segment_checks > 0
        assert np.allclose(r.path_world[0], a) and np.allclose(r.path_world[-1], b, atol=1e-6)
        assert validate_path(r.path_world, mb.boxes_inflated, mb.floor_m, mb.ceiling_m, mb.size_xy)[0]
        assert all(np.diff([L for _, L in r.curve]) <= 0)
        assert [s_["t_ck"] for s_ in r.snapshots] == [0.5, 1.0]


def test_informed_rrt_star_deterministic_and_pruning(cfg, bundles):
    """Fixed iteration budget -> identical result for the same seed; pruning keeps a valid,
    monotone solution and never removes the start or the goal."""
    from dataclasses import replace
    p = replace(cfg.planners, cap_expansions=15000)
    mid, mb, a, b = _all_queries(cfg, bundles)[7]
    for mode in (0, 1, 2):
        r1 = plan_informed_rrt_star(mb, a, b, p, seed=11, budget_s=120, prune_mode=mode)
        r2 = plan_informed_rrt_star(mb, a, b, p, seed=11, budget_s=120, prune_mode=mode)
        assert r1.expansions == 15000
        assert np.array_equal(r1.path_world, r2.path_world)
        assert [c for _, c in r1.curve] == [c for _, c in r2.curve]
        assert r1.curve_checks == r2.curve_checks and all(np.diff(r1.curve_checks) >= 0)
        assert all(np.diff([c for _, c in r1.curve]) <= 0)
        assert np.array_equal(r1.path_world[0], a) and np.array_equal(r1.path_world[-1], b)
        assert validate_path(r1.path_world, mb.boxes_inflated, mb.floor_m, mb.ceiling_m, mb.size_xy)[0]
        assert path_length(r1.path_world) == pytest.approx(r1.curve[-1][1])
