from __future__ import annotations

import numpy as np
import pytest

from skyroute.world.city import generate_city_from_id
from skyroute.world.collision import (EffortCounter, cell_free, line_of_sight_grid, line_of_sight_world,
                             segment_free_boxes)
from skyroute.config import load_config
from skyroute.world.maps import build_maps, world_to_cell
from skyroute.planners.shortcut import shortcut_smooth
from skyroute.world.metrics import climb_descent, min_clearance, path_length, path_metrics, turning
from skyroute.world.validate import validate_path

GATE_MAPS = ("d0.6_h60_cv1.0_s0", "d0.4_h30_cv0.5_s1")


@pytest.fixture(scope="module")
def cfg():
    return load_config()


def _inside_any(pts, boxes, eps=1e-9):
    lo = boxes[None, :, :3] + eps
    hi = boxes[None, :, 3:] - eps
    q = pts[:, None, :]
    return ((q > lo) & (q < hi)).all(axis=2).any(axis=1)


def _random_segments(rng, n, size, zmax):
    a = rng.uniform([0, 0, 0], [size, size, zmax], size=(n, 3))
    b = rng.uniform([0, 0, 0], [size, size, zmax], size=(n, 3))
    short = rng.random(n) < 0.5          # half short segments, to get many near-miss cases
    d = rng.normal(size=(n, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    b[short] = a[short] + d[short] * rng.uniform(1, 30, size=(short.sum(), 1))
    return a, b


def segment_gate(cfg, mid, n=1000, step=0.01, seed=0):
    """Compare the exact test with dense point sampling. Returns a dict of counts."""
    mb = build_maps(generate_city_from_id(mid, cfg), cfg)
    boxes = mb.boxes_inflated
    rng = np.random.default_rng(seed)
    a, b = _random_segments(rng, n, mb.size_xy, 160.0)
    res = {"n": n, "exact_hit": 0, "agree": 0, "sampled_hit_exact_free": 0,
           "exact_hit_sampling_missed": 0, "max_missed_penetration_m": 0.0}
    for p, q in zip(a, b):
        L = np.linalg.norm(q - p)
        t = np.linspace(0, 1, max(2, int(np.ceil(L / step)) + 1))[:, None]
        pts = p + t * (q - p)
        samp_hit = bool(_inside_any(pts, boxes).any())
        exact_free = segment_free_boxes(p, q, boxes)
        res["exact_hit"] += int(not exact_free)
        if samp_hit == (not exact_free):
            res["agree"] += 1
        elif samp_hit and exact_free:
            res["sampled_hit_exact_free"] += 1
        else:
            res["exact_hit_sampling_missed"] += 1
            # how deep is the clip? length of segment inside the deepest-penetrated box
            res["max_missed_penetration_m"] = max(res["max_missed_penetration_m"],
                                                  _max_overlap_len(p, q, boxes))
    return res


def _max_overlap_len(p, q, boxes):
    d = q - p
    best = 0.0
    for bx in boxes:
        t0, t1 = 0.0, 1.0
        for a in range(3):
            if abs(d[a]) < 1e-15:
                if not (bx[a] < p[a] < bx[a + 3]):
                    t0, t1 = 1.0, 0.0
                    break
            else:
                ta, tb = sorted(((bx[a] - p[a]) / d[a], (bx[a + 3] - p[a]) / d[a]))
                t0, t1 = max(t0, ta), min(t1, tb)
        if t1 > t0:
            best = max(best, (t1 - t0) * float(np.linalg.norm(d)))
    return best


def los_gate(cfg, mid, n=1000, seed=0):
    mb = build_maps(generate_city_from_id(mid, cfg), cfg)
    g, v = mb.grid, mb.voxel_m
    rng = np.random.default_rng(seed)
    shape = np.array(g.shape)
    res = {"n": n, "los_free": 0, "agree": 0, "sampled_hit_los_free": 0,
           "los_blocked_sampling_clear": 0, "explained_by_grazing": 0}
    ca = rng.integers(0, shape, size=(n, 3))
    cb = ca + rng.integers(-12, 13, size=(n, 3))
    far = rng.random(n) < 0.5
    cb[far] = rng.integers(0, shape, size=(far.sum(), 3))
    cb = np.clip(cb, 0, shape - 1)
    for a, b in zip(ca, cb):
        p, q = (a + 0.5) * v, (b + 0.5) * v
        free = line_of_sight_grid(a, b, g, v)
        L = np.linalg.norm(q - p)
        t = np.linspace(0, 1, max(2, int(np.ceil(L / (v / 200))) + 1))[:, None]
        idx = world_to_cell(p + t * (q - p), v)
        samp_hit = bool(g[idx[:, 0], idx[:, 1], idx[:, 2]].any())
        res["los_free"] += int(free)
        if samp_hit == (not free):
            res["agree"] += 1
        elif samp_hit and free:
            res["sampled_hit_los_free"] += 1
        else:
            res["los_blocked_sampling_clear"] += 1
            # conservative cases: the segment passes exactly through a voxel edge/corner shared
            # with an occupied voxel. Check that it touches the closed box of an occupied voxel.
            lo = np.maximum(np.minimum(a, b) - 1, 0)
            hi = np.minimum(np.maximum(a, b) + 2, shape)
            occ = np.argwhere(g[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]]) + lo
            vox = np.hstack([occ * v, (occ + 1) * v]).astype(np.float64)
            touches = not segment_free_boxes(p, q, vox, eps=-1e-7)   # negative eps = closed boxes
            res["explained_by_grazing"] += int(touches)
    return res


@pytest.mark.parametrize("mid", GATE_MAPS)
def test_segment_free_boxes_vs_dense_sampling(cfg, mid):
    r = segment_gate(cfg, mid)
    print("\nsegment gate", mid, r)
    assert r["sampled_hit_exact_free"] == 0                # exact test never misses a collision
    assert r["max_missed_penetration_m"] < 0.02            # sampling misses only sub-step clips
    assert r["exact_hit"] > 100 and r["n"] - r["exact_hit"] > 100   # both outcomes well covered


@pytest.mark.parametrize("mid", GATE_MAPS)
def test_line_of_sight_vs_dense_sampling(cfg, mid):
    r = los_gate(cfg, mid)
    print("\nLOS gate", mid, r)
    assert r["sampled_hit_los_free"] == 0                  # DDA never misses an occupied voxel
    assert r["explained_by_grazing"] == r["los_blocked_sampling_clear"]
    assert r["los_free"] > 100 and r["n"] - r["los_free"] > 100


def test_segment_box_edge_cases():
    box = np.array([[0.0, 0.0, 0.0, 10.0, 10.0, 10.0]])
    assert not segment_free_boxes([-5, 5, 5], [15, 5, 5], box)       # straight through
    assert segment_free_boxes([-5, 10, 5], [15, 10, 5], box)          # sliding along a face
    assert segment_free_boxes([-5, 15, 5], [15, 15, 5], box)          # miss
    assert segment_free_boxes([-5, -5, 5], [5, -5, 5], box)
    assert segment_free_boxes([10, 5, 15], [10, 5, 11], box)          # ends above, no touch
    assert segment_free_boxes([-1, 11, 5], [1, 9, 5], np.array([[0.0, 0, 0, 10, 10, 10]])) is False
    assert segment_free_boxes([-1, 1, 5], [1, -1, 5], box)            # touches only the edge
    assert not segment_free_boxes([5, 5, 5], [5, 5, 6], box)          # fully inside
    assert segment_free_boxes([0, 0, 0], [1, 1, 1], np.zeros((0, 6)))


def test_los_simple_grid():
    g = np.zeros((10, 10, 10), dtype=bool)
    g[5, 5, 5] = True
    assert line_of_sight_grid([0, 0, 0], [9, 9, 9], g, 1.0) is False      # through the centre
    assert line_of_sight_grid([0, 5, 5], [9, 5, 5], g, 1.0) is False
    assert line_of_sight_grid([0, 4, 5], [9, 4, 5], g, 1.0) is True
    # diagonal that passes exactly through the edge shared with (5,5,5): conservative -> blocked
    assert line_of_sight_grid([4, 6, 5], [6, 4, 5], g, 1.0) is False
    assert line_of_sight_grid([4, 6, 4], [6, 4, 4], g, 1.0) is True
    assert line_of_sight_grid([3, 3, 3], [3, 3, 3], g, 1.0) is True
    assert line_of_sight_world([0.5, 0.5, 0.5], [0.5, 0.5, 20.0], g, 1.0) is False  # leaves grid


def test_counters_increment():
    c = EffortCounter()
    box = np.array([[0.0, 0.0, 0.0, 10.0, 10.0, 10.0]])
    segment_free_boxes([-5, 5, 5], [15, 5, 5], box, c)
    segment_free_boxes([-5, 15, 5], [15, 15, 5], box, c)
    assert c.segment_checks == 2
    g = np.zeros((10, 10, 10), dtype=bool)
    line_of_sight_grid([0, 0, 0], [9, 0, 0], g, 1.0, c)
    assert c.cell_checks == 10
    assert cell_free(g, (1, 1, 1), c) and not cell_free(g, (-1, 0, 0), c)
    assert c.cell_checks == 12
    validate_path(np.array([[5.0, 15, 5], [15, 15, 5], [15, 15, 20]]), box, 0, 120, 300, c)
    assert c.segment_checks == 4
    c.reset()
    assert c.as_dict() == {"cell_checks": 0, "segment_checks": 0, "expansions": 0, "samples": 0}


def test_validate_path():
    box = np.array([[10.0, 10.0, 0.0, 20.0, 20.0, 30.0]])
    ok = np.array([[0.0, 15, 10], [0, 25, 10], [30, 25, 10]])
    assert validate_path(ok, box, 5, 120, 300) == (True, "")
    bad = np.array([[0.0, 15, 10], [30, 15, 10]])
    assert validate_path(bad, box, 5, 120, 300) == (False, "invalid_path")
    assert validate_path(np.array([[0.0, 0, 4], [0, 5, 10]]), box, 5, 120, 300)[1] == "invalid_path"
    assert validate_path(np.array([[0.0, 0, 10], [0, 5, 121]]), box, 5, 120, 300)[1] == "invalid_path"
    assert validate_path(np.array([[0.0, 0, 10], [-1, 5, 10]]), box, 5, 120, 300)[1] == "invalid_path"
    assert validate_path(None, box, 5, 120, 300) == (False, "no_path")


def test_metrics():
    p = np.array([[0.0, 0, 10], [10, 0, 10], [10, 10, 20], [10, 10, 15]])
    assert path_length(p) == pytest.approx(10 + np.sqrt(200) + 5)
    assert climb_descent(p) == (pytest.approx(10.0), pytest.approx(5.0))
    sq = np.array([[0.0, 0, 0], [1, 0, 0], [1, 1, 0], [1, 1, 1]])
    assert turning(sq) == pytest.approx(np.pi)
    straight = np.array([[0.0, 0, 0], [1, 0, 0], [2, 0, 0]])
    assert turning(straight) == pytest.approx(0.0)
    box = np.array([[10.0, -5, 0, 20, 5, 30]])
    assert min_clearance(np.array([[0.0, 8, 10], [30, 8, 10]]), box) == pytest.approx(3.0)
    m = path_metrics(straight, box)
    assert set(m) == {"length", "climb", "descent", "turning", "min_clearance"}


def test_shortcut_smooth():
    box = np.array([[10.0, 10.0, 0.0, 20.0, 20.0, 30.0]])
    p = np.array([[0.0, 0, 10], [5, 0, 10], [10, 0, 10], [25, 0, 10], [25, 25, 10]])
    s = shortcut_smooth(p, box)
    assert path_length(s) <= path_length(p)
    assert validate_path(s, box, 5, 120, 300)[0]
    assert np.array_equal(s[0], p[0]) and np.array_equal(s[-1], p[-1])
