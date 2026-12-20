from __future__ import annotations

import os
import subprocess
import sys

import numpy as np
import pytest

from skyroute.world.city import generate_city, generate_city_from_id, make_map_id, parse_map_id
from skyroute.config import all_map_specs, load_config
from skyroute.world.maps import build_maps

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@pytest.fixture(scope="module")
def cfg():
    return load_config()


def test_map_id_format_and_roundtrip(cfg):
    assert make_map_id(0.4, 60, 0.5, 2) == "d0.4_h60_cv0.5_s2"
    assert make_map_id(0.2, 30.0, 0.0, 0) == "d0.2_h30_cv0.0_s0"
    for spec in all_map_specs(cfg):
        mid = make_map_id(*spec)
        assert parse_map_id(mid) == (spec[0], spec[1], spec[2], spec[3])


def test_54_unique_maps(cfg):
    ids = [make_map_id(*s) for s in all_map_specs(cfg)]
    assert len(ids) == 54 and len(set(ids)) == 54


@pytest.mark.parametrize("mid", ["d0.4_h60_cv0.5_s2", "d0.6_h30_cv1.0_s0", "d0.2_h60_cv0.0_s1"])
def test_same_id_same_city_and_grid(cfg, mid):
    a = generate_city_from_id(mid, cfg)
    b = generate_city_from_id(mid, cfg)
    assert np.array_equal(a.boxes, b.boxes)
    assert a.stats == b.stats
    ma, mb = build_maps(a, cfg), build_maps(b, cfg)
    assert np.array_equal(ma.grid, mb.grid)
    assert np.array_equal(ma.hmap, mb.hmap)


def test_different_seeds_differ(cfg):
    a = generate_city(0.4, 60, 0.5, 0, cfg)
    b = generate_city(0.4, 60, 0.5, 1, cfg)
    assert a.boxes.shape != b.boxes.shape or not np.array_equal(a.boxes, b.boxes)


def test_deterministic_across_processes(cfg):
    """Seeds must not depend on Python's per-process hash salt."""
    code = ("import sys; sys.path.insert(0, %r);"
            "from skyroute.world.city import generate_city_from_id; from skyroute.config import load_config;"
            "import hashlib; c = generate_city_from_id('d0.4_h60_cv0.5_s2', load_config());"
            "print(hashlib.sha256(c.boxes.tobytes()).hexdigest())") % ROOT
    outs = set()
    for salt in ("1", "2"):
        env = dict(os.environ, PYTHONHASHSEED=salt)
        outs.add(subprocess.check_output([sys.executable, "-c", code], env=env).decode().strip())
    assert len(outs) == 1


def test_cv_zero_gives_exact_mean(cfg):
    c = generate_city(0.6, 60, 0.0, 0, cfg)
    assert np.all(c.boxes[:, 5] == 60.0)


def test_height_resampling_flags(cfg):
    """Maps that meet the target are within tolerance; footprints do not depend on heights."""
    for spec in all_map_specs(cfg):
        c = generate_city(*spec, cfg)
        st = c.stats
        assert 1 <= st["height_attempts"] <= 200
        if st["height_target_met"]:
            assert abs(st["realised_cv"] - c.cv) <= 0.08 + 1e-12
            assert abs(st["realised_mean_h"] - c.mean_h) <= 0.08 * c.mean_h + 1e-9
    # cv = 0 always meets the target on the first attempt
    assert generate_city(0.4, 60, 0.0, 1, cfg).stats["height_attempts"] == 1


def test_heights_within_clip(cfg):
    lo, hi = cfg.world.height_clip_m
    for spec in all_map_specs(cfg):
        c = generate_city(*spec, cfg)
        if len(c.boxes):
            assert c.boxes[:, 5].min() >= lo and c.boxes[:, 5].max() <= hi


def test_buildings_inside_world_and_disjoint(cfg):
    for spec in all_map_specs(cfg)[::5]:
        c = generate_city(*spec, cfg)
        b = c.boxes
        assert np.all(b[:, 0] >= 0) and np.all(b[:, 3] <= c.size_xy)
        assert np.all(b[:, 1] >= 0) and np.all(b[:, 4] <= c.size_xy)
        # lots tile blocks, so footprints may touch but never overlap with positive area
        for i in range(len(b)):
            ox = np.minimum(b[i, 3], b[:, 3]) - np.maximum(b[i, 0], b[:, 0])
            oy = np.minimum(b[i, 4], b[:, 4]) - np.maximum(b[i, 1], b[:, 1])
            ov = (ox > 1e-9) & (oy > 1e-9)
            ov[i] = False
            assert not ov.any()
