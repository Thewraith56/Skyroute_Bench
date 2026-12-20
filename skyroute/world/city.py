"""Procedural Manhattan-grid city generator.

A city is a list of axis-aligned building boxes (xmin, ymin, 0, xmax, ymax, h).
Everything is derived deterministically from the map id.
"""
from __future__ import annotations

import hashlib
import re
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

import numpy as np

from ..config import Config

_ID_RE = re.compile(r"^d([0-9.]+)_h([0-9.]+)_cv([0-9.]+)_s([0-9]+)$")


def _fmt_num(x: float) -> str:
    """60.0 -> '60', 0.4 -> '0.4', 0.0 -> '0.0' (cv and density keep one decimal)."""
    return repr(float(x))


def _fmt_height(x: float) -> str:
    x = float(x)
    return str(int(x)) if x.is_integer() else repr(x)


def make_map_id(density: float, mean_h: float, cv: float, seed: int) -> str:
    return "d%s_h%s_cv%s_s%d" % (_fmt_num(density), _fmt_height(mean_h), _fmt_num(cv), int(seed))


def parse_map_id(map_id: str) -> Tuple[float, float, float, int]:
    m = _ID_RE.match(map_id)
    if not m:
        raise ValueError("bad map id %r" % map_id)
    return float(m.group(1)), float(m.group(2)), float(m.group(3)), int(m.group(4))


def seed_from_string(s: str) -> int:
    """Stable 64-bit seed from a string (Python's hash() is salted per process)."""
    return int.from_bytes(hashlib.sha256(s.encode("utf-8")).digest()[:8], "little")


def rng_for(*parts) -> np.random.Generator:
    return np.random.default_rng(seed_from_string("|".join(str(p) for p in parts)))


@dataclass
class City:
    map_id: str
    density: float
    mean_h: float
    cv: float
    seed: int
    size_xy: float
    block_size: float
    street_width: float
    boxes: np.ndarray                # (n, 6) float64: xmin, ymin, zmin(=0), xmax, ymax, h
    lots: np.ndarray                 # (m, 4) every lot rectangle, built or not
    stats: Dict[str, float] = field(default_factory=dict)


def lognormal_heights(rng: np.random.Generator, n: int, mean_h: float, cv: float,
                      clip: Tuple[float, float]) -> np.ndarray:
    """Log-normal heights with the given mean and coefficient of variation, then clipped.

    cv == 0 gives exactly mean_h for every building (then clipped).
    """
    if n == 0:
        return np.zeros(0)
    if cv <= 0.0:
        h = np.full(n, float(mean_h))
    else:
        sigma2 = np.log1p(cv * cv)
        mu = np.log(mean_h) - 0.5 * sigma2
        h = rng.lognormal(mean=mu, sigma=np.sqrt(sigma2), size=n)
    return np.clip(h, clip[0], clip[1])


def _split_block(rng: np.random.Generator, x0: float, y0: float, x1: float, y1: float,
                 n_lots: int) -> List[Tuple[float, float, float, float]]:
    """Split a rectangular block into n_lots (1..4) rectangular lots that tile it."""
    def cut(a, b):
        return a + (b - a) * rng.uniform(0.35, 0.65)

    if n_lots <= 1:
        return [(x0, y0, x1, y1)]
    if n_lots == 2:
        if rng.random() < 0.5:
            xm = cut(x0, x1)
            return [(x0, y0, xm, y1), (xm, y0, x1, y1)]
        ym = cut(y0, y1)
        return [(x0, y0, x1, ym), (x0, ym, x1, y1)]
    if n_lots == 3:
        # split one axis in two, then split one of the halves along the other axis
        if rng.random() < 0.5:
            xm = cut(x0, x1)
            ym = cut(y0, y1)
            if rng.random() < 0.5:
                return [(x0, y0, xm, y1), (xm, y0, x1, ym), (xm, ym, x1, y1)]
            return [(xm, y0, x1, y1), (x0, y0, xm, ym), (x0, ym, xm, y1)]
        ym = cut(y0, y1)
        xm = cut(x0, x1)
        if rng.random() < 0.5:
            return [(x0, y0, x1, ym), (x0, ym, xm, y1), (xm, ym, x1, y1)]
        return [(x0, ym, x1, y1), (x0, y0, xm, ym), (xm, y0, x1, ym)]
    xm = cut(x0, x1)
    ym = cut(y0, y1)
    return [(x0, y0, xm, ym), (xm, y0, x1, ym), (x0, ym, xm, y1), (xm, ym, x1, y1)]


def _block_starts(size: float, block: float, street: float) -> List[float]:
    """Block origins along one axis.

    Each block gets half a street on each side; the whole pattern is centred in the map so the
    leftover margin is split evenly between both borders.
    """
    pitch = block + street
    n = int(np.floor(size / pitch + 1e-9))
    offset = (size - n * pitch) / 2.0 + street / 2.0
    return [offset + i * pitch for i in range(n)]


def generate_city(density: float, mean_h: float, cv: float, seed: int, cfg: Config) -> City:
    w = cfg.world
    map_id = make_map_id(density, mean_h, cv, seed)
    rng = rng_for("city", map_id)

    block = float(rng.uniform(*w.block_size_m))
    street = float(rng.uniform(*w.street_width_m))
    starts = _block_starts(w.size_xy_m, block, street)

    lots: List[Tuple[float, float, float, float]] = []
    for bx in starts:
        for by in starts:
            n_lots = int(rng.integers(w.lots_per_block[0], w.lots_per_block[1] + 1))
            lots.extend(_split_block(rng, bx, by, bx + block, by + block, n_lots))
    lots_arr = np.array(lots, dtype=np.float64).reshape(-1, 4)

    built = rng.random(len(lots_arr)) < density
    b = lots_arr[built]
    h, fit = fit_heights(map_id, len(b), mean_h, cv, w.height_clip_m)
    boxes = np.zeros((len(b), 6), dtype=np.float64)
    if len(b):
        boxes[:, 0] = b[:, 0]
        boxes[:, 1] = b[:, 1]
        boxes[:, 3] = b[:, 2]
        boxes[:, 4] = b[:, 3]
        boxes[:, 5] = h

    city = City(map_id=map_id, density=float(density), mean_h=float(mean_h), cv=float(cv),
                seed=int(seed), size_xy=float(w.size_xy_m), block_size=block,
                street_width=street, boxes=boxes, lots=lots_arr)
    city.stats = realised_stats(city, cfg)
    city.stats.update(fit)
    return city


# Height resampling: footprints stay fixed; heights are redrawn (deterministically from the
# map id and the attempt number) until the realised CV and mean are close to the targets.
HEIGHT_MAX_ATTEMPTS = 200
HEIGHT_CV_TOL = 0.08       # absolute
HEIGHT_MEAN_TOL = 0.08     # relative


def _sample_cv(h: np.ndarray) -> float:
    m = float(h.mean())
    return float(h.std() / m) if m > 0 else 0.0


def fit_heights(map_id: str, n: int, mean_h: float, cv: float, clip: Tuple[float, float]):
    """Return (heights, info).

    Tries up to HEIGHT_MAX_ATTEMPTS draws; accepts the first whose realised CV is within
    +-HEIGHT_CV_TOL of `cv` and realised mean within +-HEIGHT_MEAN_TOL * mean_h. If none passes,
    returns the closest draw (smallest max of the two normalised errors) and flags it.
    """
    best_h, best_err, used = None, np.inf, 0
    for attempt in range(HEIGHT_MAX_ATTEMPTS):
        used = attempt + 1
        h = lognormal_heights(rng_for("heights", map_id, attempt), n, mean_h, cv, clip)
        if n == 0:
            best_h, best_err = h, 0.0
            break
        err = max(abs(_sample_cv(h) - cv) / HEIGHT_CV_TOL,
                  abs(float(h.mean()) - mean_h) / (HEIGHT_MEAN_TOL * mean_h))
        if err < best_err:
            best_h, best_err = h, err
        if err <= 1.0:
            break
    return best_h, {"height_attempts": float(used),
                    "height_fit_err": float(best_err),
                    "height_target_met": bool(best_err <= 1.0)}


def generate_city_from_id(map_id: str, cfg: Config) -> City:
    d, h, cv, s = parse_map_id(map_id)
    return generate_city(d, h, cv, s, cfg)


def realised_stats(city: City, cfg: Config) -> Dict[str, float]:
    """Realised statistics of a generated city.

    realised_density: built footprint area / total lot area (the area-weighted analogue of the
                      target "fraction of lots built").
    footprint_frac_world: built footprint area / whole map area.
    frac_lots_built: count of built lots / count of lots.
    realised_mean_h, realised_cv: over built buildings (population std / mean).
    frac_above_ceiling: fraction of buildings whose height is above ceiling_m.
    mean_street_w: street width of this map (one width per map).
    """
    bx = city.boxes
    lot_area = float(np.sum((city.lots[:, 2] - city.lots[:, 0]) * (city.lots[:, 3] - city.lots[:, 1])))
    if len(bx):
        areas = (bx[:, 3] - bx[:, 0]) * (bx[:, 4] - bx[:, 1])
        built_area = float(areas.sum())
        hs = bx[:, 5]
        mean_h = float(hs.mean())
        cv = float(hs.std() / mean_h) if mean_h > 0 else 0.0
        above = float(np.mean(hs > cfg.world.ceiling_m))
        # effective spread as the planner sees it: heights above ceiling + clearance all block
        # the full column, so clip there before computing the CV
        he = np.minimum(hs, cfg.world.ceiling_m + cfg.world.clearance_m)
        cv_eff = float(he.std() / he.mean()) if he.mean() > 0 else 0.0
    else:
        built_area, mean_h, cv, above, cv_eff = 0.0, 0.0, 0.0, 0.0, 0.0
    return {
        "realised_density": built_area / lot_area if lot_area > 0 else 0.0,
        "footprint_frac_world": built_area / (city.size_xy ** 2),
        "frac_lots_built": float(len(bx)) / max(1, len(city.lots)),
        "n_buildings": float(len(bx)),
        "realised_mean_h": mean_h,
        "realised_cv": cv,
        "realised_cv_eff": cv_eff,
        "frac_above_ceiling": above,
        "mean_street_w": city.street_width,
    }
