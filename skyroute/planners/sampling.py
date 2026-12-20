"""Sampling-based planners: our own RRT-Connect and informed RRT*.

OMPL route not taken: `pip install ompl` has no Windows build, and the benchmark requires the
same sampling-planner implementation on every machine. BIT* is therefore dropped.

Common rules
* State space: x, y in [0, size_xy], z in [lowest_free_z, ceiling] (6 m to 120 m on the 3 m grid).
* Motion validator: collision.segment_free_boxes against the inflated boxes, counted by the
  shared EffortCounter (segment_checks). Every drawn sample is counted in `samples`.
* The exact goal state is required (no goal-region tolerance): it is the root of RRT-Connect's
  goal tree, and in RRT* it must be added as a tree vertex through a collision-free segment.
* Paths are returned unsmoothed.
"""
from __future__ import annotations

import logging
import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np
from scipy.spatial import cKDTree

from ..world.collision import EffortCounter, segment_free_boxes
from .grid import PlanResult
from ..world.maps import MapBundle, lowest_free_z

log = logging.getLogger(__name__)


@dataclass
class SamplingResult(PlanResult):
    time_to_first_s: float = float("nan")
    samples: int = 0
    curve: List[Tuple[float, float]] = field(default_factory=list)   # (t, best_length)
    # anytime checkpoints: dicts with t_ck, t, expansions, segment_checks, samples, path (or None)
    snapshots: List[dict] = field(default_factory=list)
    curve_checks: List[int] = field(default_factory=list)   # segment checks at each curve point


class NNIndex:
    """Nearest-neighbour index: a cKDTree over most points plus a brute-force recent buffer,
    rebuilt when the buffer grows past a quarter of the tree size."""

    def __init__(self, dim: int = 3, cap: int = 4096):
        self.pts = np.empty((cap, dim))
        self.n = 0
        self.tree = None
        self.n_tree = 0

    def add(self, p) -> int:
        if self.n >= len(self.pts):
            self.pts = np.vstack([self.pts, np.empty_like(self.pts)])
        self.pts[self.n] = p
        self.n += 1
        if self.n - self.n_tree > max(64, self.n_tree // 4):
            self.tree = cKDTree(self.pts[: self.n])
            self.n_tree = self.n
        return self.n - 1

    def nearest(self, q) -> int:
        best_i, best_d = -1, np.inf
        if self.tree is not None:
            d, i = self.tree.query(q)
            best_i, best_d = int(i), float(d)
        if self.n > self.n_tree:
            buf = self.pts[self.n_tree: self.n]
            d2 = np.einsum("ij,ij->i", buf - q, buf - q)
            j = int(np.argmin(d2))
            if np.sqrt(d2[j]) < best_d:
                best_i = self.n_tree + j
        return best_i

    def radius(self, q, r: float) -> np.ndarray:
        out = []
        if self.tree is not None:
            out = self.tree.query_ball_point(q, r)
        if self.n > self.n_tree:
            buf = self.pts[self.n_tree: self.n]
            d2 = np.einsum("ij,ij->i", buf - q, buf - q)
            out = list(out) + list(np.nonzero(d2 <= r * r)[0] + self.n_tree)
        return np.asarray(out, dtype=np.int64)


def sampling_bounds(mb: MapBundle) -> Tuple[np.ndarray, np.ndarray]:
    lo = np.array([0.0, 0.0, lowest_free_z(mb.floor_m, mb.voxel_m)])
    hi = np.array([mb.size_xy, mb.size_xy, mb.ceiling_m])
    return lo, hi


def _steer(a: np.ndarray, b: np.ndarray, step: float) -> np.ndarray:
    d = b - a
    L = float(np.linalg.norm(d))
    return b.copy() if L <= step else a + d * (step / L)


def _in_bounds(p, lo, hi) -> bool:
    return bool(np.all(p >= lo - 1e-9) and np.all(p <= hi + 1e-9))


# ---------------------------------------------------------------------------- RRT-Connect

def plan_rrt_connect(mb: MapBundle, start, goal, cfg_planners, seed: int,
                     counter: EffortCounter = None) -> SamplingResult:
    """RRT-Connect (Kuffner and LaValle 2000): two trees, extend and greedy connect."""
    counter = counter if counter is not None else EffortCounter()
    seg0, samp0 = counter.segment_checks, counter.samples
    rng = np.random.default_rng(seed)
    lo, hi = sampling_bounds(mb)
    boxes = mb.boxes_inflated
    step = float(cfg_planners.rrt_range_m)
    cap_exp, cap_s = int(cfg_planners.cap_expansions), float(cfg_planners.cap_seconds)
    s = np.asarray(start, dtype=np.float64)
    g = np.asarray(goal, dtype=np.float64)
    t0 = time.perf_counter()

    def result(path, ok, reason, it):
        counter.expansions += it
        return SamplingResult(path, ok, it, 0, counter.segment_checks - seg0,
                              time.perf_counter() - t0, reason,
                              time_to_first_s=(time.perf_counter() - t0) if ok else float("nan"),
                              samples=counter.samples - samp0)

    if not (_in_bounds(s, lo, hi) and _in_bounds(g, lo, hi)):
        return result(None, False, "endpoint_out_of_bounds", 0)

    trees = []
    for root in (s, g):
        nn = NNIndex()
        nn.add(root)
        trees.append({"nn": nn, "parent": [-1]})

    def extend(tree, q):
        """Returns (status, index): status 0 trapped, 1 advanced, 2 reached."""
        nn = tree["nn"]
        i = nn.nearest(q)
        a = nn.pts[i]
        new = _steer(a, q, step)
        if np.linalg.norm(new - a) < 1e-12:
            return 2, i
        if not segment_free_boxes(a, new, boxes, counter):
            return 0, -1
        j = nn.add(new)
        tree["parent"].append(i)
        return (2 if np.array_equal(new, q) else 1), j

    def branch(tree, j):
        out = []
        while j >= 0:
            out.append(tree["nn"].pts[j].copy())
            j = tree["parent"][j]
        return out

    a_idx = 0  # tree being extended this iteration
    it = 0
    while True:
        it += 1
        if it > cap_exp:
            return result(None, False, "cap_expansions", it - 1)
        if (it & 63) == 0 and time.perf_counter() - t0 > cap_s:
            return result(None, False, "cap_seconds", it)
        q = rng.uniform(lo, hi)
        counter.samples += 1
        ta, tb = trees[a_idx], trees[1 - a_idx]
        st, j = extend(ta, q)
        if st != 0:
            q_new = ta["nn"].pts[j].copy()
            while True:
                st2, k = extend(tb, q_new)
                if st2 != 1:
                    break
            if st2 == 2:
                pa, pb = branch(ta, j), branch(tb, k)
                if a_idx == 0:
                    path = pa[::-1] + pb[1:]
                else:
                    path = pb[::-1] + pa[1:]
                return result(np.array(path), True, "", it)
        a_idx = 1 - a_idx


# ---------------------------------------------------------------------------- informed RRT*

def _rotation_to_world(s: np.ndarray, g: np.ndarray) -> np.ndarray:
    a1 = (g - s) / np.linalg.norm(g - s)
    M = np.outer(a1, np.array([1.0, 0.0, 0.0]))
    U, _, Vt = np.linalg.svd(M)
    D = np.diag([1.0, 1.0, np.linalg.det(U) * np.linalg.det(Vt.T)])
    return U @ D @ Vt




def plan_informed_rrt_star(mb: MapBundle, start, goal, cfg_planners, seed: int,
                           budget_s: float = None, counter: EffortCounter = None,
                           goal_bias: float = 0.05, max_nodes: int = 400_000,
                           checkpoints=None, prune_mode: int = 1, reject: bool = True,
                           prune_frac: float = 0.05) -> SamplingResult:
    """Informed RRT* (numba kernel in skyroute.planners._kernels.rrt_star), k-nearest rewiring as in OMPL
    (k = ceil(1.1 e (1 + 1/d) log n)), with OMPL InformedRRT*'s sample rejection and tree
    pruning: after the first solution, samples whose straight-line start-to-goal estimate through
    them is >= the best cost are rejected, and when the best cost has improved by more than
    prune_frac (5%) the tree is pruned of vertices that cannot improve it. prune_mode 1 uses the
    admissible cost-to-come ||x - start|| (OMPL default), 2 the actual cost-to-come g(x), 0 none. Runs for the full time budget and logs (t, best length) on every
    improvement. Seeded through numba's RNG, so results depend only on (seed, iterations run)."""
    from ._kernels.rrt_star import rrt_star_nb

    counter = counter if counter is not None else EffortCounter()
    lo, hi = sampling_bounds(mb)
    s = np.asarray(start, dtype=np.float64)
    g = np.asarray(goal, dtype=np.float64)
    budget = float(budget_s if budget_s is not None else cfg_planners.anytime_budget_s)
    if not (_in_bounds(s, lo, hi) and _in_bounds(g, lo, hi)):
        return SamplingResult(None, False, 0, 0, 0, 0.0, "endpoint_out_of_bounds")
    vol = float(np.prod(hi - lo))
    gamma = 2.0 * (1.0 + 1.0 / 3.0) ** (1.0 / 3.0) * (vol / (4.0 / 3.0 * np.pi)) ** (1.0 / 3.0)
    C = _rotation_to_world(s, g)
    boxes = np.ascontiguousarray(mb.boxes_inflated, dtype=np.float64)
    if len(boxes) == 0:
        boxes = np.full((1, 6), -1e9)  # far-away dummy box
        boxes[0, 3:] = -1e9 + 1
    t0 = time.perf_counter()
    ck = np.array(sorted(checkpoints) if checkpoints is not None else [budget], dtype=np.float64)
    (pts, parent, goal_idx, it, seg, samp, ct, cc, cs,
     ck_it, ck_seg, ck_samp, ck_t, ck_len, ck_path) = rrt_star_nb(
        s, g, lo, hi, boxes, float(cfg_planners.rrt_range_m), budget,
        int(cfg_planners.cap_expansions), int(seed) % (2 ** 32), float(goal_bias), gamma, C,
        1e-9, int(max_nodes), ck, int(prune_mode), bool(reject), float(prune_frac))
    wall = time.perf_counter() - t0
    snaps = []
    for c in range(len(ck)):
        snaps.append({"t_ck": float(ck[c]), "t": float(ck_t[c]), "expansions": int(ck_it[c]),
                      "segment_checks": int(ck_seg[c]), "samples": int(ck_samp[c]),
                      "path": ck_path[c, :ck_len[c]].copy() if ck_len[c] > 0 else None})
    counter.expansions += int(it)
    counter.segment_checks += int(seg)
    counter.samples += int(samp)
    curve = [(float(a), float(b)) for a, b in zip(ct, cc)]
    curve_checks = [int(x) for x in cs]
    if goal_idx < 0:
        return SamplingResult(None, False, int(it), 0, int(seg), wall, "no_path",
                              samples=int(samp), curve=curve, snapshots=snaps,
                              curve_checks=curve_checks)
    path = []
    u = int(goal_idx)
    while u >= 0:
        path.append(pts[u].copy())
        u = int(parent[u])
    return SamplingResult(np.array(path[::-1]), True, int(it), 0, int(seg), wall, "",
                          time_to_first_s=curve[0][0] if curve else float("nan"),
                          samples=int(samp), curve=curve, snapshots=snaps,
                          curve_checks=curve_checks)
