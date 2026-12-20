"""Grid planners (numba): A*, weighted A*, Lazy Theta*, 2.5D A*.

All share one binary-heap open list (lazy deletion; ties on f broken towards larger g) and the
same 26-connected move rule. A move between adjacent voxels is valid iff every voxel the straight
segment between their centres touches is free, i.e. the target voxel plus every voxel reached by
stepping a non-empty subset of the move's axes (no corner cutting). This is exactly the set of
voxels the supercover DDA in collision.line_of_sight_grid checks for that segment, so a move is
valid iff line_of_sight_grid says so (tested in tests/test_planners.py).

Internally costs are in cell units; paths are returned in world metres.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Optional

import numba as nb
import numpy as np

from ..world.collision import EffortCounter, los_cells_nb
from ..world.maps import MapBundle, world_to_cell

ST_OK, ST_NOPATH, ST_CAP_EXP, ST_CAP_TIME, ST_BAD_ENDPOINT = 0, 1, 2, 3, 4
FAIL_REASON = {ST_OK: "", ST_NOPATH: "no_path", ST_CAP_EXP: "cap_expansions",
               ST_CAP_TIME: "cap_seconds", ST_BAD_ENDPOINT: "endpoint_occupied"}


@dataclass
class PlanResult:
    path_world: Optional[np.ndarray]
    success: bool
    expansions: int
    cell_checks: int
    segment_checks: int
    wall_s: float
    fail_reason: str = ""


# ------------------------------------------------------------------------- moves

def _make_moves(dims: int):
    out = []
    rng = (-1, 0, 1)
    if dims == 3:
        for di in rng:
            for dj in rng:
                for dk in rng:
                    if di or dj or dk:
                        out.append((di, dj, dk))
    else:
        for di in rng:
            for dj in rng:
                if di or dj:
                    out.append((di, dj, 0))
    m = np.array(out, dtype=np.int64)
    return m, np.sqrt((m * m).sum(axis=1)).astype(np.float64)


MOVES26, COST26 = _make_moves(3)
MOVES8, COST8 = _make_moves(2)


@nb.njit(cache=True)
def _occ(grid, i, j, k):
    if i < 0 or j < 0 or k < 0 or i >= grid.shape[0] or j >= grid.shape[1] or k >= grid.shape[2]:
        return True
    return grid[i, j, k]


@nb.njit(cache=True)
def move_valid_nb(grid, i, j, k, di, dj, dk):
    """Valid iff all voxels reached by stepping each non-empty subset of the move's axes are free.

    Returns (valid, n_cells_checked). Checks the target voxel first.
    """
    checks = 1
    if _occ(grid, i + di, j + dj, k + dk):
        return False, checks
    for mask in range(1, 7):
        a = di if (mask & 1) else 0
        b = dj if (mask & 2) else 0
        c = dk if (mask & 4) else 0
        if (mask & 1) and di == 0:
            continue
        if (mask & 2) and dj == 0:
            continue
        if (mask & 4) and dk == 0:
            continue
        if a == di and b == dj and c == dk:
            continue  # full move, already checked
        checks += 1
        if _occ(grid, i + a, j + b, k + c):
            return False, checks
    return True, checks


# ------------------------------------------------------------------------- binary heap

@nb.njit(cache=True)
def _less(f1, g1, f2, g2):
    return f1 < f2 or (f1 == f2 and g1 > g2)


@nb.njit(cache=True)
def heap_push(hf, hg, hv, n, f, g, v):
    if n >= hv.shape[0]:
        cap = hv.shape[0] * 2
        nf = np.empty(cap, np.float64)
        ng = np.empty(cap, np.float64)
        nv = np.empty(cap, np.int64)
        nf[:n] = hf[:n]
        ng[:n] = hg[:n]
        nv[:n] = hv[:n]
        hf, hg, hv = nf, ng, nv
    i = n
    while i > 0:
        p = (i - 1) >> 1
        if _less(f, g, hf[p], hg[p]):
            hf[i] = hf[p]
            hg[i] = hg[p]
            hv[i] = hv[p]
            i = p
        else:
            break
    hf[i] = f
    hg[i] = g
    hv[i] = v
    return hf, hg, hv, n + 1


@nb.njit(cache=True)
def heap_pop(hf, hg, hv, n):
    """Remove the minimum; returns (value, f, new_size). Caller ensures n > 0."""
    v0 = hv[0]
    f0 = hf[0]
    n -= 1
    if n > 0:
        f = hf[n]
        g = hg[n]
        v = hv[n]
        i = 0
        while True:
            l = 2 * i + 1
            if l >= n:
                break
            c = l
            r = l + 1
            if r < n and _less(hf[r], hg[r], hf[l], hg[l]):
                c = r
            if _less(hf[c], hg[c], f, g):
                hf[i] = hf[c]
                hg[i] = hg[c]
                hv[i] = hv[c]
                i = c
            else:
                break
        hf[i] = f
        hg[i] = g
        hv[i] = v
    return v0, f0, n


@nb.njit(cache=True)
def _now():
    with nb.objmode(t="float64"):
        t = time.perf_counter()
    return t


# ------------------------------------------------------------------------- A* / weighted A*

@nb.njit(cache=True)
def astar_nb(grid, s, t, w, moves, costs, cap_exp, cap_s):
    nx, ny, nz = grid.shape
    N = nx * ny * nz
    t0 = _now()
    g = np.full(N, np.inf)
    parent = np.full(N, -1, np.int64)
    closed = np.zeros(N, np.bool_)
    hf = np.empty(1024, np.float64)
    hg = np.empty(1024, np.float64)
    hv = np.empty(1024, np.int64)
    n = 0
    checks = 0
    exp = 0
    si = (s[0] * ny + s[1]) * nz + s[2]
    ti = (t[0] * ny + t[1]) * nz + t[2]
    if _occ(grid, s[0], s[1], s[2]) or _occ(grid, t[0], t[1], t[2]):
        return ST_BAD_ENDPOINT, parent, exp, checks + 2, g
    checks += 2
    g[si] = 0.0
    h0 = np.sqrt(float((s[0] - t[0]) ** 2 + (s[1] - t[1]) ** 2 + (s[2] - t[2]) ** 2))
    hf, hg, hv, n = heap_push(hf, hg, hv, n, w * h0, 0.0, si)
    status = ST_NOPATH
    while n > 0:
        u, fu, n = heap_pop(hf, hg, hv, n)
        if closed[u]:
            continue
        closed[u] = True
        exp += 1
        if u == ti:
            status = ST_OK
            break
        if exp >= cap_exp:
            status = ST_CAP_EXP
            break
        if (exp & 1023) == 0 and _now() - t0 > cap_s:
            status = ST_CAP_TIME
            break
        k = u % nz
        j = (u // nz) % ny
        i = u // (nz * ny)
        gu = g[u]
        for m in range(moves.shape[0]):
            di = moves[m, 0]
            dj = moves[m, 1]
            dk = moves[m, 2]
            a = i + di
            b = j + dj
            c = k + dk
            if a < 0 or b < 0 or c < 0 or a >= nx or b >= ny or c >= nz:
                continue
            v = (a * ny + b) * nz + c
            if closed[v]:
                continue
            ok, cc = move_valid_nb(grid, i, j, k, di, dj, dk)
            checks += cc
            if not ok:
                continue
            ng = gu + costs[m]
            if ng < g[v]:
                g[v] = ng
                parent[v] = u
                h = np.sqrt(float((a - t[0]) ** 2 + (b - t[1]) ** 2 + (c - t[2]) ** 2))
                hf, hg, hv, n = heap_push(hf, hg, hv, n, ng + w * h, ng, v)
    return status, parent, exp, checks, g


# ------------------------------------------------------------------------- Lazy Theta*

@nb.njit(cache=True)
def _dist(nz, ny, u, v):
    ku = u % nz
    ju = (u // nz) % ny
    iu = u // (nz * ny)
    kv = v % nz
    jv = (v // nz) % ny
    iv = v // (nz * ny)
    return np.sqrt(float((iu - iv) ** 2 + (ju - jv) ** 2 + (ku - kv) ** 2))


@nb.njit(cache=True)
def lazy_theta_nb(grid, s, t, moves, costs, cap_exp, cap_s):
    """Lazy Theta* (Nash, Koenig and Tovey 2010) on the voxel grid, Euclidean heuristic."""
    nx, ny, nz = grid.shape
    N = nx * ny * nz
    t0 = _now()
    g = np.full(N, np.inf)
    parent = np.full(N, -1, np.int64)
    closed = np.zeros(N, np.bool_)
    hf = np.empty(1024, np.float64)
    hg = np.empty(1024, np.float64)
    hv = np.empty(1024, np.int64)
    n = 0
    checks = 0
    exp = 0
    los_checks = 0
    si = (s[0] * ny + s[1]) * nz + s[2]
    ti = (t[0] * ny + t[1]) * nz + t[2]
    if _occ(grid, s[0], s[1], s[2]) or _occ(grid, t[0], t[1], t[2]):
        return ST_BAD_ENDPOINT, parent, exp, checks + 2, g
    checks += 2
    g[si] = 0.0
    parent[si] = si
    hf, hg, hv, n = heap_push(hf, hg, hv, n, _dist(nz, ny, si, ti), 0.0, si)
    status = ST_NOPATH
    pa = np.empty(3, np.int64)
    ua = np.empty(3, np.int64)
    while n > 0:
        u, fu, n = heap_pop(hf, hg, hv, n)
        if closed[u]:
            continue
        k = u % nz
        j = (u // nz) % ny
        i = u // (nz * ny)
        # SetVertex: one (lazy) line-of-sight check per expanded vertex
        p = parent[u]
        if p != u:
            pa[2] = p % nz
            pa[1] = (p // nz) % ny
            pa[0] = p // (nz * ny)
            ua[0] = i
            ua[1] = j
            ua[2] = k
            free, cc = los_cells_nb(pa, ua, grid, 1.0)
            checks += cc
            los_checks += 1
            if not free:
                best = np.inf
                bestp = -1
                for m in range(moves.shape[0]):
                    a = i + moves[m, 0]
                    b = j + moves[m, 1]
                    c = k + moves[m, 2]
                    if a < 0 or b < 0 or c < 0 or a >= nx or b >= ny or c >= nz:
                        continue
                    v = (a * ny + b) * nz + c
                    if not closed[v]:
                        continue
                    ok, cc = move_valid_nb(grid, a, b, c, -moves[m, 0], -moves[m, 1], -moves[m, 2])
                    checks += cc
                    if not ok:
                        continue
                    cand = g[v] + costs[m]
                    if cand < best:
                        best = cand
                        bestp = v
                parent[u] = bestp
                g[u] = best
        closed[u] = True
        exp += 1
        if u == ti:
            status = ST_OK
            break
        if exp >= cap_exp:
            status = ST_CAP_EXP
            break
        if (exp & 1023) == 0 and _now() - t0 > cap_s:
            status = ST_CAP_TIME
            break
        pu = parent[u]
        gpu = g[pu]
        for m in range(moves.shape[0]):
            di = moves[m, 0]
            dj = moves[m, 1]
            dk = moves[m, 2]
            a = i + di
            b = j + dj
            c = k + dk
            if a < 0 or b < 0 or c < 0 or a >= nx or b >= ny or c >= nz:
                continue
            v = (a * ny + b) * nz + c
            if closed[v]:
                continue
            ok, cc = move_valid_nb(grid, i, j, k, di, dj, dk)
            checks += cc
            if not ok:
                continue
            # path 2 (optimistic): connect v straight to the parent of u, verified lazily
            ng = gpu + _dist(nz, ny, pu, v)
            if ng < g[v]:
                g[v] = ng
                parent[v] = pu
                h = np.sqrt(float((a - t[0]) ** 2 + (b - t[1]) ** 2 + (c - t[2]) ** 2))
                hf, hg, hv, n = heap_push(hf, hg, hv, n, ng + h, ng, v)
    return status, parent, exp, checks, g


# ------------------------------------------------------------------------- 2.5D A*

@nb.njit(cache=True)
def astar25_nb(kmin, nz, s, t, moves, costs, cw, dw, cap_exp, cap_s):
    """8-connected search over (i, j, layer). kmin[i, j] = lowest free layer of the column
    (nz if the roof is above the ceiling). From (i, j, k) a move to the neighbour column goes to
    layer max(k, kmin') (climb only as needed) or max(k_goal, kmin') (head to goal altitude).
    Climbs happen vertically in the current column before the horizontal move, descents
    vertically in the new column after it. Cost (cells): horizontal + cw * climb + dw * descent.
    """
    nx, ny = kmin.shape
    N = nx * ny * nz
    t0 = _now()
    g = np.full(N, np.inf)
    parent = np.full(N, -1, np.int64)
    closed = np.zeros(N, np.bool_)
    hf = np.empty(1024, np.float64)
    hg = np.empty(1024, np.float64)
    hv = np.empty(1024, np.int64)
    n = 0
    checks = 2
    exp = 0
    if s[2] < kmin[s[0], s[1]] or t[2] < kmin[t[0], t[1]] or s[2] >= nz or t[2] >= nz:
        return ST_BAD_ENDPOINT, parent, exp, checks, g
    si = (s[0] * ny + s[1]) * nz + s[2]
    ti = (t[0] * ny + t[1]) * nz + t[2]
    kg = t[2]
    g[si] = 0.0
    h0 = np.sqrt(float((s[0] - t[0]) ** 2 + (s[1] - t[1]) ** 2))
    h0 += cw * max(kg - s[2], 0) + dw * max(s[2] - kg, 0)
    hf, hg, hv, n = heap_push(hf, hg, hv, n, h0, 0.0, si)
    status = ST_NOPATH
    opts = np.empty(2, np.int64)
    while n > 0:
        u, fu, n = heap_pop(hf, hg, hv, n)
        if closed[u]:
            continue
        closed[u] = True
        exp += 1
        if u == ti:
            status = ST_OK
            break
        if exp >= cap_exp:
            status = ST_CAP_EXP
            break
        if (exp & 1023) == 0 and _now() - t0 > cap_s:
            status = ST_CAP_TIME
            break
        k = u % nz
        j = (u // nz) % ny
        i = u // (nz * ny)
        gu = g[u]
        for m in range(moves.shape[0]):
            di = moves[m, 0]
            dj = moves[m, 1]
            a = i + di
            b = j + dj
            if a < 0 or b < 0 or a >= nx or b >= ny:
                continue
            checks += 1
            km = kmin[a, b]
            if km >= nz:
                continue
            opts[0] = max(k, km)
            opts[1] = max(kg, km)
            nopt = 1 if opts[1] == opts[0] else 2
            for o in range(nopt):
                k2 = opts[o]
                hl = max(k, k2)  # layer of the horizontal leg
                if di != 0 and dj != 0:
                    checks += 2
                    if kmin[i + di, j] > hl or kmin[i, j + dj] > hl:
                        continue
                v = (a * ny + b) * nz + k2
                if closed[v]:
                    continue
                ng = gu + costs[m] + cw * max(k2 - k, 0) + dw * max(k - k2, 0)
                if ng < g[v]:
                    g[v] = ng
                    parent[v] = u
                    h = np.sqrt(float((a - t[0]) ** 2 + (b - t[1]) ** 2))
                    h += cw * max(kg - k2, 0) + dw * max(k2 - kg, 0)
                    hf, hg, hv, n = heap_push(hf, hg, hv, n, ng + h, ng, v)
    return status, parent, exp, checks, g


def column_kmin(hmap: np.ndarray, voxel_m: float, floor_m: float, nz: int) -> np.ndarray:
    """Lowest free layer per column from the height map (same conservative rule as voxelize)."""
    k_floor = int(np.ceil(floor_m / voxel_m - 1e-9))
    k_roof = np.ceil(hmap / voxel_m - 1e-9).astype(np.int64)
    return np.minimum(np.maximum(k_roof, k_floor), nz).astype(np.int64)


# ------------------------------------------------------------------------- Python wrappers

def _decode(idx: np.ndarray, ny: int, nz: int) -> np.ndarray:
    return np.stack([idx // (nz * ny), (idx // nz) % ny, idx % nz], axis=1)


def _trace(parent: np.ndarray, s: int, t: int) -> np.ndarray:
    out = [t]
    u = t
    while u != s:
        u = int(parent[u])
        if u < 0:
            raise RuntimeError("broken parent chain")
        out.append(u)
    return np.array(out[::-1], dtype=np.int64)


def _attach_endpoints(cells_world: np.ndarray, start: np.ndarray, goal: np.ndarray) -> np.ndarray:
    pts = [np.asarray(start, dtype=np.float64)]
    pts.extend(cells_world)
    pts.append(np.asarray(goal, dtype=np.float64))
    p = np.array(pts)
    keep = np.ones(len(p), dtype=bool)
    keep[1:] = np.linalg.norm(np.diff(p, axis=0), axis=1) > 1e-9
    return p[keep] if keep.sum() >= 2 else p[[0, -1]]


def _drop_collinear(p: np.ndarray) -> np.ndarray:
    if len(p) <= 2:
        return p
    keep = [0]
    for i in range(1, len(p) - 1):
        a = p[i] - p[keep[-1]]
        b = p[i + 1] - p[i]
        if np.linalg.norm(np.cross(a, b)) > 1e-9 * max(1.0, np.linalg.norm(a) * np.linalg.norm(b)) \
                or np.dot(a, b) < 0:
            keep.append(i)
    keep.append(len(p) - 1)
    return p[keep]


def _run(kind: str, mb: MapBundle, start, goal, cfg_planners, counter: EffortCounter = None,
         w: float = 1.0) -> PlanResult:
    v = mb.voxel_m
    grid = mb.grid
    nx, ny, nz = grid.shape
    s = world_to_cell(start, v)
    t = world_to_cell(goal, v)
    cap_exp = int(cfg_planners.cap_expansions)
    cap_s = float(cfg_planners.cap_seconds)
    t0 = time.perf_counter()
    if not (np.all(s >= 0) and np.all(s < grid.shape) and np.all(t >= 0) and np.all(t < grid.shape)):
        return PlanResult(None, False, 0, 0, 0, time.perf_counter() - t0, "endpoint_occupied")
    if kind == "astar":
        status, parent, exp, checks, _ = astar_nb(grid, s, t, float(w), MOVES26, COST26, cap_exp, cap_s)
    elif kind == "lazy_theta":
        status, parent, exp, checks, _ = lazy_theta_nb(grid, s, t, MOVES26, COST26, cap_exp, cap_s)
    elif kind == "astar25":
        kmin = column_kmin(mb.hmap, v, mb.floor_m, nz)
        status, parent, exp, checks, _ = astar25_nb(
            kmin, nz, s, t, MOVES8, COST8, float(cfg_planners.climb_weight),
            float(cfg_planners.descent_weight), cap_exp, cap_s)
    else:
        raise ValueError(kind)
    wall = time.perf_counter() - t0
    if counter is not None:
        counter.expansions += int(exp)
        counter.cell_checks += int(checks)
    if status != ST_OK:
        return PlanResult(None, False, int(exp), int(checks), 0, wall, FAIL_REASON[int(status)])
    si = (s[0] * ny + s[1]) * nz + s[2]
    ti = (t[0] * ny + t[1]) * nz + t[2]
    cells = _decode(_trace(parent, int(si), int(ti)), ny, nz)
    if kind == "astar25":
        pts = [cells[0]]
        for a, b in zip(cells[:-1], cells[1:]):
            if b[2] > a[2]:      # climb in the current column, then move
                pts.append(np.array([a[0], a[1], b[2]]))
            elif b[2] < a[2]:    # move at the current altitude, then descend
                pts.append(np.array([b[0], b[1], a[2]]))
            pts.append(b)
        cells = np.array(pts)
    world = (cells.astype(np.float64) + 0.5) * v
    path = _drop_collinear(_attach_endpoints(world, start, goal))
    wall = time.perf_counter() - t0
    return PlanResult(path, True, int(exp), int(checks), 0, wall, "")


def plan_astar(mb: MapBundle, start, goal, cfg_planners, counter: EffortCounter = None) -> PlanResult:
    return _run("astar", mb, start, goal, cfg_planners, counter, 1.0)


def plan_weighted_astar(mb: MapBundle, start, goal, cfg_planners,
                        counter: EffortCounter = None) -> PlanResult:
    return _run("astar", mb, start, goal, cfg_planners, counter, cfg_planners.weighted_astar_w)


def plan_lazy_theta(mb: MapBundle, start, goal, cfg_planners,
                    counter: EffortCounter = None) -> PlanResult:
    return _run("lazy_theta", mb, start, goal, cfg_planners, counter)


def plan_astar25(mb: MapBundle, start, goal, cfg_planners, counter: EffortCounter = None) -> PlanResult:
    return _run("astar25", mb, start, goal, cfg_planners, counter)


GRID_PLANNERS = {
    "astar": plan_astar,
    "wastar": plan_weighted_astar,
    "lazy_theta": plan_lazy_theta,
    "astar25": plan_astar25,
}


# ==================================================================================================
# Theta*, ARA*, JPS-3D
# ==================================================================================================
"""Theta*, ARA* and JPS-3D (numba), same 26-connected grid, move rule and caps as A*:

* Basic Theta* (Daniel, Nash, Koenig & Felner 2010): when expanding u, each neighbour v is
  connected to parent(u) if there is line of sight (path 2), otherwise to u (path 1).
* ARA* (Likhachev, Gordon & Thrun 2003): weighted A* with epsilon 3.0, 2.5, ..., 1.0, reusing the
  search between iterations (OPEN is rebuilt from OPEN + INCONS with the new epsilon, CLOSED is
  cleared, g-values are kept). Logs (epsilon, time, cumulative expansions, length) per iteration.
* JPS-3D: jump point search on the 26-connected grid with the no-corner-cutting rule. Pruning is
  decided locally and exactly: a neighbour n of x (reached from parent p = x - d) is pruned when
  a path from p to n inside the 3x3x3 cube around x that avoids x is strictly shorter than
  p -> x -> n (or equally long for straight moves, following the canonical ordering of JPS);
  forced neighbours are the non-natural neighbours that survive this test. Jumps continue along
  d until the goal, a node with a forced neighbour, or (for diagonal d) a node from which a
  jump along one of d's component directions succeeds. Lengths must equal A* (tested).
"""




ARA_EPS = (3.0, 2.5, 2.0, 1.5, 1.0)


# ------------------------------------------------------------------ Basic Theta*

@nb.njit(cache=True)
def theta_nb(grid, s, t, moves, costs, cap_exp, cap_s):
    nx, ny, nz = grid.shape
    N = nx * ny * nz
    t0 = _now()
    g = np.full(N, np.inf)
    parent = np.full(N, -1, np.int64)
    closed = np.zeros(N, np.bool_)
    hf = np.empty(1024)
    hg = np.empty(1024)
    hv = np.empty(1024, np.int64)
    n = 0
    checks = 0
    exp = 0
    if _occ(grid, s[0], s[1], s[2]) or _occ(grid, t[0], t[1], t[2]):
        return ST_BAD_ENDPOINT, parent, exp, checks + 2
    si = (s[0] * ny + s[1]) * nz + s[2]
    ti = (t[0] * ny + t[1]) * nz + t[2]
    g[si] = 0.0
    parent[si] = si
    pa = np.empty(3, np.int64)
    va = np.empty(3, np.int64)
    hf, hg, hv, n = heap_push(hf, hg, hv, n, np.sqrt(float((s[0] - t[0]) ** 2 + (s[1] - t[1]) ** 2 + (s[2] - t[2]) ** 2)), 0.0, si)
    status = ST_NOPATH
    while n > 0:
        u, fu, n = heap_pop(hf, hg, hv, n)
        if closed[u]:
            continue
        closed[u] = True
        exp += 1
        if u == ti:
            status = ST_OK
            break
        if exp >= cap_exp:
            status = ST_CAP_EXP
            break
        if (exp & 1023) == 0 and _now() - t0 > cap_s:
            status = ST_CAP_TIME
            break
        k = u % nz
        j = (u // nz) % ny
        i = u // (nz * ny)
        p = parent[u]
        pa[2] = p % nz
        pa[1] = (p // nz) % ny
        pa[0] = p // (nz * ny)
        for m in range(moves.shape[0]):
            a = i + moves[m, 0]
            b = j + moves[m, 1]
            c = k + moves[m, 2]
            if a < 0 or b < 0 or c < 0 or a >= nx or b >= ny or c >= nz:
                continue
            v = (a * ny + b) * nz + c
            if closed[v]:
                continue
            ok, cc = move_valid_nb(grid, i, j, k, moves[m, 0], moves[m, 1], moves[m, 2])
            checks += cc
            if not ok:
                continue
            va[0] = a
            va[1] = b
            va[2] = c
            los, cc = los_cells_nb(pa, va, grid, 1.0)
            checks += cc
            if los:
                ng = g[p] + np.sqrt(float((pa[0] - a) ** 2 + (pa[1] - b) ** 2 + (pa[2] - c) ** 2))
                par = p
            else:
                ng = g[u] + costs[m]
                par = u
            if ng < g[v]:
                g[v] = ng
                parent[v] = par
                h = np.sqrt(float((a - t[0]) ** 2 + (b - t[1]) ** 2 + (c - t[2]) ** 2))
                hf, hg, hv, n = heap_push(hf, hg, hv, n, ng + h, ng, v)
    return status, parent, exp, checks


# ------------------------------------------------------------------ ARA*

@nb.njit(cache=True)
def ara_nb(grid, s, t, moves, costs, eps_list, cap_exp, cap_s):
    """Returns (status, parent_final, log[k, 4] = (eps, t, cum_expansions, g_goal), n_log, exp, checks)."""
    nx, ny, nz = grid.shape
    N = nx * ny * nz
    t0 = _now()
    g = np.full(N, np.inf)
    parent = np.full(N, -1, np.int64)
    closed = np.zeros(N, np.bool_)
    incons = np.zeros(N, np.bool_)
    inopen = np.zeros(N, np.bool_)
    hf = np.empty(1024)
    hg = np.empty(1024)
    hv = np.empty(1024, np.int64)
    n = 0
    checks = 0
    exp = 0
    log = np.zeros((eps_list.shape[0], 4))
    nlog = 0
    if _occ(grid, s[0], s[1], s[2]) or _occ(grid, t[0], t[1], t[2]):
        return ST_BAD_ENDPOINT, parent, log, 0, exp, checks + 2
    si = (s[0] * ny + s[1]) * nz + s[2]
    ti = (t[0] * ny + t[1]) * nz + t[2]
    g[si] = 0.0
    status = ST_NOPATH
    for e_i in range(eps_list.shape[0]):
        eps = eps_list[e_i]
        # rebuild OPEN from OPEN + INCONS with the new epsilon
        n = 0
        for u in range(N):
            if (inopen[u] or incons[u]) or (e_i == 0 and u == si):
                inopen[u] = True
                incons[u] = False
                ku = u % nz
                ju = (u // nz) % ny
                iu = u // (nz * ny)
                h = np.sqrt(float((iu - t[0]) ** 2 + (ju - t[1]) ** 2 + (ku - t[2]) ** 2))
                hf, hg, hv, n = heap_push(hf, hg, hv, n, g[u] + eps * h, g[u], u)
        for u in range(N):
            closed[u] = False
        status = ST_NOPATH
        while n > 0:
            # ImprovePath: stop when f(goal) <= min f in OPEN
            u = hv[0]
            fu = hf[0]
            if not inopen[u] or hg[0] != g[u]:
                u, fu, n = heap_pop(hf, hg, hv, n)
                continue
            hgoal = 0.0
            if g[ti] + eps * hgoal <= fu:
                status = ST_OK
                break
            u, fu, n = heap_pop(hf, hg, hv, n)
            inopen[u] = False
            closed[u] = True
            exp += 1
            if exp >= cap_exp:
                status = ST_CAP_EXP
                break
            if (exp & 1023) == 0 and _now() - t0 > cap_s:
                status = ST_CAP_TIME
                break
            k = u % nz
            j = (u // nz) % ny
            i = u // (nz * ny)
            for m in range(moves.shape[0]):
                a = i + moves[m, 0]
                b = j + moves[m, 1]
                c = k + moves[m, 2]
                if a < 0 or b < 0 or c < 0 or a >= nx or b >= ny or c >= nz:
                    continue
                v = (a * ny + b) * nz + c
                ok, cc = move_valid_nb(grid, i, j, k, moves[m, 0], moves[m, 1], moves[m, 2])
                checks += cc
                if not ok:
                    continue
                ng = g[u] + costs[m]
                if ng < g[v]:
                    g[v] = ng
                    parent[v] = u
                    if closed[v]:
                        incons[v] = True
                    else:
                        inopen[v] = True
                        h = np.sqrt(float((a - t[0]) ** 2 + (b - t[1]) ** 2 + (c - t[2]) ** 2))
                        hf, hg, hv, n = heap_push(hf, hg, hv, n, ng + eps * h, ng, v)
        if status == ST_NOPATH and g[ti] < np.inf:
            status = ST_OK
        if status != ST_OK:
            break
        log[nlog, 0] = eps
        log[nlog, 1] = _now() - t0
        log[nlog, 2] = exp
        log[nlog, 3] = g[ti]
        nlog += 1
    return status, parent, log, nlog, exp, checks


# ------------------------------------------------------------------ JPS-3D

@nb.njit(cache=True)
def _cube_alt(grid, x, d, dist):
    """Shortest path lengths from p = x - d to every cell of the 3x3x3 cube around x, inside the
    cube, avoiding x (Dijkstra on 26 cells). dist[27] is written (index of offset (o+1) base 3)."""
    for q in range(27):
        dist[q] = np.inf
    pi = 13 - (d[0] * 9 + d[1] * 3 + d[2])     # cube index of p
    dist[pi] = 0.0
    done = np.zeros(27, np.bool_)
    for _ in range(27):
        best = np.inf
        u = -1
        for q in range(27):
            if not done[q] and dist[q] < best:
                best = dist[q]
                u = q
        if u < 0:
            break
        done[u] = True
        ua = u // 9 - 1
        ub = (u // 3) % 3 - 1
        uc = u % 3 - 1
        for da in range(-1, 2):
            for db in range(-1, 2):
                for dc in range(-1, 2):
                    if da == 0 and db == 0 and dc == 0:
                        continue
                    va = ua + da
                    vb = ub + db
                    vc = uc + dc
                    if va < -1 or va > 1 or vb < -1 or vb > 1 or vc < -1 or vc > 1:
                        continue
                    v = (va + 1) * 9 + (vb + 1) * 3 + (vc + 1)
                    if v == 13 or done[v]:
                        continue
                    ok, _ = move_valid_nb(grid, x[0] + ua, x[1] + ub, x[2] + uc, da, db, dc)
                    if not ok:
                        continue
                    w = np.sqrt(float(da * da + db * db + dc * dc))
                    if dist[u] + w < dist[v]:
                        dist[v] = dist[u] + w


@nb.njit(cache=True)
def _kept_neighbours(grid, x, d, moves, costs, keep, dist):
    """keep[m] = True for every neighbour x + moves[m] that survives local pruning when x was
    reached from x - d. d = (0,0,0) means the start: keep all valid moves."""
    nd = abs(d[0]) + abs(d[1]) + abs(d[2])
    for m in range(moves.shape[0]):
        keep[m] = False
    if nd == 0:
        for m in range(moves.shape[0]):
            ok, _ = move_valid_nb(grid, x[0], x[1], x[2], moves[m, 0], moves[m, 1], moves[m, 2])
            keep[m] = ok
        return
    _cube_alt(grid, x, d, dist)
    cd = np.sqrt(float(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]))
    for m in range(moves.shape[0]):
        ok, _ = move_valid_nb(grid, x[0], x[1], x[2], moves[m, 0], moves[m, 1], moves[m, 2])
        if not ok:
            continue
        q = (moves[m, 0] + 1) * 9 + (moves[m, 1] + 1) * 3 + (moves[m, 2] + 1)
        via = cd + costs[m]
        alt = dist[q]
        # canonical tie-breaking as in 2D JPS: after a straight move prune on ties, after a
        # diagonal move prune only when the alternative is strictly shorter
        if nd == 1:
            keep[m] = alt > via + 1e-9
        else:
            keep[m] = alt > via - 1e-9


@nb.njit(cache=True)
def _is_natural(d, m, moves):
    # natural neighbours: directions whose non-zero components are a non-empty subset of d's
    for a in range(3):
        if moves[m, a] != 0 and moves[m, a] != d[a]:
            return False
    return True


@nb.njit(cache=True)
def _cube_pattern(grid, x):
    pat = 0
    bit = 0
    for a in range(-1, 2):
        for b in range(-1, 2):
            for c in range(-1, 2):
                if _occ(grid, x[0] + a, x[1] + b, x[2] + c):
                    pat |= (1 << bit)
                bit += 1
    return pat


@nb.njit(cache=True)
def _dir_index(d):
    return (d[0] + 1) * 9 + (d[1] + 1) * 3 + (d[2] + 1)


@nb.njit(cache=False)   # recursive / typed-dict: numba's disk cache is unreliable here
def _kept_mask(grid, x, d, moves, costs, keep, dist, cache):
    """Bit m set = neighbour x + moves[m] kept. Cached by (3x3x3 occupancy pattern, direction):
    the pruning decision depends only on these (the move rule only reads cells inside the cube)."""
    key = _cube_pattern(grid, x) * 32 + _dir_index(d)
    if key in cache:
        return cache[key]
    _kept_neighbours(grid, x, d, moves, costs, keep, dist)
    mask = 0
    for m in range(moves.shape[0]):
        if keep[m]:
            mask |= (1 << m)
    cache[key] = mask
    return mask


@nb.njit(cache=True)
def _natural_mask(d, moves):
    mask = 0
    for m in range(moves.shape[0]):
        if _is_natural(d, m, moves):
            mask |= (1 << m)
    return mask


@nb.njit(cache=True)
def _has_forced(grid, x, d, moves, costs, keep, dist):
    _kept_neighbours(grid, x, d, moves, costs, keep, dist)
    for m in range(moves.shape[0]):
        if keep[m] and not _is_natural(d, m, moves):
            return True
    return False


@nb.njit(cache=False)   # recursive / typed-dict: numba's disk cache is unreliable here
def _jump(grid, x0, d, t, moves, costs, keep, dist, cache, counters, depth, xs, comps):
    """Jump from x0 along d; xs[depth] holds the running position. Returns True and leaves the
    jump point in xs[depth] if a jump point is found."""
    nd = abs(d[0]) + abs(d[1]) + abs(d[2])
    x = xs[depth]
    x[0] = x0[0]
    x[1] = x0[1]
    x[2] = x0[2]
    nat = _natural_mask(d, moves)
    while True:
        ok, cc = move_valid_nb(grid, x[0], x[1], x[2], d[0], d[1], d[2])
        counters[1] += cc
        if not ok:
            return False
        x[0] += d[0]
        x[1] += d[1]
        x[2] += d[2]
        counters[2] += 1
        if x[0] == t[0] and x[1] == t[1] and x[2] == t[2]:
            return True
        mask = _kept_mask(grid, x, d, moves, costs, keep, dist, cache)
        if mask & ~nat:
            return True
        if nd >= 2:
            comp = comps[depth]
            for m2 in range(1, 7):
                if ((m2 & 1) and d[0] == 0) or ((m2 & 2) and d[1] == 0) or ((m2 & 4) and d[2] == 0):
                    continue
                comp[0] = d[0] if m2 & 1 else 0
                comp[1] = d[1] if m2 & 2 else 0
                comp[2] = d[2] if m2 & 4 else 0
                if comp[0] == d[0] and comp[1] == d[1] and comp[2] == d[2]:
                    continue
                if _jump(grid, x, comp, t, moves, costs, keep, dist, cache, counters, depth + 1, xs, comps):
                    return True


@nb.njit(cache=False)   # recursive / typed-dict: numba's disk cache is unreliable here
def jps_nb(grid, s, t, moves, costs, cap_exp, cap_s, cache):
    nx, ny, nz = grid.shape
    xs = np.zeros((4, 3), np.int64)
    comps = np.zeros((4, 3), np.int64)
    N = nx * ny * nz
    t0 = _now()
    g = np.full(N, np.inf)
    parent = np.full(N, -1, np.int64)
    pdir = np.zeros((N, 3), np.int8)
    closed = np.zeros(N, np.bool_)
    hf = np.empty(1024)
    hg = np.empty(1024)
    hv = np.empty(1024, np.int64)
    n = 0
    exp = 0
    counters = np.zeros(3, np.int64)     # [unused, cell checks, jump steps]
    keep = np.zeros(moves.shape[0], np.bool_)
    dist = np.empty(27)
    comp = np.zeros(3, np.int64)
    if _occ(grid, s[0], s[1], s[2]) or _occ(grid, t[0], t[1], t[2]):
        return ST_BAD_ENDPOINT, parent, exp, 2, 0
    si = (s[0] * ny + s[1]) * nz + s[2]
    ti = (t[0] * ny + t[1]) * nz + t[2]
    g[si] = 0.0
    hf, hg, hv, n = heap_push(hf, hg, hv, n, np.sqrt(float((s[0] - t[0]) ** 2 + (s[1] - t[1]) ** 2 + (s[2] - t[2]) ** 2)), 0.0, si)
    status = ST_NOPATH
    x = np.empty(3, np.int64)
    d = np.zeros(3, np.int64)
    while n > 0:
        u, fu, n = heap_pop(hf, hg, hv, n)
        if closed[u]:
            continue
        closed[u] = True
        exp += 1
        if u == ti:
            status = ST_OK
            break
        if exp >= cap_exp:
            status = ST_CAP_EXP
            break
        if (exp & 255) == 0 and _now() - t0 > cap_s:
            status = ST_CAP_TIME
            break
        x[2] = u % nz
        x[1] = (u // nz) % ny
        x[0] = u // (nz * ny)
        d[0] = pdir[u, 0]
        d[1] = pdir[u, 1]
        d[2] = pdir[u, 2]
        kmask = _kept_mask(grid, x, d, moves, costs, keep, dist, cache)
        for m in range(moves.shape[0]):
            if not (kmask >> m) & 1:
                continue
            dm = moves[m].copy()
            if not _jump(grid, x, dm, t, moves, costs, keep, dist, cache, counters, 0, xs, comps):
                continue
            y = xs[0]
            v = (y[0] * ny + y[1]) * nz + y[2]
            if closed[v]:
                continue
            steps = max(abs(y[0] - x[0]), max(abs(y[1] - x[1]), abs(y[2] - x[2])))
            ng = g[u] + steps * costs[m]
            if ng < g[v]:
                g[v] = ng
                parent[v] = u
                pdir[v, 0] = moves[m, 0]
                pdir[v, 1] = moves[m, 1]
                pdir[v, 2] = moves[m, 2]
                h = np.sqrt(float((y[0] - t[0]) ** 2 + (y[1] - t[1]) ** 2 + (y[2] - t[2]) ** 2))
                hf, hg, hv, n = heap_push(hf, hg, hv, n, ng + h, ng, v)
    return status, parent, exp, counters[1], counters[2]


# ------------------------------------------------------------------ Python wrappers

def _finish(status, parent, mb, start, goal, s, t, exp, checks, t0, extra=None):
    nx, ny, nz = mb.grid.shape
    wall = time.perf_counter() - t0
    if status != ST_OK:
        r = PlanResult(None, False, int(exp), int(checks), 0, wall, FAIL_REASON[int(status)])
    else:
        si = (s[0] * ny + s[1]) * nz + s[2]
        ti = (t[0] * ny + t[1]) * nz + t[2]
        cells = _decode(_trace(parent, int(si), int(ti)), ny, nz)
        world = (cells.astype(np.float64) + 0.5) * mb.voxel_m
        path = _drop_collinear(_attach_endpoints(world, start, goal))
        r = PlanResult(path, True, int(exp), int(checks), 0, time.perf_counter() - t0, "")
    r.extra = extra or {}
    return r


def _endpoints(mb, start, goal):
    s = world_to_cell(start, mb.voxel_m)
    t = world_to_cell(goal, mb.voxel_m)
    ok = np.all(s >= 0) and np.all(s < mb.grid.shape) and np.all(t >= 0) and np.all(t < mb.grid.shape)
    return s, t, ok


def plan_theta(mb: MapBundle, start, goal, cfg_planners) -> PlanResult:
    t0 = time.perf_counter()
    s, t, ok = _endpoints(mb, start, goal)
    if not ok:
        return PlanResult(None, False, 0, 0, 0, 0.0, "endpoint_occupied")
    st, parent, exp, checks = theta_nb(mb.grid, s, t, MOVES26, COST26, int(cfg_planners.cap_expansions),
                                       float(cfg_planners.cap_seconds))
    return _finish(st, parent, mb, start, goal, s, t, exp, checks, t0)


def plan_ara(mb: MapBundle, start, goal, cfg_planners) -> PlanResult:
    """result.extra["log"] = [(eps, t_s, cumulative_expansions, length_m), ...] per iteration."""
    t0 = time.perf_counter()
    s, t, ok = _endpoints(mb, start, goal)
    if not ok:
        return PlanResult(None, False, 0, 0, 0, 0.0, "endpoint_occupied")
    st, parent, log, nlog, exp, checks = ara_nb(mb.grid, s, t, MOVES26, COST26, np.array(ARA_EPS),
                                                int(cfg_planners.cap_expansions), float(cfg_planners.cap_seconds))
    lg = [(float(log[i, 0]), float(log[i, 1]), int(log[i, 2]), float(log[i, 3]) * mb.voxel_m) for i in range(nlog)]
    final_ok = st == ST_OK and nlog == len(ARA_EPS)
    return _finish(st if final_ok or st != ST_OK else ST_NOPATH, parent, mb, start, goal, s, t, exp, checks,
                   t0, {"log": lg})


_JPS_CACHE = None


def _jps_cache():
    """Pruning-mask cache shared by all queries of a process (keys depend only on the local
    occupancy pattern and the direction, so it is valid for every map)."""
    global _JPS_CACHE
    if _JPS_CACHE is None:
        from numba import types
        from numba.typed import Dict
        _JPS_CACHE = Dict.empty(key_type=types.int64, value_type=types.int64)
    return _JPS_CACHE


def plan_jps(mb: MapBundle, start, goal, cfg_planners) -> PlanResult:
    t0 = time.perf_counter()
    s, t, ok = _endpoints(mb, start, goal)
    if not ok:
        return PlanResult(None, False, 0, 0, 0, 0.0, "endpoint_occupied")
    st, parent, exp, checks, steps = jps_nb(mb.grid, s, t, MOVES26, COST26, int(cfg_planners.cap_expansions),
                                            float(cfg_planners.cap_seconds), _jps_cache())
    # jump points are joined by straight grid moves: expand them into cells for the path
    r = _finish(st, parent, mb, start, goal, s, t, exp, checks, t0, {"jump_steps": int(steps)})
    return r
