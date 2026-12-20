"""Map-free planning: optimistic D* Lite (Koenig, Likhachev 2002) with a simulated range sensor.

* Known map: starts all free except the floor layers (bounds). Unknown space is assumed free.
* Sensor: at every step `n_rays` rays on a Fibonacci sphere are cast from the drone's cell centre
  up to the sensor range with a voxel DDA against the TRUE grid. The first occupied voxel along a
  ray is marked occupied in the known map; voxels before it are (already) free. Occlusion is
  intentional.
* Planner: D* Lite (Koenig and Likhachev 2002, optimised version: one priority queue, key
  modifier km, search from the goal) on the same 26-connected moves as the grid planners. A move
  u -> u+d is valid iff every voxel u+T for T a subset of the move's axes (including u and u+d)
  is free, which makes edge costs symmetric. When voxels become occupied, the rhs-values of all
  vertices whose edges touch them are recomputed from their successors.
* Tie-breaking: edge costs carry a tiny deterministic symmetric perturbation
  (base * (1 + 1e-7 * r(u, v)), r in [0, 1)), so the optimal path is unique and the executed path
  does not depend on how ties are broken. This lets the identity check require D* Lite and A* replanning
  from scratch to produce identical executed paths. Lengths are reported unperturbed.
* The drone moves one cell per step; executed length is accumulated (start point -> start cell
  centre -> ... -> goal cell centre -> goal point). Failure when executed length exceeds
  max_path_factor x the full-map A* length of the query.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Optional

import numba as nb
import numpy as np

from ..planners.grid import COST26, MOVES26, _now
from ..world.maps import MapBundle, world_to_cell

PERTURB = 1e-7


@dataclass
class MapFreeResult:
    path_world: Optional[np.ndarray]
    success: bool
    fail_reason: str
    executed_length: float
    replans: int
    expansions: int
    cell_checks: int
    wall_s: float
    cells: Optional[np.ndarray] = None       # executed cell sequence (for the identity check)
    unsensed_blocks: int = 0                 # moves refused by the true map (expected 0)
    max_step_expansions: int = 0             # largest number of expansions in any single step
    max_step_s: float = 0.0                  # largest wall-clock of any single step


def fibonacci_sphere(n: int) -> np.ndarray:
    i = np.arange(n, dtype=np.float64) + 0.5
    phi = np.arccos(1.0 - 2.0 * i / n)
    theta = np.pi * (1.0 + 5.0 ** 0.5) * i
    return np.stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)], axis=1)


# ------------------------------------------------------------------ helpers (numba)

@nb.njit(cache=True)
def _occ(grid, i, j, k):
    if i < 0 or j < 0 or k < 0 or i >= grid.shape[0] or j >= grid.shape[1] or k >= grid.shape[2]:
        return True
    return grid[i, j, k]


@nb.njit(cache=True)
def _mix(x):
    # splitmix64 finaliser on uint64
    x = (x ^ (x >> np.uint64(30))) * np.uint64(0xBF58476D1CE4E5B9)
    x = (x ^ (x >> np.uint64(27))) * np.uint64(0x94D049BB133111EB)
    return x ^ (x >> np.uint64(31))


@nb.njit(cache=True)
def _perturb(u, v):
    a = min(u, v)
    b = max(u, v)
    h = _mix(np.uint64(a) * np.uint64(0x9E3779B97F4A7C15) + np.uint64(b))
    return float(h >> np.uint64(11)) / 9007199254740992.0   # [0, 1)


@nb.njit(cache=True)
def _move_ok(grid, i, j, k, di, dj, dk):
    """All voxels (i,j,k)+T, T subset of the move's axes (incl. empty and full), are free.
    Returns (ok, checks)."""
    checks = 0
    for mask in range(8):
        if (mask & 1) and di == 0:
            continue
        if (mask & 2) and dj == 0:
            continue
        if (mask & 4) and dk == 0:
            continue
        a = i + (di if (mask & 1) else 0)
        b = j + (dj if (mask & 2) else 0)
        c = k + (dk if (mask & 4) else 0)
        checks += 1
        if _occ(grid, a, b, c):
            return False, checks
    return True, checks


@nb.njit(cache=True)
def _cost(grid, u, m, moves, costs, ny, nz):
    """Perturbed cost of move m from vertex u in `grid`; inf if invalid. Returns (cost, v, checks)."""
    k = u % nz
    j = (u // nz) % ny
    i = u // (nz * ny)
    di = moves[m, 0]
    dj = moves[m, 1]
    dk = moves[m, 2]
    a = i + di
    b = j + dj
    c = k + dk
    if a < 0 or b < 0 or c < 0 or a >= grid.shape[0] or b >= grid.shape[1] or c >= grid.shape[2]:
        return np.inf, -1, 0
    v = (a * ny + b) * nz + c
    ok, ch = _move_ok(grid, i, j, k, di, dj, dk)
    if not ok:
        return np.inf, v, ch
    return costs[m] * (1.0 + PERTURB * _perturb(u, v)), v, ch


@nb.njit(cache=True)
def _h(u, v, ny, nz):
    ku = u % nz
    ju = (u // nz) % ny
    iu = u // (nz * ny)
    kv = v % nz
    jv = (v // nz) % ny
    iv = v // (nz * ny)
    return np.sqrt(float((iu - iv) ** 2 + (ju - jv) ** 2 + (ku - kv) ** 2))


# ------------------------------------------------------------------ sensor

@nb.njit(cache=True)
def sense_nb(true_grid, known, ci, cj, ck, dirs, range_cells, newly, n_new):
    """Cast rays from the centre of cell (ci,cj,ck); mark the first occupied voxel of each ray
    (within range) in `known`. Newly marked voxels are appended to `newly`.
    Returns (n_new, cell_checks)."""
    checks = 0
    p0 = np.array([ci + 0.5, cj + 0.5, ck + 0.5])
    idx = np.empty(3, np.int64)
    step = np.zeros(3, np.int64)
    tmax = np.empty(3)
    tdel = np.empty(3)
    for r in range(dirs.shape[0]):
        for a in range(3):
            idx[a] = (ci, cj, ck)[a]
            d = dirs[r, a]
            if d > 0:
                step[a] = 1
                tmax[a] = (idx[a] + 1 - p0[a]) / d
                tdel[a] = 1.0 / d
            elif d < 0:
                step[a] = -1
                tmax[a] = (idx[a] - p0[a]) / d
                tdel[a] = -1.0 / d
            else:
                step[a] = 0
                tmax[a] = np.inf
                tdel[a] = np.inf
        while True:
            # advance one axis at a time (lowest tmax; ties resolved x, y, z)
            a = 0
            if tmax[1] < tmax[a]:
                a = 1
            if tmax[2] < tmax[a]:
                a = 2
            t_enter = tmax[a]
            if t_enter > range_cells:
                break
            idx[a] += step[a]
            tmax[a] += tdel[a]
            checks += 1
            i, j, k = idx[0], idx[1], idx[2]
            if i < 0 or j < 0 or k < 0 or i >= true_grid.shape[0] or j >= true_grid.shape[1] \
                    or k >= true_grid.shape[2]:
                break
            if true_grid[i, j, k]:
                if not known[i, j, k]:
                    known[i, j, k] = True
                    newly[n_new, 0] = i
                    newly[n_new, 1] = j
                    newly[n_new, 2] = k
                    n_new += 1
                break
    return n_new, checks


# ------------------------------------------------------------------ priority queue (2-part keys)

@nb.njit(cache=True)
def _lt(a1, a2, b1, b2):
    return a1 < b1 or (a1 == b1 and a2 < b2)


@nb.njit(cache=True)
def _push(h1, h2, hv, n, k1, k2, v):
    if n >= hv.shape[0]:
        cap = hv.shape[0] * 2
        n1 = np.empty(cap)
        n2 = np.empty(cap)
        nv = np.empty(cap, np.int64)
        n1[:n] = h1[:n]
        n2[:n] = h2[:n]
        nv[:n] = hv[:n]
        h1, h2, hv = n1, n2, nv
    i = n
    while i > 0:
        p = (i - 1) >> 1
        if _lt(k1, k2, h1[p], h2[p]):
            h1[i] = h1[p]
            h2[i] = h2[p]
            hv[i] = hv[p]
            i = p
        else:
            break
    h1[i] = k1
    h2[i] = k2
    hv[i] = v
    return h1, h2, hv, n + 1


@nb.njit(cache=True)
def _pop(h1, h2, hv, n):
    n -= 1
    if n > 0:
        k1 = h1[n]
        k2 = h2[n]
        v = hv[n]
        i = 0
        while True:
            l = 2 * i + 1
            if l >= n:
                break
            c = l
            if l + 1 < n and _lt(h1[l + 1], h2[l + 1], h1[l], h2[l]):
                c = l + 1
            if _lt(h1[c], h2[c], k1, k2):
                h1[i] = h1[c]
                h2[i] = h2[c]
                hv[i] = hv[c]
                i = c
            else:
                break
        h1[i] = k1
        h2[i] = k2
        hv[i] = v
    return n


# ------------------------------------------------------------------ D* Lite

@nb.njit(cache=True)
def dstar_lite_nb(true_grid, known, s0, goal, dirs, range_cells, moves, costs, max_len_cells,
                  max_steps):
    """Returns (status, cells[:n_steps+1], n_steps, exec_len_cells, replans, expansions,
    cell_checks, unsensed). status: 0 ok, 1 no path in known map, 2 exceeded max length,
    3 step cap."""
    nx, ny, nz = known.shape
    N = nx * ny * nz
    g = np.full(N, np.inf)
    rhs = np.full(N, np.inf)
    key1 = np.full(N, np.inf)    # current key of a vertex in the open list (for lazy deletion)
    key2 = np.full(N, np.inf)
    inq = np.zeros(N, np.bool_)
    h1 = np.empty(4096)
    h2 = np.empty(4096)
    hv = np.empty(4096, np.int64)
    n = 0
    newly = np.empty((dirs.shape[0] + 64, 3), np.int64)
    cells = np.empty((max_steps + 1, 3), np.int64)
    exp = 0
    checks = 0
    replans = 0
    unsensed = 0
    km = 0.0

    s_start = (s0[0] * ny + s0[1]) * nz + s0[2]
    s_goal = (goal[0] * ny + goal[1]) * nz + goal[2]
    s_last = s_start
    rhs[s_goal] = 0.0
    key1[s_goal] = _h(s_start, s_goal, ny, nz)
    key2[s_goal] = 0.0
    inq[s_goal] = True
    h1, h2, hv, n = _push(h1, h2, hv, n, key1[s_goal], 0.0, s_goal)

    # initial scan before the first plan
    n_new, ch = sense_nb(true_grid, known, s0[0], s0[1], s0[2], dirs, range_cells, newly, 0)
    checks += ch

    status = 0
    steps = 0
    exec_len = 0.0
    cells[0, 0] = s0[0]
    cells[0, 1] = s0[1]
    cells[0, 2] = s0[2]
    have_mark = False
    exp_mark = 0
    t_mark = 0.0
    max_step_exp = 0
    max_step_t = 0.0
    first = True
    while True:
        # per-step statistics (a step = plan/repair + one move + one scan)
        if have_mark:
            de = exp - exp_mark
            dt = _now() - t_mark
            if de > max_step_exp:
                max_step_exp = de
            if dt > max_step_t:
                max_step_t = dt
        have_mark = True
        exp_mark = exp
        t_mark = _now()
        if n_new > 0 or first:
            if not first:
                replans += 1
                km += _h(s_last, s_start, ny, nz)
                s_last = s_start
            first = False
            # vertices whose edges touch a newly occupied voxel: its 3x3x3 neighbourhood
            for t in range(n_new):
                ci = newly[t, 0]
                cj = newly[t, 1]
                ck = newly[t, 2]
                for di in range(-1, 2):
                    for dj in range(-1, 2):
                        for dk in range(-1, 2):
                            a = ci + di
                            b = cj + dj
                            c = ck + dk
                            if a < 0 or b < 0 or c < 0 or a >= nx or b >= ny or c >= nz:
                                continue
                            u = (a * ny + b) * nz + c
                            if u == s_goal:
                                continue
                            best = np.inf
                            for m in range(moves.shape[0]):
                                cst, v, cc = _cost(known, u, m, moves, costs, ny, nz)
                                checks += cc
                                if cst < np.inf and cst + g[v] < best:
                                    best = cst + g[v]
                            rhs[u] = best
                            # UpdateVertex(u)
                            if g[u] != rhs[u]:
                                mn = min(g[u], rhs[u])
                                key1[u] = mn + _h(s_start, u, ny, nz) + km
                                key2[u] = mn
                                inq[u] = True
                                h1, h2, hv, n = _push(h1, h2, hv, n, key1[u], key2[u], u)
                            else:
                                inq[u] = False
            n_new = 0
            # ComputeShortestPath
            while True:
                # drop stale heap entries
                while n > 0 and (not inq[hv[0]] or h1[0] != key1[hv[0]] or h2[0] != key2[hv[0]]):
                    n = _pop(h1, h2, hv, n)
                ms = min(g[s_start], rhs[s_start])
                ks1 = ms + km   # + h(s_start, s_start) = 0
                ks2 = ms
                if n == 0:
                    break
                if not (_lt(h1[0], h2[0], ks1, ks2) or rhs[s_start] > g[s_start]):
                    break
                u = hv[0]
                ko1 = h1[0]
                ko2 = h2[0]
                mn = min(g[u], rhs[u])
                kn1 = mn + _h(s_start, u, ny, nz) + km
                kn2 = mn
                exp += 1
                if _lt(ko1, ko2, kn1, kn2):
                    key1[u] = kn1
                    key2[u] = kn2
                    n = _pop(h1, h2, hv, n)
                    h1, h2, hv, n = _push(h1, h2, hv, n, kn1, kn2, u)
                    continue
                n = _pop(h1, h2, hv, n)
                inq[u] = False
                if g[u] > rhs[u]:
                    g[u] = rhs[u]
                    for m in range(moves.shape[0]):
                        cst, s, cc = _cost(known, u, m, moves, costs, ny, nz)
                        checks += cc
                        if s < 0 or s == s_goal or cst == np.inf:
                            continue
                        if cst + g[u] < rhs[s]:
                            rhs[s] = cst + g[u]
                            mn2 = min(g[s], rhs[s])
                            if g[s] != rhs[s]:
                                key1[s] = mn2 + _h(s_start, s, ny, nz) + km
                                key2[s] = mn2
                                inq[s] = True
                                h1, h2, hv, n = _push(h1, h2, hv, n, key1[s], key2[s], s)
                            else:
                                inq[s] = False
                else:
                    g[u] = np.inf
                    # u and its predecessors: recompute rhs from successors
                    for mm in range(moves.shape[0] + 1):
                        if mm < moves.shape[0]:
                            cst0, s, cc = _cost(known, u, mm, moves, costs, ny, nz)
                            checks += cc
                            if s < 0:
                                continue
                        else:
                            s = u
                        if s == s_goal:
                            continue
                        best = np.inf
                        for m in range(moves.shape[0]):
                            cst, v, cc = _cost(known, s, m, moves, costs, ny, nz)
                            checks += cc
                            if cst < np.inf and cst + g[v] < best:
                                best = cst + g[v]
                        rhs[s] = best
                        if g[s] != rhs[s]:
                            mn2 = min(g[s], rhs[s])
                            key1[s] = mn2 + _h(s_start, s, ny, nz) + km
                            key2[s] = mn2
                            inq[s] = True
                            h1, h2, hv, n = _push(h1, h2, hv, n, key1[s], key2[s], s)
                        else:
                            inq[s] = False
        if s_start == s_goal:
            break
        if rhs[s_start] == np.inf:
            status = 1
            break
        # move: argmin over successors of c + g (fixed move order breaks exact ties)
        best = np.inf
        bm = -1
        bv = -1
        for m in range(moves.shape[0]):
            cst, v, cc = _cost(known, s_start, m, moves, costs, ny, nz)
            checks += cc
            if cst < np.inf and cst + g[v] < best:
                best = cst + g[v]
                bm = m
                bv = v
        if bm < 0:
            status = 1
            break
        k = s_start % nz
        j = (s_start // nz) % ny
        i = s_start // (nz * ny)
        ok, cc = _move_ok(true_grid, i, j, k, moves[bm, 0], moves[bm, 1], moves[bm, 2])
        checks += cc
        if not ok:
            # the move would touch an unsensed occupied voxel: mark it (as if felt) and replan
            unsensed += 1
            for mask in range(8):
                if (mask & 1) and moves[bm, 0] == 0:
                    continue
                if (mask & 2) and moves[bm, 1] == 0:
                    continue
                if (mask & 4) and moves[bm, 2] == 0:
                    continue
                a = i + (moves[bm, 0] if (mask & 1) else 0)
                b = j + (moves[bm, 1] if (mask & 2) else 0)
                c = k + (moves[bm, 2] if (mask & 4) else 0)
                if true_grid[a, b, c] and not known[a, b, c]:
                    known[a, b, c] = True
                    newly[n_new, 0] = a
                    newly[n_new, 1] = b
                    newly[n_new, 2] = c
                    n_new += 1
            continue
        s_start = bv
        steps += 1
        exec_len += costs[bm]
        cells[steps, 0] = i + moves[bm, 0]
        cells[steps, 1] = j + moves[bm, 1]
        cells[steps, 2] = k + moves[bm, 2]
        if exec_len > max_len_cells:
            status = 2
            break
        if steps >= max_steps:
            status = 3
            break
        n_new, ch = sense_nb(true_grid, known, cells[steps, 0], cells[steps, 1], cells[steps, 2],
                             dirs, range_cells, newly, 0)
        checks += ch
    if have_mark:
        de = exp - exp_mark
        dt = _now() - t_mark
        if de > max_step_exp:
            max_step_exp = de
        if dt > max_step_t:
            max_step_t = dt
    return (status, cells[: steps + 1].copy(), steps, exec_len, replans, exp, checks, unsensed,
            max_step_exp, max_step_t)


# ------------------------------------------------------------------ A* replanning baseline

@nb.njit(cache=True)
def _astar_perturbed(known, s, t, moves, costs):
    """Forward A* on the known map with the same perturbed costs. Returns (first move index or
    -1, expansions, checks)."""
    nx, ny, nz = known.shape
    N = nx * ny * nz
    g = np.full(N, np.inf)
    parent = np.full(N, -1, np.int64)
    pm = np.full(N, -1, np.int64)
    closed = np.zeros(N, np.bool_)
    h1 = np.empty(4096)
    h2 = np.empty(4096)
    hv = np.empty(4096, np.int64)
    n = 0
    exp = 0
    checks = 0
    g[s] = 0.0
    h1, h2, hv, n = _push(h1, h2, hv, n, _h(s, t, ny, nz), 0.0, s)
    found = False
    while n > 0:
        u = hv[0]
        n = _pop(h1, h2, hv, n)
        if closed[u]:
            continue
        closed[u] = True
        exp += 1
        if u == t:
            found = True
            break
        for m in range(moves.shape[0]):
            cst, v, cc = _cost(known, u, m, moves, costs, ny, nz)
            checks += cc
            if cst == np.inf or closed[v]:
                continue
            ng = g[u] + cst
            if ng < g[v]:
                g[v] = ng
                parent[v] = u
                pm[v] = m
                h1, h2, hv, n = _push(h1, h2, hv, n, ng + _h(v, t, ny, nz), ng, v)
    if not found:
        return -1, exp, checks
    v = t
    while parent[v] != s:
        v = parent[v]
    return pm[v], exp, checks


@nb.njit(cache=True)
def astar_replan_nb(true_grid, known, s0, goal, dirs, range_cells, moves, costs, max_len_cells,
                    max_steps):
    """Same loop as dstar_lite_nb but plans from scratch with A* at every step."""
    nx, ny, nz = known.shape
    newly = np.empty((dirs.shape[0] + 64, 3), np.int64)
    cells = np.empty((max_steps + 1, 3), np.int64)
    s = (s0[0] * ny + s0[1]) * nz + s0[2]
    t = (goal[0] * ny + goal[1]) * nz + goal[2]
    exp = 0
    checks = 0
    replans = 0
    status = 0
    steps = 0
    exec_len = 0.0
    unsensed = 0
    cells[0, 0] = s0[0]
    cells[0, 1] = s0[1]
    cells[0, 2] = s0[2]
    n_new, ch = sense_nb(true_grid, known, s0[0], s0[1], s0[2], dirs, range_cells, newly, 0)
    checks += ch
    have_mark = False
    exp_mark = 0
    t_mark = 0.0
    max_step_exp = 0
    max_step_t = 0.0
    while s != t:
        # per-step statistics (a step = plan/repair + one move + one scan)
        if have_mark:
            de = exp - exp_mark
            dt = _now() - t_mark
            if de > max_step_exp:
                max_step_exp = de
            if dt > max_step_t:
                max_step_t = dt
        have_mark = True
        exp_mark = exp
        t_mark = _now()
        if n_new > 0 and steps > 0:
            replans += 1
        m, e, c = _astar_perturbed(known, s, t, moves, costs)
        exp += e
        checks += c
        if m < 0:
            status = 1
            break
        k = s % nz
        j = (s // nz) % ny
        i = s // (nz * ny)
        ok, cc = _move_ok(true_grid, i, j, k, moves[m, 0], moves[m, 1], moves[m, 2])
        checks += cc
        if not ok:
            unsensed += 1
            n_new = 0
            for mask in range(8):
                if (mask & 1) and moves[m, 0] == 0:
                    continue
                if (mask & 2) and moves[m, 1] == 0:
                    continue
                if (mask & 4) and moves[m, 2] == 0:
                    continue
                a = i + (moves[m, 0] if (mask & 1) else 0)
                b = j + (moves[m, 1] if (mask & 2) else 0)
                c2 = k + (moves[m, 2] if (mask & 4) else 0)
                if true_grid[a, b, c2] and not known[a, b, c2]:
                    known[a, b, c2] = True
                    n_new += 1
            continue
        s = ((i + moves[m, 0]) * ny + (j + moves[m, 1])) * nz + (k + moves[m, 2])
        steps += 1
        exec_len += costs[m]
        cells[steps, 0] = i + moves[m, 0]
        cells[steps, 1] = j + moves[m, 1]
        cells[steps, 2] = k + moves[m, 2]
        if exec_len > max_len_cells:
            status = 2
            break
        if steps >= max_steps:
            status = 3
            break
        n_new, ch = sense_nb(true_grid, known, cells[steps, 0], cells[steps, 1], cells[steps, 2],
                             dirs, range_cells, newly, 0)
        checks += ch
    if have_mark:
        de = exp - exp_mark
        dt = _now() - t_mark
        if de > max_step_exp:
            max_step_exp = de
        if dt > max_step_t:
            max_step_t = dt
    return (status, cells[: steps + 1].copy(), steps, exec_len, replans, exp, checks, unsensed,
            max_step_exp, max_step_t)


# ------------------------------------------------------------------ Python wrapper

_FAIL = {0: "", 1: "no_path_known_map", 2: "exceeded_max_path_factor", 3: "step_cap"}


def run_map_free(mb: MapBundle, start, goal, sensor_range_m: float, n_rays: int,
                 reference_length: float, max_path_factor: float, method: str = "dstar") -> MapFreeResult:
    v = mb.voxel_m
    s0 = world_to_cell(start, v)
    gc = world_to_cell(goal, v)
    known = np.zeros_like(mb.grid)
    k_floor = int(np.ceil(mb.floor_m / v - 1e-9))
    known[:, :, :k_floor] = True              # floor bounds are known
    dirs = fibonacci_sphere(int(n_rays))
    s_pt = np.asarray(start, dtype=np.float64)
    g_pt = np.asarray(goal, dtype=np.float64)
    attach = (np.linalg.norm(s_pt - (s0 + 0.5) * v) + np.linalg.norm(g_pt - (gc + 0.5) * v))
    max_len_cells = (max_path_factor * reference_length - attach) / v
    max_steps = int(max_len_cells) + 2
    fn = dstar_lite_nb if method == "dstar" else astar_replan_nb
    t0 = time.perf_counter()
    status, cells, steps, L, replans, exp, checks, unsensed, mse, mst = fn(
        mb.grid, known, s0.astype(np.int64), gc.astype(np.int64), dirs,
        float(sensor_range_m) / v, MOVES26, COST26, float(max_len_cells), max_steps)
    wall = time.perf_counter() - t0
    world = (cells.astype(np.float64) + 0.5) * v
    exec_len = L * v + attach
    path = np.vstack([s_pt[None], world, g_pt[None]])
    keep = np.ones(len(path), dtype=bool)
    keep[1:] = np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-9
    path = path[keep]
    ok = status == 0
    return MapFreeResult(path_world=path if ok else None, success=ok, fail_reason=_FAIL[int(status)],
                     executed_length=float(exec_len), replans=int(replans), expansions=int(exp),
                     cell_checks=int(checks), wall_s=wall, cells=cells,
                     unsensed_blocks=int(unsensed), max_step_expansions=int(mse),
                     max_step_s=float(mst))
