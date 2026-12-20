"""3D Field D* (Carsten, Ferguson, Stentz 2006), interpolation-based, used as a static planner.

Nodes are voxel centres of the 3 m grid. Around a node, the dual cells are the cubes spanned by
2x2x2 voxel centres. A straight segment from a node to a point on an edge of one of its dual cells
stays inside the union of the voxels of that cell (or face, or edge), so with the same free-space
rule as the grid A* moves (skyroute.planners.grid.move_valid_nb: all voxels of the 2x2x2 block free for a
3D move, of the 2x2 square for a face move, both voxels for an axis move) every interpolated
segment is collision-free on the conservative voxel map, and the returned path is also validated on
exact geometry.

Value update (the 3D Field D* interpolation): g(s) = min over the dual-cell edges e = (a, b) visible
from s of  min_t  cost(s -> a + t (b - a)) + (1 - t) g(a) + t g(b),  t in [0, 1]. Candidate edges per
node: the 6 axis neighbours (plain moves), the 2 far edges of each free face containing s
(face-crossing moves) and the 3 edges at the far corner of each free cube containing s (cube-crossing
moves). Edges are unit length in cell units, so the inner minimisation has a closed form.

Costs (cell units): plain variant: segment length. Climb variant: length + climb_weight * max(dz, 0)
+ descent_weight * max(-dz, 0), the 2.5D A* weights (config planners.cost_2p5d), piecewise linear in
t, so the closed form applies on each piece.

Search: backward best-first search from the goal with key g + 0.5 x Euclidean distance to the start
(an admissible heuristic for both variants since the climb terms are non-negative; the weight 0.5
keeps the interpolated values from re-improving after expansion, which with weight 1 caused endless
reopening on some queries). Expanded nodes are not updated again. Stops when the start is expanded.

Path extraction: from the start, repeatedly move to the point (on an edge of a free dual cell / face
containing the current point) that minimises segment cost + interpolated g, as long as that value
strictly decreases; otherwise step to the best neighbouring node. The path reaches the goal node.
"""
from __future__ import annotations

import time

import numba as nb
import numpy as np

from .grid import (ST_BAD_ENDPOINT, ST_CAP_EXP, ST_CAP_TIME, ST_NOPATH, ST_OK, FAIL_REASON,
                            PlanResult, _attach_endpoints, _drop_collinear, _now, _occ, heap_pop, heap_push)
from ..world.maps import MapBundle, world_to_cell

INF = np.inf


@nb.njit(cache=True)
def _seg_cost(px, py, pz, qx, qy, qz, cw, dw):
    dx = qx - px
    dy = qy - py
    dz = qz - pz
    L = np.sqrt(dx * dx + dy * dy + dz * dz)
    if dz > 0:
        return L + cw * dz
    return L - dw * dz


@nb.njit(cache=True)
def _min_line(px, py, pz, ax, ay, az, bx, by, bz, ga, gb, cw, dw):
    """min over t in [0,1] of seg_cost(P, A + t(B - A)) + (1 - t) ga + t gb, with |B - A| = 1.
    Returns (value, t)."""
    if ga == INF and gb == INF:
        return INF, 0.0
    if ga == INF:
        return _seg_cost(px, py, pz, bx, by, bz, cw, dw) + gb, 1.0
    if gb == INF:
        return _seg_cost(px, py, pz, ax, ay, az, cw, dw) + ga, 0.0
    ex = bx - ax
    ey = by - ay
    ez = bz - az
    # Q(t) = A + t e ; |Q - P|^2 = |A - P|^2 + 2 t (A - P).e + t^2  (|e| = 1)
    wx = ax - px
    wy = ay - py
    wz = az - pz
    t0 = -(wx * ex + wy * ey + wz * ez)
    h2 = wx * wx + wy * wy + wz * wz - t0 * t0
    if h2 < 0.0:
        h2 = 0.0
    h = np.sqrt(h2)
    # dz(t) = wz + t ez ; breakpoint where dz = 0
    lo_t = 0.0
    hi_t = 1.0
    best = INF
    best_t = 0.0
    # candidate pieces: [0, tb] and [tb, 1] if a breakpoint lies inside
    tb = -1.0
    if ez != 0.0:
        tb = -wz / ez
    nb_ = 1
    split = 0.0 < tb < 1.0
    if split:
        nb_ = 2
    d = gb - ga
    for k in range(nb_):
        if split:
            a_ = 0.0 if k == 0 else tb
            b_ = tb if k == 0 else 1.0
        else:
            a_ = lo_t
            b_ = hi_t
        tm = 0.5 * (a_ + b_)
        dzm = wz + tm * ez
        # linear coefficient of t on this piece: d (interpolation) + climb/descent slope
        alpha = d
        if dzm > 0:
            alpha += cw * ez
        elif dzm < 0:
            alpha -= dw * ez
        # minimise sqrt(h^2 + (t - t0)^2) + alpha t
        if abs(alpha) < 1.0:
            if h > 0.0:
                ts = t0 - alpha * h / np.sqrt(1.0 - alpha * alpha)
            else:
                ts = t0
        elif alpha >= 1.0:
            ts = a_
        else:
            ts = b_
        for tt in (a_, b_, min(max(ts, a_), b_)):
            v = _seg_cost(px, py, pz, ax + tt * ex, ay + tt * ey, az + tt * ez, cw, dw) + ga + tt * d
            if v < best:
                best = v
                best_t = tt
    return best, best_t


@nb.njit(cache=True)
def _gi(g, ny, nz, i, j, k, nx):
    if i < 0 or j < 0 or k < 0 or i >= nx or j >= ny or k >= nz:
        return INF
    return g[(i * ny + j) * nz + k]


@nb.njit(cache=True)
def _cube_free(grid, i, j, k, sx, sy, sz):
    for a in range(2):
        for b in range(2):
            for c in range(2):
                if _occ(grid, i + a * sx, j + b * sy, k + c * sz):
                    return False
    return True


@nb.njit(cache=True)
def _node_value(grid, g, i, j, k, cw, dw):
    """Field D* value of node (i, j, k) from current g values. Returns (value, checks)."""
    nx, ny, nz = grid.shape
    best = INF
    checks = 0
    px = float(i)
    py = float(j)
    pz = float(k)
    # axis neighbours
    for ax in range(3):
        for sgn in (-1, 1):
            a = i + (sgn if ax == 0 else 0)
            b = j + (sgn if ax == 1 else 0)
            c = k + (sgn if ax == 2 else 0)
            checks += 1
            if _occ(grid, a, b, c):
                continue
            gv = _gi(g, ny, nz, a, b, c, nx)
            if gv < INF:
                v = _seg_cost(px, py, pz, float(a), float(b), float(c), cw, dw) + gv
                if v < best:
                    best = v
    # faces (2D squares) containing the node: for each axis pair and sign pair
    for fa in range(3):
        for fb in range(fa + 1, 3):
            for sa in (-1, 1):
                for sb in (-1, 1):
                    ax0 = i + (sa if fa == 0 else 0)
                    ay0 = j + (sa if fa == 1 else 0)
                    az0 = k + (sa if fa == 2 else 0)
                    bx0 = i + (sb if fb == 0 else 0)
                    by0 = j + (sb if fb == 1 else 0)
                    bz0 = k + (sb if fb == 2 else 0)
                    cx = ax0 + bx0 - i
                    cy = ay0 + by0 - j
                    cz = az0 + bz0 - k
                    checks += 3
                    if _occ(grid, ax0, ay0, az0) or _occ(grid, bx0, by0, bz0) or _occ(grid, cx, cy, cz):
                        continue
                    gc = _gi(g, ny, nz, cx, cy, cz, nx)
                    ga_ = _gi(g, ny, nz, ax0, ay0, az0, nx)
                    gb_ = _gi(g, ny, nz, bx0, by0, bz0, nx)
                    if ga_ < INF or gc < INF:
                        v, _t = _min_line(px, py, pz, float(ax0), float(ay0), float(az0), float(cx), float(cy),
                                          float(cz), ga_, gc, cw, dw)
                        if v < best:
                            best = v
                    if gb_ < INF or gc < INF:
                        v, _t = _min_line(px, py, pz, float(bx0), float(by0), float(bz0), float(cx), float(cy),
                                          float(cz), gb_, gc, cw, dw)
                        if v < best:
                            best = v
    # cubes containing the node: 3 edges at the far corner
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                checks += 7
                if not _cube_free(grid, i, j, k, sx, sy, sz):
                    continue
                fx = i + sx
                fy = j + sy
                fz = k + sz
                gf = _gi(g, ny, nz, fx, fy, fz, nx)
                for e in range(3):
                    ax_ = fx - (sx if e == 0 else 0)
                    ay_ = fy - (sy if e == 1 else 0)
                    az_ = fz - (sz if e == 2 else 0)
                    ge = _gi(g, ny, nz, ax_, ay_, az_, nx)
                    v, _t = _min_line(px, py, pz, float(ax_), float(ay_), float(az_), float(fx), float(fy), float(fz),
                                      ge, gf, cw, dw)
                    if v < best:
                        best = v
    return best, checks


@nb.njit(cache=True)
def field_dstar_nb(grid, s, t, cw, dw, cap_exp, cap_s, hw=0.5):
    """Backward search from goal t to start s. Returns (status, g, expansions, checks, reopen)."""
    nx, ny, nz = grid.shape
    N = nx * ny * nz
    t0 = _now()
    g = np.full(N, INF)
    closed = np.zeros(N, np.bool_)
    hf = np.empty(1024)
    hg = np.empty(1024)
    hv = np.empty(1024, np.int64)
    n = 0
    exp = 0
    checks = 0
    reopen = 0
    if _occ(grid, s[0], s[1], s[2]) or _occ(grid, t[0], t[1], t[2]):
        return ST_BAD_ENDPOINT, g, exp, 2, reopen
    si = (s[0] * ny + s[1]) * nz + s[2]
    ti = (t[0] * ny + t[1]) * nz + t[2]
    g[ti] = 0.0
    h0 = np.sqrt(float((s[0] - t[0]) ** 2 + (s[1] - t[1]) ** 2 + (s[2] - t[2]) ** 2))
    hf, hg, hv, n = heap_push(hf, hg, hv, n, hw * h0, 0.0, ti)
    status = ST_NOPATH
    while n > 0:
        u, fu, n = heap_pop(hf, hg, hv, n)
        if closed[u]:
            continue
        closed[u] = True
        exp += 1
        if u == si:
            status = ST_OK
            break
        if exp >= cap_exp:
            status = ST_CAP_EXP
            break
        if (exp & 255) == 0 and _now() - t0 > cap_s:
            status = ST_CAP_TIME
            break
        k = u % nz
        j = (u // nz) % ny
        i = u // (nz * ny)
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                for dk in (-1, 0, 1):
                    if di == 0 and dj == 0 and dk == 0:
                        continue
                    a = i + di
                    b = j + dj
                    c = k + dk
                    if a < 0 or b < 0 or c < 0 or a >= nx or b >= ny or c >= nz:
                        continue
                    if grid[a, b, c]:
                        continue
                    v = (a * ny + b) * nz + c
                    if closed[v]:
                        continue
                    val, ch = _node_value(grid, g, a, b, c, cw, dw)
                    checks += ch
                    if val < g[v] - 1e-12:
                        g[v] = val
                        if closed[v]:
                            closed[v] = False
                            reopen += 1
                        h = np.sqrt(float((a - s[0]) ** 2 + (b - s[1]) ** 2 + (c - s[2]) ** 2))
                        hf, hg, hv, n = heap_push(hf, hg, hv, n, val + hw * h, val, v)
    return status, g, exp, checks, reopen


@nb.njit(cache=True)
def _point_value(grid, g, p, cw, dw, out):
    """Best next point from point p (on a node or on a unit grid edge): minimise segment cost +
    interpolated g over the edges of the free dual cubes / faces containing p. Writes the target into
    out and returns its value (INF if none)."""
    nx, ny, nz = grid.shape
    best = INF
    bi = np.floor(p).astype(np.int64)
    # integer axes of p (coordinates that are whole numbers)
    isint = np.zeros(3, np.bool_)
    for a in range(3):
        isint[a] = abs(p[a] - np.round(p[a])) < 1e-9
        if isint[a]:
            bi[a] = int(np.round(p[a]))
    # candidate cube lower corners: for integer axes {bi-1, bi}, for the free axis {bi}
    lo = np.empty(3, np.int64)
    nchoices = np.empty(3, np.int64)
    for a in range(3):
        nchoices[a] = 2 if isint[a] else 1
    for ca in range(nchoices[0]):
        for cb in range(nchoices[1]):
            for cc in range(nchoices[2]):
                lo[0] = bi[0] - (1 - ca if isint[0] else 0)
                lo[1] = bi[1] - (1 - cb if isint[1] else 0)
                lo[2] = bi[2] - (1 - cc if isint[2] else 0)
                if lo[0] < 0 or lo[1] < 0 or lo[2] < 0 or lo[0] + 1 >= nx or lo[1] + 1 >= ny or lo[2] + 1 >= nz:
                    continue
                cube_ok = _cube_free(grid, lo[0], lo[1], lo[2], 1, 1, 1)
                # 12 edges of this cube: axis e, fixed offsets on the other two axes
                for e in range(3):
                    o1 = (e + 1) % 3
                    o2 = (e + 2) % 3
                    for f1 in range(2):
                        for f2 in range(2):
                            A = np.empty(3)
                            A[e] = lo[e]
                            A[o1] = lo[o1] + f1
                            A[o2] = lo[o2] + f2
                            B = A.copy()
                            B[e] += 1
                            # skip the edge that contains p
                            on = abs(p[o1] - A[o1]) < 1e-9 and abs(p[o2] - A[o2]) < 1e-9 and \
                                A[e] - 1e-9 <= p[e] <= B[e] + 1e-9
                            if on:
                                continue
                            # free-space rule: on a common face of the cube -> face voxels free; else cube free
                            ok = cube_ok
                            if not ok:
                                for fax in range(3):
                                    if abs(p[fax] - A[fax]) < 1e-9 and abs(p[fax] - B[fax]) < 1e-9 and \
                                            (abs(p[fax] - lo[fax]) < 1e-9 or abs(p[fax] - lo[fax] - 1) < 1e-9):
                                        # face perpendicular to fax at coordinate p[fax]
                                        u1 = (fax + 1) % 3
                                        u2 = (fax + 2) % 3
                                        q = np.empty(3, np.int64)
                                        q[fax] = int(np.round(p[fax]))
                                        fr = True
                                        for x1 in range(2):
                                            for x2 in range(2):
                                                q[u1] = lo[u1] + x1
                                                q[u2] = lo[u2] + x2
                                                if _occ(grid, q[0], q[1], q[2]):
                                                    fr = False
                                        if fr:
                                            ok = True
                            if not ok:
                                continue
                            ga = _gi(g, ny, nz, int(A[0]), int(A[1]), int(A[2]), nx)
                            gb = _gi(g, ny, nz, int(B[0]), int(B[1]), int(B[2]), nx)
                            if _occ(grid, int(A[0]), int(A[1]), int(A[2])):
                                ga = INF
                            if _occ(grid, int(B[0]), int(B[1]), int(B[2])):
                                gb = INF
                            v, tt = _min_line(p[0], p[1], p[2], A[0], A[1], A[2], B[0], B[1], B[2], ga, gb, cw, dw)
                            if v < best:
                                best = v
                                for a in range(3):
                                    out[a] = A[a] + tt * (B[a] - A[a])
    return best


@nb.njit(cache=True)
def _interp_g(grid, g, p):
    """g at a node or at a point on a unit grid edge (linear interpolation)."""
    nx, ny, nz = grid.shape
    bi = np.empty(3, np.int64)
    frac_ax = -1
    for a in range(3):
        r = np.round(p[a])
        if abs(p[a] - r) < 1e-9:
            bi[a] = int(r)
        else:
            bi[a] = int(np.floor(p[a]))
            frac_ax = a
    ga = _gi(g, ny, nz, bi[0], bi[1], bi[2], nx)
    if frac_ax < 0:
        return ga
    bj = bi.copy()
    bj[frac_ax] += 1
    gb = _gi(g, ny, nz, bj[0], bj[1], bj[2], nx)
    t = p[frac_ax] - bi[frac_ax]
    if ga == INF or gb == INF:
        return INF
    return (1 - t) * ga + t * gb


@nb.njit(cache=True)
def extract_nb(grid, g, s, t, cw, dw, max_steps):
    nx, ny, nz = grid.shape
    path = np.empty((max_steps + 2, 3))
    p = np.array([float(s[0]), float(s[1]), float(s[2])])
    path[0] = p
    npts = 1
    cur = _interp_g(grid, g, p)
    out = np.empty(3)
    fallback = 0
    for _ in range(max_steps):
        if abs(p[0] - t[0]) < 1e-9 and abs(p[1] - t[1]) < 1e-9 and abs(p[2] - t[2]) < 1e-9:
            return path[:npts].copy(), fallback, True
        v = _point_value(grid, g, p, cw, dw, out)
        gq = _interp_g(grid, g, out)
        if v < INF and gq < cur - 1e-9:
            p = out.copy()
            cur = gq
        else:
            # step to the best neighbouring node by A*-move rules
            fallback += 1
            best = INF
            bn = np.empty(3)
            bi = np.empty(3, np.int64)
            for a in range(3):
                bi[a] = int(np.round(p[a]))
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    for dk in (-1, 0, 1):
                        if di == 0 and dj == 0 and dk == 0:
                            continue
                        a_ = bi[0] + di
                        b_ = bi[1] + dj
                        c_ = bi[2] + dk
                        gv = _gi(g, ny, nz, a_, b_, c_, nx)
                        if gv == INF or _occ(grid, a_, b_, c_):
                            continue
                        val = _seg_cost(p[0], p[1], p[2], float(a_), float(b_), float(c_), cw, dw) + gv
                        if val < best and gv < cur - 1e-9:
                            best = val
                            bn[0] = a_
                            bn[1] = b_
                            bn[2] = c_
            if best == INF:
                return path[:npts].copy(), fallback, False
            p = bn.copy()
            cur = _interp_g(grid, g, p)
        path[npts] = p
        npts += 1
    return path[:npts].copy(), fallback, False


def plan_field_dstar(mb: MapBundle, start, goal, cfg_planners, climb: bool = False) -> PlanResult:
    t0 = time.perf_counter()
    s = world_to_cell(start, mb.voxel_m)
    t = world_to_cell(goal, mb.voxel_m)
    if not (np.all(s >= 0) and np.all(s < mb.grid.shape) and np.all(t >= 0) and np.all(t < mb.grid.shape)):
        return PlanResult(None, False, 0, 0, 0, 0.0, "endpoint_occupied")
    cw = float(cfg_planners.climb_weight) if climb else 0.0
    dw = float(cfg_planners.descent_weight) if climb else 0.0
    st, g, exp, checks, reopen = field_dstar_nb(mb.grid, s, t, cw, dw, int(cfg_planners.cap_expansions),
                                                float(cfg_planners.cap_seconds))
    if st != ST_OK:
        r = PlanResult(None, False, int(exp), int(checks), 0, time.perf_counter() - t0, FAIL_REASON[int(st)])
        r.extra = {"reopen": int(reopen)}
        return r
    pts, fallback, reached = extract_nb(mb.grid, g, s, t, cw, dw, 200000)
    if not reached:
        r = PlanResult(None, False, int(exp), int(checks), 0, time.perf_counter() - t0, "extraction_failed")
        r.extra = {"reopen": int(reopen), "fallback_steps": int(fallback)}
        return r
    world = (pts + 0.5) * mb.voxel_m
    path = _drop_collinear(_attach_endpoints(world, start, goal))
    r = PlanResult(path, True, int(exp), int(checks), 0, time.perf_counter() - t0, "")
    r.extra = {"reopen": int(reopen), "fallback_steps": int(fallback),
               "g_start_m": float(g[(s[0] * mb.grid.shape[1] + s[1]) * mb.grid.shape[2] + s[2]] * mb.voxel_m)}
    return r
