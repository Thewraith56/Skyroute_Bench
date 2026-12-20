"""Approximate 3D visibility graph, used only to check the quality of the near-optimal reference.

Nodes: start, goal, and points every `spacing` metres along every edge of every inflated box
(vertical edges from the floor up to min(roof, ceiling), roof edges at the roof height if it is
below the ceiling, and the ceiling crossing of taller boxes), kept only if they are not strictly
inside another inflated box and lie inside the flyable volume. In 3D, shortest paths around boxes
bend on box edges, so restricting bends to these points gives a path that is valid and slightly
longer than the true shortest path (the gap shrinks with the spacing).

Search: A* over the complete graph with lazy edge evaluation (an edge u-v is collision-checked
with the exact segment test only when u is expanded); nodes are pruned to the ellipsoid
|s-x| + |x-g| <= upper_bound (a known valid path length), which cannot remove any node of a
path shorter than the bound.
"""
from __future__ import annotations

import numba as nb
import numpy as np

from ..world.collision import _point_free_boxes_nb, _segment_free_boxes_nb


def edge_nodes(boxes: np.ndarray, floor_m: float, ceiling_m: float, size_xy: float,
               spacing: float = 2.0, with_edges: bool = False):
    """Nodes every `spacing` m along the box edges. With with_edges=True also returns, for every
    node, the two end points of the edge it lies on (used by the edge-sliding refinement)."""
    pts, ea, eb = [], [], []
    for b in boxes:
        x0, y0, _, x1, y1, h = b
        top = min(h, ceiling_m)
        corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        # vertical edges
        if top > floor_m:
            n = max(1, int(np.ceil((top - floor_m) / spacing)))
            zs = np.linspace(floor_m, top, n + 1)
            for cx, cy in corners:
                for z in zs:
                    pts.append((cx, cy, z))
                    ea.append((cx, cy, floor_m))
                    eb.append((cx, cy, top))
        # roof edges (only if the roof is below the ceiling)
        if floor_m <= h <= ceiling_m:
            for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
                L = np.hypot(bx - ax, by - ay)
                n = max(1, int(np.ceil(L / spacing)))
                for t in np.linspace(0.0, 1.0, n + 1):
                    pts.append((ax + t * (bx - ax), ay + t * (by - ay), h))
                    ea.append((ax, ay, h))
                    eb.append((bx, by, h))
    if not pts:
        z = np.zeros((0, 3))
        return (z, z, z) if with_edges else z
    P = np.array(pts)
    EA = np.array(ea)
    EB = np.array(eb)
    # no rounding: rounding can move a node 1e-10 m inside a box
    _, first = np.unique(P, axis=0, return_index=True)
    first = np.sort(first)
    P, EA, EB = P[first], EA[first], EB[first]
    inb = ((P[:, 0] >= 0) & (P[:, 0] <= size_xy) & (P[:, 1] >= 0) & (P[:, 1] <= size_xy)
           & (P[:, 2] >= floor_m) & (P[:, 2] <= ceiling_m))
    P, EA, EB = P[inb], EA[inb], EB[inb]
    keep = np.array([_point_free_boxes_nb(p, boxes, 1e-9) for p in P], dtype=bool)
    if with_edges:
        return P[keep], EA[keep], EB[keep]
    return P[keep]


def _free_interval(a, d, t0, boxes, eps=1e-9):
    """Largest interval [lo, hi] within [0, 1] containing t0 on the segment a + t d that does not
    enter the interior of any box (exact slab test per box)."""
    lo, hi = 0.0, 1.0
    for b in boxes:
        tmin, tmax = -np.inf, np.inf
        inside = True
        for k in range(3):
            if abs(d[k]) < 1e-15:
                if not (b[k] + eps < a[k] < b[k + 3] - eps):
                    inside = False
                    break
            else:
                u = (b[k] + eps - a[k]) / d[k]
                v = (b[k + 3] - eps - a[k]) / d[k]
                if u > v:
                    u, v = v, u
                tmin, tmax = max(tmin, u), min(tmax, v)
        if not inside or tmin >= tmax:
            continue
        # excluded open interval (tmin, tmax)
        if tmax <= t0 + 1e-12:
            lo = max(lo, tmax)
        elif tmin >= t0 - 1e-12:
            hi = min(hi, tmin)
        else:
            return t0, t0            # node itself inside (should not happen): keep it fixed
    return lo, hi


def refine_on_edges(path: np.ndarray, A: np.ndarray, B: np.ndarray, boxes: np.ndarray = None):
    """Let every interior waypoint slide along its edge (p_i = A_i + t_i (B_i - A_i)) and minimise
    the total length (convex in t for a fixed edge sequence). Each t_i is bounded to the free part
    of its edge around the initial node (parts of an edge inside a neighbouring box are excluded)
    when `boxes` is given, otherwise to [0, 1]. Returns the new path."""
    from scipy.optimize import minimize
    n = len(path) - 2
    if n <= 0:
        return path.copy()
    D = B - A
    L = np.linalg.norm(D, axis=1)
    t0 = np.where(L > 1e-12, np.einsum("ij,ij->i", path[1:-1] - A, D) / np.maximum(L * L, 1e-24), 0.0)
    t0 = np.clip(t0, 0.0, 1.0)
    if boxes is not None:
        bounds = [_free_interval(A[i], D[i], t0[i], boxes) for i in range(n)]
    else:
        bounds = [(0.0, 1.0)] * n

    def pts(t):
        P = path.copy()
        P[1:-1] = A + t[:, None] * D
        return P

    def f(t):
        P = pts(t)
        seg = np.diff(P, axis=0)
        ln = np.linalg.norm(seg, axis=1)
        val = ln.sum()
        u = seg / np.maximum(ln, 1e-12)[:, None]
        # d/dt_i of |P_i - P_{i-1}| + |P_{i+1} - P_i| = (u_{i-1} - u_i) . D_i
        grad = np.einsum("ij,ij->i", u[:-1] - u[1:], D)
        return val, grad

    res = minimize(f, t0, jac=True, method="L-BFGS-B", bounds=bounds,
                   options={"maxiter": 500, "ftol": 1e-12, "gtol": 1e-10})
    return pts(res.x)


@nb.njit(cache=True)
def _lazy_astar(nodes, s, g, boxes, eps):
    """nodes[0] = start, nodes[1] = goal. Returns (length, parent array, expansions, checks)."""
    n = nodes.shape[0]
    gval = np.full(n, np.inf)
    parent = np.full(n, -1, np.int64)
    closed = np.zeros(n, np.bool_)
    gval[0] = 0.0
    exp = 0
    checks = 0
    while True:
        # select the open node with smallest f (n is small after ellipse pruning: linear scan)
        u = -1
        best = np.inf
        for i in range(n):
            if not closed[i] and gval[i] < np.inf:
                dx = nodes[i, 0] - nodes[1, 0]
                dy = nodes[i, 1] - nodes[1, 1]
                dz = nodes[i, 2] - nodes[1, 2]
                f = gval[i] + np.sqrt(dx * dx + dy * dy + dz * dz)
                if f < best:
                    best = f
                    u = i
        if u < 0:
            return np.inf, parent, exp, checks
        closed[u] = True
        exp += 1
        if u == 1:
            return gval[1], parent, exp, checks
        for v in range(n):
            if closed[v]:
                continue
            dx = nodes[v, 0] - nodes[u, 0]
            dy = nodes[v, 1] - nodes[u, 1]
            dz = nodes[v, 2] - nodes[u, 2]
            c = np.sqrt(dx * dx + dy * dy + dz * dz)
            if gval[u] + c >= gval[v]:
                continue
            checks += 1
            if _segment_free_boxes_nb(nodes[u], nodes[v], boxes, eps):
                gval[v] = gval[u] + c
                parent[v] = u


def visgraph_shortest(start, goal, boxes: np.ndarray, floor_m: float, ceiling_m: float,
                      size_xy: float, upper_bound: float, spacing: float = 2.0,
                      nodes_cache=None, return_edges: bool = False):
    """Shortest path through the approximate visibility graph. Returns (length, path, info);
    with return_edges=True and nodes_cache=(P, EA, EB), info also holds the edge end points of
    the path's interior waypoints ("edge_a", "edge_b")."""
    s = np.asarray(start, dtype=np.float64)
    g = np.asarray(goal, dtype=np.float64)
    if nodes_cache is None:
        nodes_cache = edge_nodes(boxes, floor_m, ceiling_m, size_xy, spacing, with_edges=return_edges)
    if return_edges:
        P, EA, EB = nodes_cache
    else:
        P = nodes_cache
        EA = EB = None
    if len(P):
        d = np.linalg.norm(P - s, axis=1) + np.linalg.norm(P - g, axis=1)
        sel = d <= upper_bound + 1e-6
        P = P[sel]
        if EA is not None:
            EA, EB = EA[sel], EB[sel]
    nodes = np.vstack([s[None], g[None], P])
    L, parent, exp, checks = _lazy_astar(nodes, 0, 1, np.ascontiguousarray(boxes), 1e-9)
    if not np.isfinite(L):
        return np.inf, None, {"nodes": len(nodes), "expansions": int(exp), "segment_checks": int(checks)}
    idx = [1]
    while idx[-1] != 0:
        idx.append(int(parent[idx[-1]]))
    idx = idx[::-1]
    path = nodes[idx]
    info = {"nodes": len(nodes), "expansions": int(exp), "segment_checks": int(checks)}
    if EA is not None:
        inner = np.array(idx[1:-1], dtype=np.int64) - 2
        info["edge_a"] = EA[inner]
        info["edge_b"] = EB[inner]
    return float(L), path, info
