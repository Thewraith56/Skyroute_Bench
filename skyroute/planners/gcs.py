"""GCS: shortest path through a convex box decomposition of free space (Marcucci, Umenberger, Parrilo,
Tedrake 2024, "Shortest paths in graphs of convex sets"), solved with Drake (Tedrake et al.).

Free-space decomposition: the free voxels of the 3 m map are greedily merged into axis-aligned boxes
(grow along x, then y, then z, each box only over free, unassigned voxels). A box is a union of free
voxels, so any segment inside it is free on exact geometry (conservative rasterisation). Boxes are
adjacent when they touch on a face with positive overlap area.

GCS: Drake's GraphOfConvexSets with the direct shortest-path formulation (each box vertex holds an
entry and an exit point), convex relaxation + randomised rounding, solved with the open-source solver
bundled with Drake (Clarabel; no MOSEK). The returned path is validated on exact geometry.
Two limitations: the relaxation is loose with the open-source solver, so rounding can pick a poor box
sequence; and a path visits each box at most once, which can force detours with large boxes.

Drake has no Windows build: this module runs under Linux or WSL.
"""
from __future__ import annotations

import time

import numba as nb
import numpy as np

from .grid import PlanResult
from ..world.maps import MapBundle


@nb.njit(cache=True)
def greedy_boxes_nb(grid, max_xy):
    """Greedy 3D merge of free voxels into boxes. Returns (n, boxes[n, 6]) with integer cell ranges
    [i0, j0, k0, i1, j1, k1) (half open)."""
    nx, ny, nz = grid.shape
    used = np.zeros((nx, ny, nz), np.bool_)
    out = np.empty((nx * ny * nz // 2 + 16, 6), np.int64)
    n = 0
    for k in range(nz):
        for j in range(ny):
            for i in range(nx):
                if grid[i, j, k] or used[i, j, k]:
                    continue
                i1 = i + 1
                while i1 < nx and i1 - i < max_xy and not grid[i1, j, k] and not used[i1, j, k]:
                    i1 += 1
                j1 = j + 1
                while j1 < ny and j1 - j < max_xy:
                    ok = True
                    for a in range(i, i1):
                        if grid[a, j1, k] or used[a, j1, k]:
                            ok = False
                            break
                    if not ok:
                        break
                    j1 += 1
                k1 = k + 1
                while k1 < nz:
                    ok = True
                    for a in range(i, i1):
                        for b in range(j, j1):
                            if grid[a, b, k1] or used[a, b, k1]:
                                ok = False
                                break
                        if not ok:
                            break
                    if not ok:
                        break
                    k1 += 1
                for a in range(i, i1):
                    for b in range(j, j1):
                        for c in range(k, k1):
                            used[a, b, c] = True
                if n >= out.shape[0]:
                    break
                out[n, 0] = i
                out[n, 1] = j
                out[n, 2] = k
                out[n, 3] = i1
                out[n, 4] = j1
                out[n, 5] = k1
                n += 1
    return n, out[:n].copy()


@nb.njit(cache=True)
def adjacency_nb(b):
    """Pairs (u, v), u < v, of boxes touching on a face with positive overlap area."""
    n = b.shape[0]
    cap = 16 * n + 16
    out = np.empty((cap, 2), np.int64)
    m = 0
    for u in range(n):
        for v in range(u + 1, n):
            touch = 0
            ok = True
            for a in range(3):
                lo = max(b[u, a], b[v, a])
                hi = min(b[u, a + 3], b[v, a + 3])
                if hi < lo:
                    ok = False
                    break
                if hi == lo:
                    touch += 1
            if ok and touch == 1:
                if m >= cap:
                    big = np.empty((cap * 2, 2), np.int64)
                    big[:m] = out[:m]
                    out = big
                    cap *= 2
                out[m, 0] = u
                out[m, 1] = v
                m += 1
    return out[:m].copy()


MAX_BOX_XY_CELLS = 10


def decompose(mb: MapBundle, max_xy: int = MAX_BOX_XY_CELLS):
    """(boxes_world[n, 6] as (xlo, ylo, zlo, xhi, yhi, zhi), boxes_cells, adjacency pairs).
    Boxes are at most max_xy voxels wide in x and y: GCS cannot visit a set twice, so very large
    boxes can force detours; smaller boxes let a path pass a region more than once."""
    n, bc = greedy_boxes_nb(mb.grid, int(max_xy))
    adj = adjacency_nb(bc)
    bw = bc.astype(np.float64) * mb.voxel_m
    return bw, bc, adj


def _containing(bw, p):
    ins = np.all((bw[:, :3] <= p + 1e-9) & (p - 1e-9 <= bw[:, 3:]), axis=1)
    return np.flatnonzero(ins)


def plan_gcs(mb: MapBundle, start, goal, cfg_planners, decomp=None, max_rounded_paths: int = 200,
                    solver: str = "clarabel", relaxation: bool = True,
                    max_rounding_trials: int = 2000) -> PlanResult:
    """Shortest path in GCS (Marcucci et al. 2024), direct formulation with Drake's GraphOfConvexSets:
    each box vertex holds (x_in, x_out), both in the box, with cost |x_out - x_in|; an edge u -> v
    requires x_out(u) = x_in(v) (the crossing point lies on the shared face). Start and goal are point
    vertices. Convex relaxation + randomised rounding, then the convex restriction on the rounded path.
    relaxation=False solves the exact mixed-integer problem instead (needs a MI-capable solver)."""
    from pydrake.geometry.optimization import (GraphOfConvexSets, GraphOfConvexSetsOptions, HPolyhedron,
                                               Point)
    from pydrake.solvers import Binding, ClarabelSolver, L2NormCost, LinearEqualityConstraint, ScsSolver
    t0 = time.perf_counter()
    bw, bc, adj = decomp if decomp is not None else decompose(mb)
    s = np.asarray(start, dtype=np.float64)
    g = np.asarray(goal, dtype=np.float64)
    cs, cg = _containing(bw, s), _containing(bw, g)
    if len(cs) == 0 or len(cg) == 0:
        return PlanResult(None, False, 0, 0, 0, time.perf_counter() - t0, "endpoint_occupied")
    G = GraphOfConvexSets()
    V = []
    A = np.hstack([-np.eye(3), np.eye(3)])
    for b in bw:
        lo = np.concatenate([b[:3], b[:3]])
        hi = np.concatenate([b[3:], b[3:]])
        v = G.AddVertex(HPolyhedron.MakeBox(lo, hi))
        v.AddCost(Binding[L2NormCost](L2NormCost(A, np.zeros(3)), v.x()))
        V.append(v)
    vs = G.AddVertex(Point(s), "source")
    vt = G.AddVertex(Point(g), "target")
    Aeq = np.hstack([np.eye(3), -np.eye(3)])

    def link(u_out, v_in, e):
        import numpy as _np
        e.AddConstraint(Binding[LinearEqualityConstraint](LinearEqualityConstraint(Aeq, _np.zeros(3)),
                                                          _np.concatenate([u_out, v_in])))

    for u, w in adj:
        for a, b_ in ((int(u), int(w)), (int(w), int(u))):
            e = G.AddEdge(V[a], V[b_])
            link(e.xu()[3:], e.xv()[:3], e)
    for i in cs:
        e = G.AddEdge(vs, V[int(i)])
        link(e.xu(), e.xv()[:3], e)
    for i in cg:
        e = G.AddEdge(V[int(i)], vt)
        link(e.xu()[3:], e.xv(), e)
    opts = GraphOfConvexSetsOptions()
    opts.convex_relaxation = bool(relaxation)
    opts.preprocessing = True
    opts.max_rounded_paths = int(max_rounded_paths)
    opts.max_rounding_trials = int(max_rounding_trials)
    opts.solver = ClarabelSolver() if solver == "clarabel" else ScsSolver()
    t_build = time.perf_counter() - t0
    res = G.SolveShortestPath(vs, vt, opts)
    wall = time.perf_counter() - t0
    if not res.is_success():
        r = PlanResult(None, False, 0, 0, 0, wall, "gcs_" + str(res.get_solution_result()).split(".")[-1])
        r.extra = {"boxes": len(bw), "edges": len(adj), "build_s": t_build}
        return r
    # walk the chosen edges from the source
    flows = {}
    for e in G.Edges():
        phi = res.GetSolution(e.phi()) if hasattr(e, "phi") else 0.0
        flows.setdefault(e.u().id(), []).append((float(phi), e))
    pts = [s]
    cur = vs
    seen = set()
    while cur.id() != vt.id() and cur.id() not in seen:
        seen.add(cur.id())
        out = [x for x in flows.get(cur.id(), []) if x[0] > 0.5]
        if not out:
            break
        e = max(out, key=lambda x: x[0])[1]
        nxt = e.v()
        if nxt.id() == vt.id():
            pts.append(g)
        else:
            xv = res.GetSolution(nxt.x())
            pts.append(np.asarray(xv[:3]))
            pts.append(np.asarray(xv[3:]))
        cur = nxt
    if cur.id() != vt.id():
        r = PlanResult(None, False, 0, 0, 0, wall, "gcs_path_extraction")
        r.extra = {"boxes": len(bw), "edges": len(adj), "build_s": t_build}
        return r
    p = np.array(pts, dtype=np.float64)
    keep = np.ones(len(p), dtype=bool)
    keep[1:] = np.linalg.norm(np.diff(p, axis=0), axis=1) > 1e-9
    p = p[keep]
    r = PlanResult(p, True, 0, 0, 0, wall, "")
    r.extra = {"boxes": len(bw), "edges": len(adj), "build_s": t_build, "cost": float(res.get_optimal_cost())}
    return r
