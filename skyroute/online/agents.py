"""Map-free agents, all with the same sensor, optimistic known map, move set, edge-cost nudge and
fail rule as D* Lite (skyroute.online.dstar_lite). RTAA* (Koenig, Likhachev 2006), LSS-LRTA* (Koenig, Sun
2009), VFH (Borenstein, Koren 1991), repeated Lazy Theta* (Nash, Koenig, Tovey 2010) and RRT-Connect
(Kuffner, LaValle 2000) replanning on the known map.

Agents
* repeated A*        - dstar_lite.astar_replan_nb (plans from scratch every step)
* RTAA*              - Koenig & Likhachev 2006: lookahead A* limited to L expansions, then
                       h(s) = g(s_bar) + h(s_bar) - g(s) for every expanded s, where s_bar is the
                       best open state; the agent follows the path to s_bar until it reaches it or
                       the next move becomes blocked in the known map, then searches again.
* LSS-LRTA*          - Koenig & Sun 2009: same lookahead, then a Dijkstra-style update that sets
                       the h-values of all expanded states from the open list; same movement rule.
* repeated Lazy Theta* - any-angle path on the known grid; the agent advances one voxel length
                       (3 m) per step along it and replans when the remaining path is blocked by
                       newly observed obstacles.
* 3DVFH+-style reactive agent with memory - one voxel per step; cost of each valid neighbour =
                       heading term + obstacle-histogram term + revisit penalty (weights fixed
                       below, not tuned).
* RRT-Connect replanning - RRT-Connect on the known voxel map (motion check = voxel line of sight
                       on the known map), 0.1 s per (re)plan, same replanning trigger and movement
                       as repeated Lazy Theta*.

Common rules: the drone starts at the start cell's centre and must end at the goal cell's centre;
the executed length adds the start and goal attachments. A step = (any planning) + one move + one
sensor scan. Fail when the executed length exceeds max_path_factor x reference, or when there is
no progress (no path in the known map, or RRT-Connect fails 50 consecutive replans).
Per run: success, executed length, total expansions (or collision checks), max expansions in any
single step, max wall-clock in any single step, replans.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Optional

import numba as nb
import numpy as np

from ..world.collision import los_world_nb
from .dstar_lite import (_cost, _h, _move_ok, _pop, _push, astar_replan_nb, dstar_lite_nb,
                         fibonacci_sphere, sense_nb)
from ..planners.grid import COST26, MOVES26, _now, lazy_theta_nb
from ..world.maps import MapBundle, lowest_free_z, world_to_cell

VFH_W_HEADING = 1.0      # weight of (1 - cos(angle to goal)) / 2
VFH_W_OBSTACLE = 1.0     # weight of the normalised obstacle density in the move direction
VFH_W_REVISIT = 0.5      # penalty per previous visit of the target cell
VFH_RADIUS_CELLS = 5     # histogram radius (15 m)
VFH_HALF_ANGLE = np.cos(np.deg2rad(30.0))
RRTC_REPLAN_BUDGET_S = 0.1
RRTC_MAX_FAILS = 50


@dataclass
class AgentResult:
    path_world: Optional[np.ndarray]
    success: bool
    fail_reason: str
    executed_length: float
    replans: int
    expansions: int           # node expansions (grid agents) or tree iterations (RRT-Connect)
    cell_checks: int
    max_step_expansions: int
    max_step_s: float
    wall_s: float
    unsensed_blocks: int = 0
    known_hash_start: int = 0  # any-angle agents: after the first scan; grid agents: at the end


_FAIL = {0: "", 1: "no_path_known_map", 2: "exceeded_max_path_factor", 3: "no_progress"}


def known_hash(known: np.ndarray) -> int:
    idx = np.flatnonzero(known.ravel())
    return int(np.uint64(np.bitwise_xor.reduce((idx.astype(np.uint64) * np.uint64(0x9E3779B97F4A7C15))
                                                if len(idx) else np.zeros(1, np.uint64))))


# ------------------------------------------------------------------ lookahead agents (numba)

@nb.njit(cache=True)
def _lookahead(known, s, t, h, L, moves, costs, g, parent, stamp, ep, closed_stamp, closed_list,
               h1, h2, hv):
    """A* from s with heuristic h, at most L expansions; stops when t has the smallest f in OPEN.
    Returns (s_bar, n_closed, expansions, checks, n_open, h1, h2, hv). The open heap is returned
    (lazy deletion: entries valid when their g matches)."""
    nx, ny, nz = known.shape
    n = 0
    stamp[s] = ep
    g[s] = 0.0
    parent[s] = -1
    h1, h2, hv, n = _push(h1, h2, hv, n, h[s], 0.0, s)
    n_closed = 0
    exp = 0
    checks = 0
    while n > 0:
        u = hv[0]
        if closed_stamp[u] == ep or h2[0] != g[u]:
            n = _pop(h1, h2, hv, n)
            continue
        if u == t or exp >= L:
            return u, n_closed, exp, checks, n, h1, h2, hv
        n = _pop(h1, h2, hv, n)
        closed_stamp[u] = ep
        closed_list[n_closed] = u
        n_closed += 1
        exp += 1
        for m in range(moves.shape[0]):
            c, v, cc = _cost(known, u, m, moves, costs, ny, nz)
            checks += cc
            if c == np.inf or closed_stamp[v] == ep:
                continue
            ng = g[u] + c
            if stamp[v] != ep or ng < g[v]:
                stamp[v] = ep
                g[v] = ng
                parent[v] = u
                h1, h2, hv, n = _push(h1, h2, hv, n, ng + h[v], ng, v)
    return -1, n_closed, exp, checks, n, h1, h2, hv


@nb.njit(cache=True)
def lookahead_agent_nb(true_grid, known, s0, goal, dirs, range_cells, moves, costs, max_len_cells,
                       max_steps, L, mode):
    """mode 0 = RTAA*, 1 = LSS-LRTA*. Returns the same tuple as dstar_lite_nb."""
    nx, ny, nz = known.shape
    N = nx * ny * nz
    s = (s0[0] * ny + s0[1]) * nz + s0[2]
    t = (goal[0] * ny + goal[1]) * nz + goal[2]
    h = np.empty(N)
    for u in range(N):
        h[u] = _h(u, t, ny, nz)
    g = np.zeros(N)
    parent = np.full(N, -1, np.int64)
    stamp = np.full(N, -1, np.int64)
    closed_stamp = np.full(N, -1, np.int64)
    closed_list = np.empty(N, np.int64)
    h1 = np.empty(4096)
    h2 = np.empty(4096)
    hv = np.empty(4096, np.int64)
    d1 = np.empty(4096)
    d2 = np.empty(4096)
    dv = np.empty(4096, np.int64)
    in_closed_update = np.full(N, -1, np.int64)
    newly = np.empty((dirs.shape[0] + 64, 3), np.int64)
    cells = np.empty((max_steps + 1, 3), np.int64)
    pathbuf = np.empty(N if N < 1000000 else 1000000, np.int64)
    exp = 0
    checks = 0
    replans = 0
    unsensed = 0
    status = 0
    steps = 0
    exec_len = 0.0
    ep = 0
    cells[0, 0] = s0[0]
    cells[0, 1] = s0[1]
    cells[0, 2] = s0[2]
    n_new, ch = sense_nb(true_grid, known, s0[0], s0[1], s0[2], dirs, range_cells, newly, 0)
    checks += ch
    max_step_exp = 0
    max_step_t = 0.0
    plen = 0
    pidx = 0
    while s != t:
        t_step = _now()
        e_step = 0
        need_plan = pidx >= plen
        if not need_plan:
            # is every remaining move of the current path still valid in the known map?
            # (RTAA* / LSS-LRTA* move along the path until they reach s_bar or an action cost on
            # the remaining path has increased)
            u = s
            for q in range(pidx, plen):
                v = pathbuf[q]
                k = u % nz
                j = (u // nz) % ny
                i = u // (nz * ny)
                kv = v % nz
                jv = (v // nz) % ny
                iv = v // (nz * ny)
                ok, cc = _move_ok(known, i, j, k, iv - i, jv - j, kv - k)
                checks += cc
                if not ok:
                    need_plan = True
                    replans += 1
                    break
                u = v
        if need_plan:
            ep += 1
            sbar, n_closed, e, c, n_open, h1, h2, hv = _lookahead(
                known, s, t, h, L, moves, costs, g, parent, stamp, ep, closed_stamp, closed_list,
                h1, h2, hv)
            exp += e
            e_step += e
            checks += c
            if sbar < 0:
                status = 1
                break
            if mode == 0:
                fbar = g[sbar] + h[sbar]
                for q in range(n_closed):
                    u = closed_list[q]
                    h[u] = fbar - g[u]
            else:
                # Dijkstra from the open list into the closed set
                for q in range(n_closed):
                    u = closed_list[q]
                    h[u] = np.inf
                    in_closed_update[u] = ep
                m_ = 0
                for q in range(n_open):
                    u = hv[q]
                    if stamp[u] == ep and closed_stamp[u] != ep:
                        d1, d2, dv, m_ = _push(d1, d2, dv, m_, h[u], 0.0, u)
                while m_ > 0:
                    u = dv[0]
                    hu = d1[0]
                    m_ = _pop(d1, d2, dv, m_)
                    if hu > h[u]:
                        continue
                    for mm in range(moves.shape[0]):
                        c2, w, cc = _cost(known, u, mm, moves, costs, ny, nz)
                        checks += cc
                        if c2 == np.inf or in_closed_update[w] != ep:
                            continue
                        if h[w] > c2 + h[u]:
                            h[w] = c2 + h[u]
                            d1, d2, dv, m_ = _push(d1, d2, dv, m_, h[w], 0.0, w)
            # path s -> sbar
            plen = 0
            u = sbar
            while u != s and u >= 0:
                pathbuf[plen] = u
                plen += 1
                u = parent[u]
            for q in range(plen // 2):
                tmp = pathbuf[q]
                pathbuf[q] = pathbuf[plen - 1 - q]
                pathbuf[plen - 1 - q] = tmp
            pidx = 0
            if plen == 0:
                status = 3
                break
        # move one cell
        v = pathbuf[pidx]
        k = s % nz
        j = (s // nz) % ny
        i = s // (nz * ny)
        kv = v % nz
        jv = (v // nz) % ny
        iv = v // (nz * ny)
        di = iv - i
        dj = jv - j
        dk = kv - k
        ok, cc = _move_ok(true_grid, i, j, k, di, dj, dk)
        checks += cc
        if not ok:
            unsensed += 1
            for mask in range(8):
                if (mask & 1) and di == 0:
                    continue
                if (mask & 2) and dj == 0:
                    continue
                if (mask & 4) and dk == 0:
                    continue
                a = i + (di if (mask & 1) else 0)
                b = j + (dj if (mask & 2) else 0)
                c3 = k + (dk if (mask & 4) else 0)
                if true_grid[a, b, c3]:
                    known[a, b, c3] = True
            plen = 0
            continue
        mcost = np.sqrt(float(di * di + dj * dj + dk * dk))
        s = v
        pidx += 1
        steps += 1
        exec_len += mcost
        cells[steps, 0] = iv
        cells[steps, 1] = jv
        cells[steps, 2] = kv
        n_new, ch = sense_nb(true_grid, known, iv, jv, kv, dirs, range_cells, newly, 0)
        checks += ch
        if e_step > max_step_exp:
            max_step_exp = e_step
        dt = _now() - t_step
        if dt > max_step_t:
            max_step_t = dt
        if exec_len > max_len_cells:
            status = 2
            break
        if steps >= max_steps:
            status = 3
            break
    return (status, cells[: steps + 1].copy(), steps, exec_len, replans, exp, checks, unsensed,
            max_step_exp, max_step_t)


# ------------------------------------------------------------------ 3DVFH+-style agent

@nb.njit(cache=True)
def vfh_agent_nb(true_grid, known, s0, goal, dirs, range_cells, moves, costs, max_len_cells,
                 max_steps, w_head, w_obs, w_rev, radius, cos_half):
    nx, ny, nz = known.shape
    visits = np.zeros(nx * ny * nz, np.int32)
    newly = np.empty((dirs.shape[0] + 64, 3), np.int64)
    cells = np.empty((max_steps + 1, 3), np.int64)
    i, j, k = s0[0], s0[1], s0[2]
    gi, gj, gk = goal[0], goal[1], goal[2]
    cells[0, 0] = i
    cells[0, 1] = j
    cells[0, 2] = k
    checks = 0
    n_new, ch = sense_nb(true_grid, known, i, j, k, dirs, range_cells, newly, 0)
    checks += ch
    status = 0
    steps = 0
    exec_len = 0.0
    unsensed = 0
    evals = 0
    max_step_t = 0.0
    visits[(i * ny + j) * nz + k] += 1
    dens = np.zeros(moves.shape[0])
    while not (i == gi and j == gj and k == gk):
        t_step = _now()
        # polar obstacle histogram around the current cell (known obstacles only)
        for m in range(moves.shape[0]):
            dens[m] = 0.0
        for a in range(i - radius, i + radius + 1):
            for b in range(j - radius, j + radius + 1):
                for c in range(k - radius, k + radius + 1):
                    if a < 0 or b < 0 or c < 0 or a >= nx or b >= ny or c >= nz:
                        continue
                    if not known[a, b, c]:
                        continue
                    dx = a - i
                    dy = b - j
                    dz = c - k
                    d = np.sqrt(float(dx * dx + dy * dy + dz * dz))
                    if d == 0.0 or d > radius:
                        continue
                    w = 1.0 - d / (radius + 1.0)
                    for m in range(moves.shape[0]):
                        cosang = (dx * moves[m, 0] + dy * moves[m, 1] + dz * moves[m, 2]) / (d * costs[m])
                        if cosang >= cos_half:
                            dens[m] += w
        dmax = 1e-9
        for m in range(moves.shape[0]):
            if dens[m] > dmax:
                dmax = dens[m]
        gx = gi - i
        gy = gj - j
        gz = gk - k
        gn = np.sqrt(float(gx * gx + gy * gy + gz * gz))
        best = np.inf
        bm = -1
        for m in range(moves.shape[0]):
            ok, cc = _move_ok(known, i, j, k, moves[m, 0], moves[m, 1], moves[m, 2])
            checks += cc
            evals += 1
            if not ok:
                continue
            cosg = (gx * moves[m, 0] + gy * moves[m, 1] + gz * moves[m, 2]) / (gn * costs[m])
            v = ((i + moves[m, 0]) * ny + (j + moves[m, 1])) * nz + (k + moves[m, 2])
            cost = w_head * (1.0 - cosg) / 2.0 + w_obs * dens[m] / dmax + w_rev * visits[v]
            if cost < best:
                best = cost
                bm = m
        if bm < 0:
            status = 3
            break
        di = moves[bm, 0]
        dj = moves[bm, 1]
        dk = moves[bm, 2]
        ok, cc = _move_ok(true_grid, i, j, k, di, dj, dk)
        checks += cc
        if not ok:
            unsensed += 1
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
                if true_grid[a, b, c]:
                    known[a, b, c] = True
            continue
        i += di
        j += dj
        k += dk
        steps += 1
        exec_len += costs[bm]
        visits[(i * ny + j) * nz + k] += 1
        cells[steps, 0] = i
        cells[steps, 1] = j
        cells[steps, 2] = k
        n_new, ch = sense_nb(true_grid, known, i, j, k, dirs, range_cells, newly, 0)
        checks += ch
        dt = _now() - t_step
        if dt > max_step_t:
            max_step_t = dt
        if exec_len > max_len_cells:
            status = 2
            break
        if steps >= max_steps:
            status = 3
            break
    return (status, cells[: steps + 1].copy(), steps, exec_len, 0, evals, checks, unsensed,
            moves.shape[0], max_step_t)


# ------------------------------------------------------------------ any-angle replanning agents

def _rrt_connect_known(p, q, known, v, lo, hi, step, seed, budget_s, cap_iters=1_000_000):
    """RRT-Connect whose motion check is the voxel line of sight on the known map."""
    from ..planners.sampling import NNIndex, _steer
    rng = np.random.default_rng(seed)
    checks = [0]

    def free(a, b):
        ok, n = los_world_nb(a, b, known, v)
        checks[0] += int(n)
        return bool(ok)

    trees = []
    for root in (p, q):
        nn = NNIndex()
        nn.add(root)
        trees.append({"nn": nn, "parent": [-1]})

    def extend(tree, x):
        nn = tree["nn"]
        i = nn.nearest(x)
        a = nn.pts[i]
        new = _steer(a, x, step)
        if np.linalg.norm(new - a) < 1e-12:
            return 2, i
        if not free(a, new):
            return 0, -1
        j = nn.add(new)
        tree["parent"].append(i)
        return (2 if np.array_equal(new, x) else 1), j

    def branch(tree, j):
        out = []
        while j >= 0:
            out.append(tree["nn"].pts[j].copy())
            j = tree["parent"][j]
        return out

    t0 = time.perf_counter()
    a_idx = 0
    it = 0
    while time.perf_counter() - t0 < budget_s and it < cap_iters:
        it += 1
        x = rng.uniform(lo, hi)
        ta, tb = trees[a_idx], trees[1 - a_idx]
        st, j = extend(ta, x)
        if st != 0:
            xn = ta["nn"].pts[j].copy()
            while True:
                st2, k = extend(tb, xn)
                if st2 != 1:
                    break
            if st2 == 2:
                pa, pb = branch(ta, j), branch(tb, k)
                path = (pa[::-1] + pb[1:]) if a_idx == 0 else (pb[::-1] + pa[1:])
                return np.array(path), it, checks[0]
        a_idx = 1 - a_idx
    return None, it, checks[0]


def anyangle_agent(kind, mb: MapBundle, s0, gcell, dirs, range_cells, max_len_m, cfg_planners,
                   seed=0):
    """kind: 'lazy_theta' or 'rrt_connect'. Returns the same tuple shape as the numba agents,
    but with world-coordinate positions instead of cells."""
    v = mb.voxel_m
    true_grid = mb.grid
    known = np.zeros_like(true_grid)
    known[:, :, :int(np.ceil(mb.floor_m / v - 1e-9))] = True
    newly = np.empty((dirs.shape[0] + 64, 3), np.int64)
    pos = (np.asarray(s0, dtype=np.float64) + 0.5) * v
    goal = (np.asarray(gcell, dtype=np.float64) + 0.5) * v
    lo = np.array([0.0, 0.0, lowest_free_z(mb.floor_m, v)])
    hi = np.array([mb.size_xy, mb.size_xy, mb.ceiling_m])
    checks = 0
    n_new, ch = sense_nb(true_grid, known, int(s0[0]), int(s0[1]), int(s0[2]), dirs, range_cells, newly, 0)
    checks += int(ch)
    h0 = known_hash(known)
    traj = [pos.copy()]
    exec_len = 0.0
    exp = 0
    replans = 0
    unsensed = 0
    max_step_exp = 0
    max_step_t = 0.0
    fails = 0
    path = None          # remaining waypoints (world), path[0] is the next target
    status = 0
    first = True
    while np.linalg.norm(pos - goal) > 1e-9:
        t_step = time.perf_counter()
        e_step = 0
        # is the remaining path still free in the known map?
        need = path is None
        if not need:
            pts = np.vstack([pos[None], path])
            for a, b in zip(pts[:-1], pts[1:]):
                ok, n = los_world_nb(a, b, known, v)
                checks += int(n)
                if not ok:
                    need = True
                    break
            if need:
                replans += 1
        if need:
            cur = world_to_cell(pos, v)
            if kind == "lazy_theta":
                st, parent, e, cc, _ = lazy_theta_nb(known, cur.astype(np.int64), np.asarray(gcell, np.int64),
                                                    MOVES26, COST26, int(cfg_planners.cap_expansions),
                                                    float(cfg_planners.cap_seconds))
                exp += int(e)
                e_step += int(e)
                checks += int(cc)
                if st != 0:
                    status = 1
                    break
                nx_, ny_, nz_ = known.shape
                si = (cur[0] * ny_ + cur[1]) * nz_ + cur[2]
                ti = (gcell[0] * ny_ + gcell[1]) * nz_ + gcell[2]
                seq = [int(ti)]
                while seq[-1] != si:
                    seq.append(int(parent[seq[-1]]))
                seq = seq[::-1]
                idx = np.array([[u // (nz_ * ny_), (u // nz_) % ny_, u % nz_] for u in seq])
                wp = (idx + 0.5) * v
                # from the current position (inside the current cell) to its centre, then on
                path = wp if np.linalg.norm(wp[0] - pos) > 1e-9 else wp[1:]
                if len(path) == 0:
                    path = goal[None].copy()
                fails = 0
            else:
                p_, it_, cc = _rrt_connect_known(pos, goal, known, v, lo, hi, float(cfg_planners.rrt_range_m),
                                                 seed * 100003 + replans, RRTC_REPLAN_BUDGET_S)
                exp += int(it_)
                e_step += int(it_)
                checks += int(cc)
                if p_ is None:
                    fails += 1
                    if fails >= RRTC_MAX_FAILS:
                        status = 3
                        break
                    path = None
                    dt = time.perf_counter() - t_step
                    max_step_t = max(max_step_t, dt)
                    max_step_exp = max(max_step_exp, e_step)
                    continue
                fails = 0
                path = p_[1:]
            if not first and replans == 0:
                pass
            first = False
        # advance one voxel length along the remaining path
        remaining = v
        while remaining > 1e-12 and path is not None and len(path):
            target = path[0]
            d = float(np.linalg.norm(target - pos))
            nxt = target if d <= remaining else pos + (target - pos) * (remaining / d)
            ok, n = los_world_nb(pos, nxt, true_grid, v)
            checks += int(n)
            if not ok:
                # unsensed obstacle on the way: mark what blocks it as known, replan
                unsensed += 1
                seg = np.linspace(0, 1, 50)[:, None]
                c_ = world_to_cell(pos + seg * (nxt - pos), v)
                for c in c_:
                    if (c >= 0).all() and (c < true_grid.shape).all() and true_grid[tuple(c)]:
                        known[tuple(c)] = True
                path = None
                break
            exec_len += float(np.linalg.norm(nxt - pos))
            remaining -= float(np.linalg.norm(nxt - pos))
            pos = nxt
            traj.append(pos.copy())
            if np.linalg.norm(pos - target) <= 1e-9:
                path = path[1:]
        c = world_to_cell(pos, v)
        n_new, ch = sense_nb(true_grid, known, int(c[0]), int(c[1]), int(c[2]), dirs, range_cells, newly, 0)
        checks += int(ch)
        max_step_exp = max(max_step_exp, e_step)
        max_step_t = max(max_step_t, time.perf_counter() - t_step)
        if exec_len > max_len_m:
            status = 2
            break
    return status, np.array(traj), exec_len, replans, exp, checks, unsensed, max_step_exp, max_step_t, h0


# ------------------------------------------------------------------ wrapper

AGENTS = ("dstar_lite", "repeated_astar", "rtaa", "lss_lrta", "repeated_lazy_theta", "vfh",
          "rrt_connect_replan")


def run_agent(agent: str, mb: MapBundle, start, goal, sensor_range_m: float, n_rays: int,
              reference_length: float, max_path_factor: float, cfg_planners, lookahead: int = 0,
              seed: int = 0) -> AgentResult:
    v = mb.voxel_m
    s0 = world_to_cell(start, v).astype(np.int64)
    gc = world_to_cell(goal, v).astype(np.int64)
    dirs = fibonacci_sphere(int(n_rays))
    s_pt = np.asarray(start, dtype=np.float64)
    g_pt = np.asarray(goal, dtype=np.float64)
    attach = np.linalg.norm(s_pt - (s0 + 0.5) * v) + np.linalg.norm(g_pt - (gc + 0.5) * v)
    max_len_m = max_path_factor * reference_length - attach
    max_len_cells = max_len_m / v
    max_steps = int(max_len_cells) + 2
    rc = float(sensor_range_m) / v
    t0 = time.perf_counter()
    if agent in ("repeated_lazy_theta", "rrt_connect_replan"):
        kind = "lazy_theta" if agent == "repeated_lazy_theta" else "rrt_connect"
        (status, traj, L, replans, exp, checks, unsensed, mse, mst, h0) = anyangle_agent(
            kind, mb, s0, gc, dirs, rc, max_len_m, cfg_planners, seed)
        world = traj
        exec_len = L + attach
    else:
        known = np.zeros_like(mb.grid)
        known[:, :, :int(np.ceil(mb.floor_m / v - 1e-9))] = True
        args = (mb.grid, known, s0, gc, dirs, rc, MOVES26, COST26, float(max_len_cells), max_steps)
        if agent == "dstar_lite":
            out = dstar_lite_nb(*args)
        elif agent == "repeated_astar":
            out = astar_replan_nb(*args)
        elif agent in ("rtaa", "lss_lrta"):
            out = lookahead_agent_nb(*args, int(lookahead), 0 if agent == "rtaa" else 1)
        elif agent == "vfh":
            out = vfh_agent_nb(*args, VFH_W_HEADING, VFH_W_OBSTACLE, VFH_W_REVISIT,
                               VFH_RADIUS_CELLS, VFH_HALF_ANGLE)
        else:
            raise ValueError(agent)
        status, cells, steps, Lc, replans, exp, checks, unsensed, mse, mst = out
        world = (cells.astype(np.float64) + 0.5) * v
        exec_len = Lc * v + attach
        h0 = known_hash(known)   # equals the first-scan hash when start == goal (used by the test)
    wall = time.perf_counter() - t0
    path = np.vstack([s_pt[None], world, g_pt[None]])
    keep = np.ones(len(path), dtype=bool)
    keep[1:] = np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-9
    path = path[keep]
    ok = int(status) == 0
    return AgentResult(path_world=path if ok else None, success=ok, fail_reason=_FAIL[int(status)],
                       executed_length=float(exec_len), replans=int(replans), expansions=int(exp),
                       cell_checks=int(checks), max_step_expansions=int(mse), max_step_s=float(mst),
                       wall_s=wall, unsensed_blocks=int(unsensed), known_hash_start=int(h0))
