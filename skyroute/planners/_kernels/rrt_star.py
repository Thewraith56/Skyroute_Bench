"""Numba kernel for informed RRT*: the whole sampling / choose-parent / rewire loop.

k-nearest RRT* (OMPL's default rewiring rule): k = ceil(1.1 * e * (1 + 1/3) * log n).
Nearest and k-nearest queries use a uniform bucket grid (bucket = half the steering range) with
ring search. Collision checks use the same exact slab test as
collision.segment_free_boxes and are counted.
"""
from __future__ import annotations

import time

import numba as nb
import numpy as np

from ...world.collision import _segment_free_boxes_nb

K_RRT = 1.1 * np.e * (1.0 + 1.0 / 3.0)


@nb.njit(cache=True)
def _now():
    with nb.objmode(t="float64"):
        t = time.perf_counter()
    return t


@nb.njit(cache=True)
def _bucket_of(p, lo, bsize, nb_):
    out = np.empty(3, np.int64)
    for a in range(3):
        b = int((p[a] - lo[a]) / bsize)
        if b < 0:
            b = 0
        if b >= nb_[a]:
            b = nb_[a] - 1
        out[a] = b
    return out


@nb.njit(cache=True)
def _d2(pts, i, q):
    dx = pts[i, 0] - q[0]
    dy = pts[i, 1] - q[1]
    dz = pts[i, 2] - q[2]
    return dx * dx + dy * dy + dz * dz


@nb.njit(cache=True)
def _nearest(pts, head, nxt, q, lo, bsize, nb_, n_total):
    """Nearest vertex to q: ring search over buckets, falling back to brute force once the
    search has visited more buckets than there are vertices (sparse trees, far samples)."""
    qb = _bucket_of(q, lo, bsize, nb_)
    best = -1
    best_d2 = np.inf
    rmax = max(nb_[0], max(nb_[1], nb_[2]))
    visited = 0
    for r in range(rmax + 1):
        if visited > n_total:
            best = -1
            best_d2 = np.inf
            for u in range(n_total):
                d2 = _d2(pts, u, q)
                if d2 < best_d2:
                    best_d2 = d2
                    best = u
            return best
        for i in range(qb[0] - r, qb[0] + r + 1):
            if i < 0 or i >= nb_[0]:
                continue
            for j in range(qb[1] - r, qb[1] + r + 1):
                if j < 0 or j >= nb_[1]:
                    continue
                for k in range(qb[2] - r, qb[2] + r + 1):
                    if k < 0 or k >= nb_[2]:
                        continue
                    if max(abs(i - qb[0]), max(abs(j - qb[1]), abs(k - qb[2]))) != r:
                        continue
                    visited += 1
                    u = head[i, j, k]
                    while u >= 0:
                        d2 = _d2(pts, u, q)
                        if d2 < best_d2 or (d2 == best_d2 and u < best):
                            best_d2 = d2
                            best = u
                        u = nxt[u]
        # every point in a bucket of ring r+1 is at least r * bsize away from q
        if best >= 0 and best_d2 <= (r * bsize) ** 2:
            break
    return best


@nb.njit(cache=True)
def _knearest(pts, head, nxt, q, k, lo, bsize, nb_, cand_i, cand_d, out, n_total):
    """Indices of the k nearest vertices to q (fewer if the tree is smaller), written to out.
    Ring search over the bucket grid; stops once the k-th distance is covered by the searched
    rings. Returns the count."""
    qb = _bucket_of(q, lo, bsize, nb_)
    cnt = 0
    rmax = max(nb_[0], max(nb_[1], nb_[2]))
    kth = np.inf
    k = min(k, n_total)
    if n_total <= 4 * k or n_total <= 4096:
        # small tree: brute force over all vertices
        for u in range(n_total):
            cand_i[cnt] = u
            cand_d[cnt] = _d2(pts, u, q)
            cnt += 1
        kth = np.partition(cand_d[:cnt], k - 1)[k - 1]
        rmax = -1
    for r in range(rmax + 1):
        for i in range(qb[0] - r, qb[0] + r + 1):
            if i < 0 or i >= nb_[0]:
                continue
            for j in range(qb[1] - r, qb[1] + r + 1):
                if j < 0 or j >= nb_[1]:
                    continue
                for kk in range(qb[2] - r, qb[2] + r + 1):
                    if kk < 0 or kk >= nb_[2]:
                        continue
                    if max(abs(i - qb[0]), max(abs(j - qb[1]), abs(kk - qb[2]))) != r:
                        continue
                    u = head[i, j, kk]
                    while u >= 0:
                        cand_i[cnt] = u
                        cand_d[cnt] = _d2(pts, u, q)
                        cnt += 1
                        u = nxt[u]
        if cnt >= k:
            kth = np.partition(cand_d[:cnt], k - 1)[k - 1]
            if kth <= (r * bsize) ** 2 or cnt >= n_total:
                break
    m = 0
    for t in range(cnt):
        if cand_d[t] <= kth:
            out[m] = cand_i[t]
            cand_d[m] = cand_d[t]   # reuse as scratch (t >= m)
            m += 1
            if m >= out.shape[0]:
                break
    # order by distance, then index (deterministic), keep k
    order = np.argsort(cand_d[:m] * 1.0 + 0.0, kind="mergesort")
    tmp = out[:m].copy()
    for t in range(m):
        out[t] = tmp[order[t]]
    return min(m, k)


@nb.njit(cache=True)
def _radius(pts, head, nxt, q, rad, lo, bsize, nb_, out):
    qb = _bucket_of(q, lo, bsize, nb_)
    n = 0
    r2 = rad * rad
    for i in range(qb[0] - 1, qb[0] + 2):
        if i < 0 or i >= nb_[0]:
            continue
        for j in range(qb[1] - 1, qb[1] + 2):
            if j < 0 or j >= nb_[1]:
                continue
            for k in range(qb[2] - 1, qb[2] + 2):
                if k < 0 or k >= nb_[2]:
                    continue
                u = head[i, j, k]
                while u >= 0:
                    if _d2(pts, u, q) <= r2:
                        if n >= out.shape[0]:
                            return n
                        out[n] = u
                        n += 1
                    u = nxt[u]
    # deterministic order regardless of bucket layout
    out[:n] = np.sort(out[:n])
    return n


@nb.njit(cache=True)
def rrt_star_nb(s, g, lo, hi, boxes, step, budget_s, cap_exp, seed, goal_bias, gamma, C,
                eps, max_nodes, ck, prune_mode, reject, prune_frac):
    """ck: sorted checkpoint times (s). At each checkpoint the current best path and effort
    counters are snapshotted (to 64-iteration granularity, about a few ms).
    prune_mode: 0 none; 1 prune by admissible cost-to-come ||x - start|| + ||x - goal|| (OMPL
    InformedRRT* default); 2 prune by actual cost-to-come g(x) + ||x - goal||. Pruning runs when
    the best cost has improved by more than prune_frac since the last prune (OMPL: 0.05); a vertex
    is removed only if it and all its descendants fail the keep condition.
    reject: after the first solution, discard samples with ||q - start|| + ||q - goal|| >= best."""
    np.random.seed(seed)
    nck = ck.shape[0]
    ck_it = np.zeros(nck, np.int64)
    ck_seg = np.zeros(nck, np.int64)
    ck_samp = np.zeros(nck, np.int64)
    ck_t = np.zeros(nck)
    ck_len = np.zeros(nck, np.int64)       # number of path vertices (0 = no solution yet)
    ck_path = np.zeros((nck, 4096, 3))
    next_ck = 0
    t0 = _now()
    bsize = step / 2.0
    nb_ = np.empty(3, np.int64)
    for a in range(3):
        nb_[a] = max(1, int(np.ceil((hi[a] - lo[a]) / bsize)))
    cand_i = np.empty(max_nodes, np.int64)
    cand_d = np.empty(max_nodes)
    head = np.full((nb_[0], nb_[1], nb_[2]), -1, np.int64)
    pts = np.empty((max_nodes, 3))
    parent = np.full(max_nodes, -1, np.int64)
    cost = np.zeros(max_nodes)
    nxt = np.full(max_nodes, -1, np.int64)          # bucket linked list
    first_child = np.full(max_nodes, -1, np.int64)
    sibling = np.full(max_nodes, -1, np.int64)
    stack = np.empty(max_nodes, np.int64)
    near = np.empty(4096, np.int64)
    cvals = np.empty(4096)
    curve_t = np.empty(4096)
    curve_c = np.empty(4096)
    curve_s = np.empty(4096, np.int64)     # segment checks at each improvement
    n_curve = 0
    seg_checks = 0
    samples = 0

    # add start
    pts[0] = s
    b = _bucket_of(s, lo, bsize, nb_)
    head[b[0], b[1], b[2]] = 0
    n = 1
    goal_idx = -1
    best = np.inf
    last_prune = np.inf
    pruned_total = 0
    c_min = np.sqrt(((g - s) ** 2).sum())
    centre = (s + g) / 2.0
    q = np.empty(3)
    new = np.empty(3)
    x = np.empty(3)
    it = 0
    while True:
        it += 1
        if it > cap_exp:
            it -= 1          # report iterations actually run
            break
        if (it & 63) == 0:
            el = _now() - t0
            while next_ck < nck and el >= ck[next_ck]:
                _snapshot(next_ck, el, it - 1, seg_checks, samples, goal_idx, parent, pts,
                          ck_it, ck_seg, ck_samp, ck_t, ck_len, ck_path)
                next_ck += 1
            if el > budget_s:
                it -= 1
                break
        if n >= max_nodes - 2:
            break
        # ---- sample
        samples += 1
        if goal_idx < 0:
            if np.random.random() < goal_bias:
                q[:] = g
            else:
                for a in range(3):
                    q[a] = lo[a] + np.random.random() * (hi[a] - lo[a])
        else:
            r1 = best / 2.0
            r2 = np.sqrt(max(best * best - c_min * c_min, 0.0)) / 2.0
            ok = False
            for _ in range(1000):
                nrm = 0.0
                for a in range(3):
                    x[a] = np.random.standard_normal()
                    nrm += x[a] * x[a]
                nrm = np.sqrt(nrm)
                rad = np.random.random() ** (1.0 / 3.0)
                x[0] = x[0] / nrm * rad * r1
                x[1] = x[1] / nrm * rad * r2
                x[2] = x[2] / nrm * rad * r2
                inb = True
                for a in range(3):
                    q[a] = C[a, 0] * x[0] + C[a, 1] * x[1] + C[a, 2] * x[2] + centre[a]
                    if q[a] < lo[a] - 1e-9 or q[a] > hi[a] + 1e-9:
                        inb = False
                if inb:
                    ok = True
                    break
            if not ok:
                for a in range(3):
                    q[a] = lo[a] + np.random.random() * (hi[a] - lo[a])
        is_goal = q[0] == g[0] and q[1] == g[1] and q[2] == g[2]
        if is_goal and goal_idx >= 0:
            continue
        if reject and goal_idx >= 0:
            hq = np.sqrt(((q - s) ** 2).sum()) + np.sqrt(((q - g) ** 2).sum())
            if hq >= best:
                continue
        # ---- steer from nearest
        i_near = _nearest(pts, head, nxt, q, lo, bsize, nb_, n)
        d = np.sqrt(_d2(pts, i_near, q))
        if d <= step:
            new[:] = q
        else:
            for a in range(3):
                new[a] = pts[i_near, a] + (q[a] - pts[i_near, a]) * (step / d)
        if np.sqrt(_d2(pts, i_near, new)) < 1e-9:
            continue
        reaches_goal = new[0] == g[0] and new[1] == g[1] and new[2] == g[2]
        # k-nearest RRT* (OMPL's default): k = ceil(k_rrt * log(n)), k_rrt = 1.1 * e * (1 + 1/d)
        kn = int(np.ceil(K_RRT * np.log(n + 1.0)))
        kn = max(1, min(kn, near.shape[0]))
        m = _knearest(pts, head, nxt, new, kn, lo, bsize, nb_, cand_i, cand_d, near, n)
        # candidates: nearest first, then the radius set
        has_near = False
        for t in range(m):
            if near[t] == i_near:
                has_near = True
        if not has_near and m < near.shape[0]:
            near[m] = i_near
            m += 1
        for t in range(m):
            cvals[t] = cost[near[t]] + np.sqrt(_d2(pts, near[t], new))
        order = np.argsort(cvals[:m], kind="mergesort")
        p_best = -1
        c_best = np.inf
        for t in range(m):
            j = near[order[t]]
            seg_checks += 1
            if _segment_free_boxes_nb(pts[j], new, boxes, eps):
                p_best = j
                c_best = cvals[order[t]]
                break
        if p_best < 0:
            continue
        # ---- add vertex
        k = n
        n += 1
        pts[k] = new
        parent[k] = p_best
        cost[k] = c_best
        first_child[k] = -1          # slots are reused after pruning: clear stale links
        sibling[k] = first_child[p_best]
        first_child[p_best] = k
        b = _bucket_of(new, lo, bsize, nb_)
        nxt[k] = head[b[0], b[1], b[2]]
        head[b[0], b[1], b[2]] = k
        if reaches_goal:
            goal_idx = k
        # ---- rewire
        for t in range(m):
            j = near[t]
            if j == p_best or j == 0:
                continue
            c_new = c_best + np.sqrt(_d2(pts, j, new))
            if c_new < cost[j] - 1e-12:
                seg_checks += 1
                if _segment_free_boxes_nb(new, pts[j], boxes, eps):
                    # unlink j from its old parent's child list
                    op = parent[j]
                    u = first_child[op]
                    prev = -1
                    while u >= 0 and u != j:
                        prev = u
                        u = sibling[u]
                    if prev < 0:
                        first_child[op] = sibling[j]
                    else:
                        sibling[prev] = sibling[j]
                    parent[j] = k
                    sibling[j] = first_child[k]
                    first_child[k] = j
                    delta = cost[j] - c_new
                    cost[j] = c_new
                    # propagate the improvement to all descendants
                    top = 0
                    stack[top] = j
                    top += 1
                    while top > 0:
                        top -= 1
                        u = stack[top]
                        ch = first_child[u]
                        while ch >= 0:
                            cost[ch] -= delta
                            stack[top] = ch
                            top += 1
                            ch = sibling[ch]
        # ---- exact-goal connection when a new vertex lands within range of the goal
        if goal_idx < 0 and (not reaches_goal) and np.sqrt(((g - new) ** 2).sum()) <= step:
            seg_checks += 1
            if _segment_free_boxes_nb(new, g, boxes, eps):
                kg = n
                n += 1
                pts[kg] = g
                parent[kg] = k
                cost[kg] = c_best + np.sqrt(((g - new) ** 2).sum())
                first_child[kg] = -1
                sibling[kg] = first_child[k]
                first_child[k] = kg
                b = _bucket_of(g, lo, bsize, nb_)
                nxt[kg] = head[b[0], b[1], b[2]]
                head[b[0], b[1], b[2]] = kg
                goal_idx = kg
        if goal_idx >= 0 and cost[goal_idx] < best - 1e-12:
            best = cost[goal_idx]
            if n_curve < curve_t.shape[0]:
                curve_t[n_curve] = _now() - t0
                curve_c[n_curve] = best
                curve_s[n_curve] = seg_checks
                n_curve += 1
            else:
                curve_t[n_curve - 1] = _now() - t0
                curve_c[n_curve - 1] = best
                curve_s[n_curve - 1] = seg_checks
            if prune_mode > 0 and best < (1.0 - prune_frac) * last_prune:
                last_prune = best
                n, goal_idx = _prune(n, goal_idx, best, s, g, prune_mode, pts, parent, cost, nxt,
                                     first_child, sibling, head, lo, bsize, nb_, cand_i, stack)
                pruned_total += 1
    el = _now() - t0
    while next_ck < nck:   # checkpoints at or after the end of the run see the final state
        _snapshot(next_ck, el, it, seg_checks, samples, goal_idx, parent, pts,
                  ck_it, ck_seg, ck_samp, ck_t, ck_len, ck_path)
        next_ck += 1
    return (pts[:n].copy(), parent[:n].copy(), goal_idx, it, seg_checks, samples,
            curve_t[:n_curve].copy(), curve_c[:n_curve].copy(), curve_s[:n_curve].copy(),
            ck_it, ck_seg, ck_samp, ck_t, ck_len, ck_path)


@nb.njit(cache=True)
def _snapshot(c, el, it, seg, samp, goal_idx, parent, pts, ck_it, ck_seg, ck_samp, ck_t, ck_len,
              ck_path):
    ck_it[c] = it
    ck_seg[c] = seg
    ck_samp[c] = samp
    ck_t[c] = el
    if goal_idx < 0:
        ck_len[c] = 0
        return
    # walk goal -> root, then reverse into the buffer
    m = 0
    u = goal_idx
    while u >= 0 and m < ck_path.shape[1]:
        ck_path[c, m] = pts[u]
        m += 1
        u = parent[u]
    for a in range(m // 2):
        for d in range(3):
            tmp = ck_path[c, a, d]
            ck_path[c, a, d] = ck_path[c, m - 1 - a, d]
            ck_path[c, m - 1 - a, d] = tmp
    ck_len[c] = m


@nb.njit(cache=True)
def _prune(n, goal_idx, best, s, g, mode, pts, parent, cost, nxt, first_child, sibling, head, lo,
           bsize, nb_, newidx, stack):
    """Remove vertices that fail the keep condition and have no kept descendant; compact all
    arrays and rebuild child lists and buckets. Returns (new n, new goal index)."""
    keep = np.zeros(n, np.bool_)
    for i in range(n):
        hg = np.sqrt(((pts[i] - g) ** 2).sum())
        if mode == 1:
            hc = np.sqrt(((pts[i] - s) ** 2).sum())
        else:
            hc = cost[i]
        keep[i] = hc + hg <= best + 1e-9
    keep[0] = True
    if goal_idx >= 0:
        keep[goal_idx] = True
    # a kept vertex keeps all its ancestors (walk up until an already-kept-by-walk vertex)
    anc = np.zeros(n, np.bool_)
    for i in range(n):
        if keep[i]:
            u = i
            while u >= 0 and not anc[u]:
                anc[u] = True
                u = parent[u]
    m = 0
    for i in range(n):
        if anc[i]:
            newidx[i] = m
            m += 1
        else:
            newidx[i] = -1
    # compact (indices only move down, so in-place copy in increasing order is safe)
    for i in range(n):
        j = newidx[i]
        if j >= 0:
            pts[j] = pts[i]
            cost[j] = cost[i]
            parent[j] = newidx[parent[i]] if parent[i] >= 0 else -1
    new_goal = newidx[goal_idx] if goal_idx >= 0 else -1
    # rebuild child lists and buckets
    head[:, :, :] = -1
    for j in range(m):
        first_child[j] = -1
        sibling[j] = -1
    for j in range(m - 1, -1, -1):
        p = parent[j]
        if p >= 0:
            sibling[j] = first_child[p]
            first_child[p] = j
        b = _bucket_of(pts[j], lo, bsize, nb_)
        nxt[j] = head[b[0], b[1], b[2]]
        head[b[0], b[1], b[2]] = j
    return m, new_goal
