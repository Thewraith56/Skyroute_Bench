"""One adapter for every OMPL planner (OMPL has no Windows build: Linux/WSL only).

Sucan, Moll, Kavraki 2012, "The Open Motion Planning Library". Planners: RRT* (Karaman, Frazzoli 2011),
Informed RRT* (Gammell, Srinivasa, Barfoot 2014), BIT* (Gammell, Srinivasa, Barfoot 2015), ABIT*
(Strub, Gammell 2020), AIT* and EIT* (Strub, Gammell 2020, 2022), FMT* (Janson et al. 2015), PRM* and
LazyPRM* (Karaman, Frazzoli 2011; Bohlin, Kavraki 2000), RRT (LaValle 1998).

Three parts:
1. OMPL 2.x (nanobind bindings, `pip install ompl`): plan_ompl, used only by the cross-version runs.
2. OMPL 1.7.0 (separate Python 3.12): OmplProblem (one collision unit for every planner) and solve
   (reference runs).
3. OMPL 1.7.0 snapshots: solve_dual (time-budgeted and check-matched from one run), FMT* sample
   ladder, PRM* amortised roadmaps and LazyPRM* roadmap reuse.

Part 1 details (OMPL 2.x):

* Same state space as our own sampling planners: x, y in [0, size_xy], z in [lowest_free_z,
  ceiling].
* Motion validator: our collision.segment_free_boxes (counted in segment_checks). The state
  validity checker uses collision.point_free_boxes, also counted in segment_checks (a state check
  is a zero-length segment check against the same boxes). Wall-clock includes the Python
  callback overhead and must never be compared directly with our planners; figures place OMPL
  rows by collision checks only.
* Exact goal: goal threshold 1e-9 and the returned path must end at the goal.
* Anytime: solve() is called in short slices (continuing the same search) so the best cost can be
  logged every <= 0.05 s and the path snapshotted at the 0.5 / 2 / 5 s checkpoints.
* Seeding: OMPL's global RNG seed can be set only once per process (ompl.util.RNG.setSeed), so
  planner_seed is a replicate index for OMPL runs; they are not bit-reproducible.
"""
from __future__ import annotations

import time
from typing import Sequence

import numpy as np

from ..world.collision import EffortCounter, point_free_boxes, segment_free_boxes
from ..world.maps import MapBundle
from .sampling import SamplingResult, _in_bounds, sampling_bounds

SLICE_S = 0.05
_SEEDED_2X = False


def ompl_available() -> bool:
    try:
        import ompl  # noqa: F401
        from ompl import base, geometric  # noqa: F401
        return True
    except Exception:
        return False


def seed_ompl_once(seed: int) -> None:
    global _SEEDED_2X
    if _SEEDED_2X:
        return
    from ompl import util as ou
    ou.setLogLevel(ou.LOG_WARN)
    try:
        ou.RNG.setSeed(int(seed) % (2 ** 31 - 1) + 1)
    except Exception:
        pass  # seed can only be set before the first RNG is created
    _SEEDED_2X = True


def plan_ompl(planner_name: str, mb: MapBundle, start, goal, cfg_planners, seed: int,
              budget_s: float = None, checkpoints: Sequence[float] = (0.5, 2.0, 5.0),
              counter: EffortCounter = None) -> SamplingResult:
    """planner_name: 'BITstar' or 'InformedRRTstar'."""
    from ompl import base as ob
    from ompl import geometric as og

    seed_ompl_once(seed)
    counter = counter if counter is not None else EffortCounter()
    seg0 = counter.segment_checks
    lo, hi = sampling_bounds(mb)
    s = np.asarray(start, dtype=np.float64)
    g = np.asarray(goal, dtype=np.float64)
    budget = float(budget_s if budget_s is not None else cfg_planners.anytime_budget_s)
    if not (_in_bounds(s, lo, hi) and _in_bounds(g, lo, hi)):
        return SamplingResult(None, False, 0, 0, 0, 0.0, "endpoint_out_of_bounds")
    boxes = np.ascontiguousarray(mb.boxes_inflated, dtype=np.float64)

    space = ob.RealVectorStateSpace(3)
    bounds = ob.RealVectorBounds(3)
    for i in range(3):
        bounds.setLow(i, float(lo[i]))
        bounds.setHigh(i, float(hi[i]))
    space.setBounds(bounds)
    si = ob.SpaceInformation(space)

    def state_ok(st):
        p = (st[0], st[1], st[2])
        if not (lo[0] <= p[0] <= hi[0] and lo[1] <= p[1] <= hi[1] and lo[2] <= p[2] <= hi[2]):
            return False
        return point_free_boxes(p, boxes, counter)

    class MV(ob.MotionValidator):
        def checkMotion(self, s1, s2, *rest):
            return segment_free_boxes((s1[0], s1[1], s1[2]), (s2[0], s2[1], s2[2]), boxes, counter)

    si.setStateValidityChecker(state_ok)
    mv = MV(si)
    si.setMotionValidator(mv)
    si.setup()
    st_s, st_g = si.allocState(), si.allocState()
    for i in range(3):
        st_s[i] = float(s[i])
        st_g[i] = float(g[i])
    pdef = ob.ProblemDefinition(si)
    pdef.setStartAndGoalStates(st_s, st_g, 1e-9)
    pdef.setOptimizationObjective(ob.PathLengthOptimizationObjective(si))
    planner = getattr(og, planner_name)(si)
    if planner_name == "BITstar":
        planner.setSamplesPerBatch(int(cfg_planners.bitstar_batch))
    else:
        planner.setRange(float(cfg_planners.rrt_range_m))
    planner.setProblemDefinition(pdef)
    planner.setup()

    def current_path():
        if not (pdef.hasSolution() and pdef.hasExactSolution()):
            return None
        p = pdef.getSolutionPath()
        n = p.getStateCount()
        out = np.array([[p.getState(k)[0], p.getState(k)[1], p.getState(k)[2]] for k in range(n)])
        if np.linalg.norm(out[-1] - g) > 1e-6 or np.linalg.norm(out[0] - s) > 1e-6:
            return None  # not the exact goal: treat as no solution
        return out

    cks = sorted(float(c) for c in checkpoints)
    snaps, curve, curve_checks = [], [], []
    best = np.inf
    t_first = float("nan")
    elapsed = 0.0
    ci = 0
    t0 = time.perf_counter()
    while elapsed < budget - 1e-9:
        nxt = min([c for c in cks if c > elapsed + 1e-9] + [budget])
        dt = max(0.01, min(SLICE_S, nxt - elapsed))
        planner.solve(dt)
        elapsed = time.perf_counter() - t0
        path = current_path()
        if path is not None:
            L = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
            if L < best - 1e-12:
                best = L
                if not curve:
                    t_first = elapsed
                curve.append((elapsed, L))
                curve_checks.append(counter.segment_checks - seg0)
        while ci < len(cks) and elapsed >= cks[ci] - 1e-3:
            snaps.append({"t_ck": cks[ci], "t": elapsed, "expansions": 0,
                          "segment_checks": counter.segment_checks - seg0, "samples": 0,
                          "path": None if path is None else path.copy()})
            ci += 1
    path = current_path()
    while ci < len(cks):
        snaps.append({"t_ck": cks[ci], "t": elapsed, "expansions": 0,
                      "segment_checks": counter.segment_checks - seg0, "samples": 0,
                      "path": None if path is None else path.copy()})
        ci += 1
    seg = counter.segment_checks - seg0
    if path is None:
        return SamplingResult(None, False, 0, 0, seg, elapsed, "no_path", curve=curve,
                              snapshots=snaps, curve_checks=curve_checks)
    return SamplingResult(path, True, 0, 0, seg, elapsed, "", time_to_first_s=t_first,
                          curve=curve, snapshots=snaps, curve_checks=curve_checks)


# ==================================================================================================
# OMPL 1.7.0
# ==================================================================================================
"""OMPL 1.7.0 planners. Runs under a separate Python 3.12 (OMPL 1.7.0 has no
3.13 wheels); every OMPL 1.7 experiment uses this one version.

One collision unit for every OMPL planner
* The state-validity check is the only collision primitive: a point is valid if it is inside the
  flyable box and not strictly inside any box inflated by CLEARANCE + OMPL_DELTA.
* Edges are checked at one resolution for every planner: the state space's longest valid segment
  is OMPL_RES metres (set through setLongestValidSegmentFraction). Planners that use the motion
  validator get our discrete validator (interior samples at <= OMPL_RES spacing, evaluated in one
  numba call); planners that discretise edges themselves (EIT*, AIT*) call the state checker at
  the same resolution.
* Effort = number of state-validity evaluations (explicit calls + interior samples of motion
  checks), the primary metric for all OMPL planners. Motion-validator calls are logged as a
  secondary column (0 for planners that never use it).
* OMPL_RES < 2 x OMPL_DELTA guarantees that every accepted edge is free of the exact 2 m boxes:
  a segment that enters a 2 m box contains a point at distance >= OMPL_DELTA from both of its
  sampled neighbours, so consecutive samples would be >= 2 x OMPL_DELTA apart. Every returned path
  is still validated against the exact geometry.
"""

import time
from typing import List, Sequence

import numba as nb
import numpy as np

from ..world.maps import MapBundle, inflated_boxes
from .sampling import sampling_bounds

OMPL_DELTA = 0.10
OMPL_RES = 0.19
OMPL_PLANNERS = ("RRT", "RRTstar", "InformedRRTstar", "BITstar", "ABITstar", "AITstar", "EITstar",
                 "FMT", "PRMstar", "LazyPRMstar")
_SEEDED = False


@nb.njit(cache=True)
def _point_ok(x, y, z, lo, hi, boxes):
    if x < lo[0] or y < lo[1] or z < lo[2] or x > hi[0] or y > hi[1] or z > hi[2]:
        return False
    for i in range(boxes.shape[0]):
        if (boxes[i, 0] < x < boxes[i, 3] and boxes[i, 1] < y < boxes[i, 4]
                and boxes[i, 2] < z < boxes[i, 5]):
            return False
    return True


@nb.njit(cache=True)
def _motion_ok(a, b, lo, hi, boxes, res):
    """Discrete motion check: interior samples at spacing <= res. Returns (ok, n_samples)."""
    d = np.sqrt((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2)
    n = int(np.ceil(d / res))
    cnt = 0
    for k in range(1, n):
        t = k / n
        cnt += 1
        if not _point_ok(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]),
                         lo, hi, boxes):
            return False, cnt
    return True, cnt


def seed_once(seed: int) -> None:
    global _SEEDED
    from ompl import util as ou
    if not _SEEDED:
        ou.setLogLevel(ou.LOG_ERROR)
        try:
            ou.RNG.setSeed(int(seed) % (2 ** 31 - 1) + 1)
        except Exception:
            pass
        _SEEDED = True


class OmplProblem:
    """State space, validity checker, motion validator and counters for one map."""

    def __init__(self, mb: MapBundle, clearance_m: float, check_end: bool = False):
        """check_end=True (ompl_planners, ompl_prm_amortised): the motion validator also checks the end
        state first, as OMPL's DiscreteMotionValidator does (one more state check per call). The
        ompl_reference runs used check_end=False; their paths are all validated on exact geometry."""
        from ompl import base as ob
        self.ob = ob
        self.lo, self.hi = sampling_bounds(mb)
        city = mb.city
        self.boxes = np.ascontiguousarray(inflated_boxes(city, clearance_m + OMPL_DELTA)
                                          if len(city.boxes) else np.zeros((0, 6)))
        if len(self.boxes) == 0:
            self.boxes = np.full((1, 6), -1e9)
            self.boxes[0, 3:] = -1e9 + 1
        self.state_calls = 0
        self.motion_calls = 0
        space = ob.RealVectorStateSpace(3)
        bnd = ob.RealVectorBounds(3)
        for i in range(3):
            bnd.setLow(i, float(self.lo[i]))
            bnd.setHigh(i, float(self.hi[i]))
        space.setBounds(bnd)
        space.setLongestValidSegmentFraction(OMPL_RES / space.getMaximumExtent())
        self.space = space
        si = ob.SpaceInformation(space)
        lo, hi, boxes = self.lo, self.hi, self.boxes
        prob = self

        def valid(s):
            prob.state_calls += 1
            return bool(_point_ok(s[0], s[1], s[2], lo, hi, boxes))

        class MV(ob.MotionValidator):
            def __init__(self, si_):
                super().__init__(si_)

            def checkMotion(self, *args):
                prob.motion_calls += 1
                s1, s2 = args[0], args[1]
                if check_end:
                    prob.state_calls += 1
                    if not _point_ok(s2[0], s2[1], s2[2], lo, hi, boxes):
                        return False
                ok, n = _motion_ok(np.array([s1[0], s1[1], s1[2]]), np.array([s2[0], s2[1], s2[2]]),
                                   lo, hi, boxes, OMPL_RES)
                prob.state_calls += int(n)
                return bool(ok)

        si.setStateValidityChecker(ob.StateValidityCheckerFn(valid))
        self._mv = MV(si)
        si.setMotionValidator(self._mv)
        si.setup()
        self.si = si

    def resolution_m(self) -> float:
        return float(self.space.getLongestValidSegmentLength())

    def state(self, p):
        st = self.ob.State(self.space)
        for i in range(3):
            st[i] = float(p[i])
        return st


def _path_xyz(states) -> np.ndarray:
    return np.array([[s[0], s[1], s[2]] for s in states], dtype=np.float64)


def solve(prob: OmplProblem, name: str, start, goal, budget_s: float, checkpoints: Sequence[float],
          cfg_planners, extra: dict = None):
    """Run one OMPL planner for budget_s seconds. Returns dict with the path (or None) at every
    checkpoint, the improvement curve and the effort counters at each checkpoint."""
    from ompl import geometric as og
    ob = prob.ob
    prob.state_calls = 0
    prob.motion_calls = 0
    pdef = ob.ProblemDefinition(prob.si)
    pdef.setStartAndGoalStates(prob.state(start), prob.state(goal), 1e-9)
    pdef.setOptimizationObjective(ob.PathLengthOptimizationObjective(prob.si))
    curve: List[tuple] = []
    t0 = [0.0]

    def on_solution(planner, states, cost):
        p = _path_xyz(states)
        curve.append((time.perf_counter() - t0[0], float(cost.value()), p, prob.state_calls,
                      prob.motion_calls))

    pdef.setIntermediateSolutionCallback(ob.ReportIntermediateSolutionFn(on_solution))
    pl = getattr(og, name)(prob.si)
    if hasattr(pl, "setRange") and name in ("RRT", "RRTstar", "InformedRRTstar"):
        pl.setRange(float(cfg_planners.rrt_range_m))
    if name == "BITstar" and hasattr(pl, "setSamplesPerBatch"):
        pl.setSamplesPerBatch(int(cfg_planners.bitstar_batch))
    if name == "FMT" and extra and "num_samples" in extra:
        pl.setNumSamples(int(extra["num_samples"]))
    pl.setProblemDefinition(pdef)
    pl.setup()
    t0[0] = time.perf_counter()
    status = pl.solve(float(budget_s))
    wall = time.perf_counter() - t0[0]
    final = None
    if pdef.hasExactSolution():
        final = _path_xyz(pdef.getSolutionPath().getStates())
    s = np.asarray(start, dtype=np.float64)
    g = np.asarray(goal, dtype=np.float64)

    def exact(p):
        return p is not None and len(p) >= 2 and np.linalg.norm(p[0] - s) < 1e-6 and np.linalg.norm(p[-1] - g) < 1e-6

    snaps = []
    for ck in sorted(checkpoints):
        best = None
        for (t, c, p, sc, mc) in curve:
            if t <= ck + 1e-3 and exact(p):
                best = (t, c, p, sc, mc)
        if best is None and ck >= budget_s - 1e-9 and exact(final):
            best = (wall, float(np.linalg.norm(np.diff(final, axis=0), axis=1).sum()), final,
                    prob.state_calls, prob.motion_calls)
        snaps.append({"t_ck": ck, "path": None if best is None else best[2],
                      "state_checks": prob.state_calls if best is None else best[3],
                      "motion_calls": prob.motion_calls if best is None else best[4],
                      "t": min(ck, wall)})
    return {"status": str(status), "wall_s": wall, "final": final if exact(final) else None,
            "curve": [(t, c) for (t, c, p, sc, mc) in curve if exact(p)],
            "snapshots": snaps, "state_checks_total": prob.state_calls,
            "motion_calls_total": prob.motion_calls, "resolution_m": prob.resolution_m()}


# ==================================================================================================
# OMPL 1.7.0: time-budgeted and check-matched snapshots, FMT* ladder, PRM* roadmaps
# ==================================================================================================
"""OMPL 1.7.0 planners for the ompl_planners and ompl_prm_amortised experiments, time-budgeted AND
check-matched.

Every run uses OmplProblem(check_end=True): one collision unit (state-validity calls
at OMPL_RES edge resolution), motion-validator calls as a secondary column.

Anytime planners (RRT*, Informed RRT*, BIT*, ABIT*, AIT*, EIT*) run ONCE per (query, seed) and are
snapshotted twice from that run:
* time-budgeted: best exact path found by 0.5 / 2 / 5 s, with the effort spent up to that moment;
* check-matched: best exact path found by the moment the state-check count reaches our informed
  RRT*'s OMPL-equivalent count for that query and budget (median over its 3 seeds; see
  the informed_rrt_star_replay experiment), with the actual count at that moment (overshoot recorded).
The run stops when every time budget and every check target has been passed, or at CAP_S.
A planner termination condition (Python callback, polled by OMPL every iteration) takes the
snapshots; a snapshot can lag its trigger by one planner iteration, which is recorded.

Not anytime:
* RRT: one solve per seed (stops at its first solution); a snapshot holds the path if it was found
  within the budget / within the check target.
* FMT*: a ladder of sample counts per seed; for each budget (target) the largest ladder entry whose
  runtime (state checks) stays within it is reported, with its sample count.
* PRM* / LazyPRM*, single query: anytime treatment as above (roadmap grows until the stop rule).
* PRM* / LazyPRM*, amortised (experiment ompl_prm_amortised): one roadmap per (map, seed) grown in stages; at
  each stage all 30 queries are answered from the roadmap. Stages: roadmap growth time 30 x budget
  (time-budgeted) and roadmap state checks = the sum of the map's 30 check targets (check-matched).
  Per-query cost = roadmap cost / 30 + query cost; total roadmap cost is reported too.
"""

import time
from typing import Dict, List, Sequence

import numpy as np


ANYTIME = ("RRTstar", "InformedRRTstar", "BITstar", "ABITstar", "AITstar", "EITstar")
CAP_S = 60.0
QUERY_SLICE_S = 0.02
FMT_LADDER = (250, 500, 1000, 2000, 4000, 8000, 16000, 32000, 64000)


def _exact(p, s, g):
    return p is not None and len(p) >= 2 and np.linalg.norm(p[0] - s) < 1e-6 and np.linalg.norm(p[-1] - g) < 1e-6


def _normalise(p, s, g, cost, stats=None):
    """OMPL 1.7 intermediate-solution callbacks report the path goal-to-start for BIT*/ABIT*, and
    RRT*/Informed RRT* report it goal-to-start without the start and goal states. Orient the path
    start-to-goal, add missing exact endpoints, and accept it only if its length equals the reported
    cost (every path is also validated on exact geometry later)."""
    st = stats if stats is not None else {}
    st["total"] = st.get("total", 0) + 1
    if p is None or len(p) == 0:
        st["rejected"] = st.get("rejected", 0) + 1
        return None
    if np.linalg.norm(p[0] - s) > np.linalg.norm(p[-1] - s):
        p = p[::-1]
        st["reoriented"] = st.get("reoriented", 0) + 1
    added = False
    if np.linalg.norm(p[0] - s) > 1e-6:
        p = np.vstack([s, p])
        added = True
    if np.linalg.norm(p[-1] - g) > 1e-6:
        p = np.vstack([p, g])
        added = True
    if added:
        st["completed"] = st.get("completed", 0) + 1
    L = float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())
    rel = abs(L - cost) / max(1.0, cost)
    if rel > 1e-6:
        st["rejected"] = st.get("rejected", 0) + 1
        return None
    st["accepted"] = st.get("accepted", 0) + 1
    st["max_rel_diff"] = max(st.get("max_rel_diff", 0.0), rel)
    return np.ascontiguousarray(p)


def _planner(prob, name, cfg_planners, extra=None):
    from ompl import geometric as og
    pl = getattr(og, name)(prob.si)
    if hasattr(pl, "setRange") and name in ("RRT", "RRTstar", "InformedRRTstar"):
        pl.setRange(float(cfg_planners.rrt_range_m))
    if name == "BITstar" and hasattr(pl, "setSamplesPerBatch"):
        pl.setSamplesPerBatch(int(cfg_planners.bitstar_batch))
    if name == "FMT" and extra and "num_samples" in extra:
        pl.setNumSamples(int(extra["num_samples"]))
    return pl


def _pdef(prob, start, goal):
    ob = prob.ob
    pdef = ob.ProblemDefinition(prob.si)
    pdef.setStartAndGoalStates(prob.state(start), prob.state(goal), 1e-9)
    pdef.setOptimizationObjective(ob.PathLengthOptimizationObjective(prob.si))
    return pdef


def solve_dual(prob: OmplProblem, name: str, start, goal, budgets: Sequence[float],
               targets: Sequence[float], cfg_planners, cap_s: float = CAP_S) -> Dict:
    """One run, snapshotted at each time budget and at each state-check target."""
    ob = prob.ob
    s = np.asarray(start, dtype=np.float64)
    g = np.asarray(goal, dtype=np.float64)
    prob.state_calls = 0
    prob.motion_calls = 0
    pdef = _pdef(prob, s, g)
    best = [None]          # (t, cost, path, state_calls, motion_calls) of the best exact solution
    cbstats = {}
    curve: List[tuple] = []
    t0 = [0.0]

    def on_solution(planner, states, cost):
        p = _normalise(_path_xyz(states), s, g, float(cost.value()), cbstats)
        if p is not None:
            rec = (time.perf_counter() - t0[0], float(cost.value()), p, prob.state_calls, prob.motion_calls)
            if best[0] is None or rec[1] < best[0][1] - 1e-12:
                best[0] = rec
                curve.append(rec[:2] + rec[3:])

    pdef.setIntermediateSolutionCallback(ob.ReportIntermediateSolutionFn(on_solution))
    budgets = sorted(float(b) for b in budgets)
    targets = [float(x) for x in targets]
    t_snap: Dict[float, dict] = {}
    c_snap: Dict[int, dict] = {}

    def snap(trigger):
        b = best[0]
        return {"t": time.perf_counter() - t0[0], "state_checks": prob.state_calls,
                "motion_calls": prob.motion_calls, "trigger": trigger,
                "path": None if b is None else b[2], "cost": np.nan if b is None else b[1],
                "found_t": np.nan if b is None else b[0]}

    def ptc_fn():
        el = time.perf_counter() - t0[0]
        for bb in budgets:
            if bb not in t_snap and el >= bb:
                t_snap[bb] = snap(bb)
        for i, tg in enumerate(targets):
            if i not in c_snap and prob.state_calls >= tg:
                c_snap[i] = snap(tg)
        return (len(t_snap) == len(budgets) and len(c_snap) == len(targets)) or el >= cap_s

    pl = _planner(prob, name, cfg_planners)
    pl.setProblemDefinition(pdef)
    pl.setup()
    t0[0] = time.perf_counter()
    pl.solve(ob.PlannerTerminationCondition(ob.PlannerTerminationConditionFn(ptc_fn)))
    wall = time.perf_counter() - t0[0]
    if pdef.hasExactSolution():   # planners that do not report intermediate solutions
        p = _path_xyz(pdef.getSolutionPath().getStates())
        if _exact(p, s, g) and best[0] is None:
            best[0] = (wall, float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()), p,
                       prob.state_calls, prob.motion_calls)
            no_cb = True
        else:
            no_cb = False
    else:
        no_cb = False
    # a snapshot not taken before the stop (cap reached, or the planner returned early) sees the end
    # state; for planners without intermediate callbacks a path found at the end counts only if it
    # was found within the budget / target
    for bb in budgets:
        if bb not in t_snap:
            t_snap[bb] = snap("end")
            t_snap[bb]["reached"] = wall >= bb or (best[0] is not None and best[0][0] <= bb)
        else:
            t_snap[bb]["reached"] = True
        if no_cb and best[0] is not None and best[0][0] > bb:
            t_snap[bb]["path"] = None
    for i, tg in enumerate(targets):
        if i not in c_snap:
            c_snap[i] = snap("end")
            c_snap[i]["reached"] = prob.state_calls >= tg or (best[0] is not None and best[0][3] <= tg)
        else:
            c_snap[i]["reached"] = True
        if no_cb and best[0] is not None and best[0][3] > tg:
            c_snap[i]["path"] = None
    return {"wall_s": wall, "time": [t_snap[bb] for bb in budgets], "checks": [c_snap[i] for i in range(len(targets))],
            "curve": curve, "state_checks_total": prob.state_calls, "motion_calls_total": prob.motion_calls,
            "cb_stats": cbstats,
            "intermediate_callbacks": not no_cb, "resolution_m": prob.resolution_m()}


def solve_once(prob: OmplProblem, name: str, start, goal, budget_s: float, cfg_planners, extra=None) -> Dict:
    """Plain timed solve (RRT, FMT*): returns the final exact path, wall time and counters."""
    ob = prob.ob
    s = np.asarray(start, dtype=np.float64)
    g = np.asarray(goal, dtype=np.float64)
    prob.state_calls = 0
    prob.motion_calls = 0
    pdef = _pdef(prob, s, g)
    pl = _planner(prob, name, cfg_planners, extra)
    pl.setProblemDefinition(pdef)
    pl.setup()
    t0 = time.perf_counter()
    pl.solve(float(budget_s))
    wall = time.perf_counter() - t0
    p = None
    if pdef.hasExactSolution():
        p = _path_xyz(pdef.getSolutionPath().getStates())
        if not _exact(p, s, g):
            p = None
    return {"path": p, "wall_s": wall, "state_checks": prob.state_calls, "motion_calls": prob.motion_calls}


def fmt_ladder(prob, start, goal, max_budget: float, max_target: float, cfg_planners, cap_s: float = CAP_S,
               ladder=FMT_LADDER):
    """FMT* at increasing sample counts until one run exceeds both the largest budget and the
    largest check target (or cap_s). Returns the list of runs."""
    runs = []
    for n in ladder:
        r = solve_once(prob, "FMT", start, goal, cap_s, cfg_planners, {"num_samples": n})
        r["num_samples"] = n
        runs.append(r)
        if (r["wall_s"] > max_budget and r["state_checks"] > max_target) or r["wall_s"] >= cap_s:
            break
    return runs


def pick_ladder(runs, key, limit):
    """Largest-sample run whose `key` (wall_s or state_checks) stays within limit, or None."""
    ok = [r for r in runs if r[key] <= limit]
    return max(ok, key=lambda r: r["num_samples"]) if ok else None


def prm_amortised(prob: OmplProblem, name: str, queries, stages: Sequence[tuple], cfg_planners,
                  query_cap_s: float = 5.0, growth_cap_s: float = 150.0) -> List[dict]:
    """One roadmap, grown in stages. stages: list of (kind, limit) with kind 'time' (cumulative
    roadmap growth seconds) or 'checks' (cumulative roadmap state checks), processed in order of
    when they are reached. At each stage every query is answered from the roadmap (planner solve
    until the first exact solution or query_cap_s). Returns one record per (stage, query)."""
    ob = prob.ob
    from ompl import geometric as og
    pl = getattr(og, name)(prob.si)
    prob.state_calls = 0
    prob.motion_calls = 0
    # an empty problem definition is needed before growing
    q0 = queries[0]
    pl.setProblemDefinition(_pdef(prob, q0.start, q0.goal))
    pl.setup()
    grown_t = 0.0
    out = []
    pending = list(stages)
    while pending:
        # grow in small slices until the next stage is reached
        def reached(st):
            kind, lim = st
            return grown_t >= lim if kind == "time" else prob.state_calls >= lim
        ready = [st for st in pending if reached(st)]
        capped = False
        if not ready:
            if grown_t >= growth_cap_s:
                ready = list(pending)     # stages not reached within the growth cap: answer now, flagged
                capped = True
            else:
                t_a = time.perf_counter()
                pl.growRoadmap(0.05)
                grown_t += time.perf_counter() - t_a
                continue
        road_checks = prob.state_calls
        road_motion = prob.motion_calls
        road_t = grown_t
        for st in ready:
            pending.remove(st)
        for q in queries:
            c0, m0 = prob.state_calls, prob.motion_calls
            pl.clearQuery()
            pdef = _pdef(prob, q.start, q.goal)
            pl.setProblemDefinition(pdef)
            t_a = time.perf_counter()
            # PRM* publishes its solution only when solve() returns, so the query is answered in
            # short solve slices until the first exact solution (or query_cap_s)
            while True:
                pl.solve(QUERY_SLICE_S)
                if pdef.hasExactSolution() or time.perf_counter() - t_a >= query_cap_s:
                    break
            q_t = time.perf_counter() - t_a
            p = None
            if pdef.hasExactSolution():
                p = _path_xyz(pdef.getSolutionPath().getStates())
                if not _exact(p, np.asarray(q.start), np.asarray(q.goal)):
                    p = None
            for st in ready:
                out.append({"stage": st, "stage_reached": not capped, "query": q, "path": p, "query_s": q_t,
                            "query_state_checks": prob.state_calls - c0, "query_motion_calls": prob.motion_calls - m0,
                            "roadmap_s": road_t, "roadmap_state_checks": road_checks,
                            "roadmap_motion_calls": road_motion, "milestones": int(pl.milestoneCount())})
        # query answering also adds checks; roadmap counters continue from here (excluded below)
        extra = prob.state_calls - road_checks
        prob.state_calls -= extra
        prob.motion_calls -= (prob.motion_calls - road_motion)
    return out


def solve_until_checks(prob: OmplProblem, name: str, start, goal, target: float, cfg_planners,
                       cap_s: float = CAP_S) -> Dict:
    """Planners without intermediate solutions (PRM*): one run stopped when the state-check count
    reaches target (or cap_s); returns the final exact path and counters."""
    ob = prob.ob
    s = np.asarray(start, dtype=np.float64)
    g = np.asarray(goal, dtype=np.float64)
    prob.state_calls = 0
    prob.motion_calls = 0
    pdef = _pdef(prob, s, g)
    pl = _planner(prob, name, cfg_planners)
    pl.setProblemDefinition(pdef)
    pl.setup()
    t0 = time.perf_counter()

    def fn():
        return prob.state_calls >= target or time.perf_counter() - t0 >= cap_s

    pl.solve(ob.PlannerTerminationCondition(ob.PlannerTerminationConditionFn(fn)))
    wall = time.perf_counter() - t0
    p = None
    if pdef.hasExactSolution():
        p = _path_xyz(pdef.getSolutionPath().getStates())
        if not _exact(p, s, g):
            p = None
    return {"path": p, "wall_s": wall, "state_checks": prob.state_calls, "motion_calls": prob.motion_calls,
            "reached": prob.state_calls >= target}


def lazyprm_reuse(prob: OmplProblem, queries, budget_s: float, cfg_planners) -> List[dict]:
    """LazyPRM* has no growRoadmap() in OMPL: amortisation = one planner whose roadmap persists
    across the map's queries (clearQuery between them), each query solved for budget_s seconds.
    Per-query cost is budget_s and its own state checks; the roadmap keeps growing over the queries."""
    from ompl import geometric as og
    pl = og.LazyPRMstar(prob.si)
    out = []
    first = True
    for q in queries:
        prob.state_calls = 0
        prob.motion_calls = 0
        pdef = _pdef(prob, q.start, q.goal)
        if not first:
            pl.clearQuery()
        pl.setProblemDefinition(pdef)
        if first:
            pl.setup()
            first = False
        t_a = time.perf_counter()
        pl.solve(float(budget_s))
        q_t = time.perf_counter() - t_a
        p = None
        if pdef.hasExactSolution():
            p = _path_xyz(pdef.getSolutionPath().getStates())
            if not _exact(p, np.asarray(q.start), np.asarray(q.goal)):
                p = None
        out.append({"query": q, "path": p, "query_s": q_t, "state_checks": prob.state_calls,
                    "motion_calls": prob.motion_calls, "milestones": int(pl.milestoneCount())})
    return out
