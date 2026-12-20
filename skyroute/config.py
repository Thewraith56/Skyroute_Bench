"""Load and validate config.yaml (the one configuration for every experiment) into typed dataclasses.

The core sections (world, sweep, grid, queries, planners, map_free) are typed; the experiment-specific
sections (ompl, reference, clearance_matched, gcs) are kept as plain dicts and read through
`cfg.section(name)`.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import yaml

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CONFIG_PATH = os.path.join(REPO_ROOT, "config.yaml")


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class WorldCfg:
    size_xy_m: float
    floor_m: float
    ceiling_m: float
    clearance_m: float
    block_size_m: Tuple[float, float]
    street_width_m: Tuple[float, float]
    lots_per_block: Tuple[int, int]
    height_clip_m: Tuple[float, float]


@dataclass(frozen=True)
class SweepCfg:
    density: Tuple[float, ...]
    mean_height_m: Tuple[float, ...]
    height_cv: Tuple[float, ...]
    seeds_per_type: int


@dataclass(frozen=True)
class GridCfg:
    voxel_m: float
    voxel_m_fine: float


@dataclass(frozen=True)
class QueriesCfg:
    per_map: int
    strata_m: Dict[str, Tuple[float, float]]
    per_stratum: int
    street_level_fraction: float


@dataclass(frozen=True)
class PlannersCfg:
    weighted_astar_w: float
    cap_seconds: float
    cap_expansions: int
    rrt_range_m: float
    rrtc_seeds: int
    anytime_budgets_s: Tuple[float, ...]
    anytime_seeds: int
    bitstar_batch: int
    climb_weight: float
    descent_weight: float

    @property
    def anytime_budget_s(self) -> float:
        """Longest anytime budget (default run length of informed RRT*)."""
        return max(self.anytime_budgets_s)


@dataclass(frozen=True)
class MapFreeCfg:
    sensor_ranges_m: Tuple[float, ...]
    n_rays: int
    max_path_factor: float
    check_queries: int
    lookaheads: Tuple[int, ...]
    rrt_connect_replan_budget_s: float
    rrt_connect_replan_max_fails: int


@dataclass(frozen=True)
class Config:
    world: WorldCfg
    sweep: SweepCfg
    grid: GridCfg
    queries: QueriesCfg
    planners: PlannersCfg
    map_free: MapFreeCfg
    sections: Dict[str, dict] = field(default_factory=dict, compare=False, hash=False)

    def section(self, name: str) -> dict:
        if name not in self.sections:
            raise ConfigError("missing section %s" % name)
        return self.sections[name]


def _pair(v, name: str, cast=float) -> Tuple:
    if not isinstance(v, (list, tuple)) or len(v) != 2:
        raise ConfigError("%s must be a 2-element list, got %r" % (name, v))
    a, b = cast(v[0]), cast(v[1])
    if a > b:
        raise ConfigError("%s must be [low, high], got %r" % (name, v))
    return (a, b)


def _get(d: dict, key: str, section: str):
    if key not in d:
        raise ConfigError("missing key %s.%s" % (section, key))
    return d[key]


NO_TIME_CAP_ENV = "SKYROUTE_NO_TIME_CAP"
NO_TIME_CAP_SECONDS = 1e9


def _cap_seconds(p) -> float:
    """The shared 10 s cap is wall-clock time, so on a slower machine a search can hit it where the
    published run did not. `planners.wall_clock_cap: false` in config.yaml, the environment variable
    SKYROUTE_NO_TIME_CAP=1 or `skyroute run --no-time-cap` lift it (the expansion cap stays); runs that
    finished inside the cap are unchanged."""
    cap = float(_get(p, "cap_seconds", "planners"))
    if not bool(p.get("wall_clock_cap", True)) or os.environ.get(NO_TIME_CAP_ENV, "") not in ("", "0"):
        return NO_TIME_CAP_SECONDS
    return cap


def load_config(path: Optional[str] = None) -> Config:
    path = path or DEFAULT_CONFIG_PATH
    with open(path, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    return parse_config(raw)


def parse_config(raw: dict) -> Config:
    for sec in ("world", "sweep", "grid", "queries", "planners", "map_free", "ompl", "reference",
                "clearance_matched", "gcs"):
        if sec not in raw:
            raise ConfigError("missing section %s" % sec)

    w = raw["world"]
    world = WorldCfg(
        size_xy_m=float(_get(w, "size_xy_m", "world")),
        floor_m=float(_get(w, "floor_m", "world")),
        ceiling_m=float(_get(w, "ceiling_m", "world")),
        clearance_m=float(_get(w, "clearance_m", "world")),
        block_size_m=_pair(_get(w, "block_size_m", "world"), "world.block_size_m"),
        street_width_m=_pair(_get(w, "street_width_m", "world"), "world.street_width_m"),
        lots_per_block=_pair(_get(w, "lots_per_block", "world"), "world.lots_per_block", int),
        height_clip_m=_pair(_get(w, "height_clip_m", "world"), "world.height_clip_m"),
    )
    if not (0 <= world.floor_m < world.ceiling_m):
        raise ConfigError("need 0 <= floor_m < ceiling_m")

    s = raw["sweep"]
    sweep = SweepCfg(
        density=tuple(float(x) for x in _get(s, "density", "sweep")),
        mean_height_m=tuple(float(x) for x in _get(s, "mean_height_m", "sweep")),
        height_cv=tuple(float(x) for x in _get(s, "height_cv", "sweep")),
        seeds_per_type=int(_get(s, "seeds_per_type", "sweep")),
    )
    for d in sweep.density:
        if not (0.0 <= d <= 1.0):
            raise ConfigError("sweep.density values must be in [0, 1]")
    for cv in sweep.height_cv:
        if cv < 0:
            raise ConfigError("sweep.height_cv values must be >= 0")

    g = raw["grid"]
    grid = GridCfg(voxel_m=float(_get(g, "voxel_m", "grid")),
                   voxel_m_fine=float(_get(g, "voxel_m_fine", "grid")))

    q = raw["queries"]
    strata = {str(k): _pair(v, "queries.strata_m.%s" % k) for k, v in _get(q, "strata_m", "queries").items()}
    queries = QueriesCfg(
        per_map=int(_get(q, "per_map", "queries")),
        strata_m=strata,
        per_stratum=int(_get(q, "per_stratum", "queries")),
        street_level_fraction=float(_get(q, "street_level_fraction", "queries")),
    )
    if queries.per_stratum * len(strata) != queries.per_map:
        raise ConfigError("queries.per_map must equal per_stratum x number of strata")

    p = raw["planners"]
    c25 = _get(p, "cost_2p5d", "planners")
    planners = PlannersCfg(
        weighted_astar_w=float(_get(p, "weighted_astar_w", "planners")),
        cap_seconds=_cap_seconds(p),
        cap_expansions=int(_get(p, "cap_expansions", "planners")),
        rrt_range_m=float(_get(p, "rrt_range_m", "planners")),
        rrtc_seeds=int(_get(p, "rrtc_seeds", "planners")),
        anytime_budgets_s=tuple(float(x) for x in _get(p, "anytime_budgets_s", "planners")),
        anytime_seeds=int(_get(p, "anytime_seeds", "planners")),
        bitstar_batch=int(_get(p, "bitstar_batch", "planners")),
        climb_weight=float(_get(c25, "climb_weight", "planners.cost_2p5d")),
        descent_weight=float(_get(c25, "descent_weight", "planners.cost_2p5d")),
    )

    r = raw["map_free"]
    map_free = MapFreeCfg(
        sensor_ranges_m=tuple(float(x) for x in _get(r, "sensor_ranges_m", "map_free")),
        n_rays=int(_get(r, "n_rays", "map_free")),
        max_path_factor=float(_get(r, "max_path_factor", "map_free")),
        check_queries=int(_get(r, "check_queries", "map_free")),
        lookaheads=tuple(int(x) for x in _get(r, "lookaheads", "map_free")),
        rrt_connect_replan_budget_s=float(_get(r, "rrt_connect_replan_budget_s", "map_free")),
        rrt_connect_replan_max_fails=int(_get(r, "rrt_connect_replan_max_fails", "map_free")),
    )

    sections = {k: raw[k] for k in ("ompl", "reference", "clearance_matched", "gcs")}
    return Config(world=world, sweep=sweep, grid=grid, queries=queries, planners=planners,
                  map_free=map_free, sections=sections)


def all_map_specs(cfg: Config) -> List[Tuple[float, float, float, int]]:
    """Every (density, mean_h, cv, seed) in the sweep, in fixed order."""
    out = []
    for d in cfg.sweep.density:
        for h in cfg.sweep.mean_height_m:
            for cv in cfg.sweep.height_cv:
                for s in range(cfg.sweep.seeds_per_type):
                    out.append((d, h, cv, s))
    return out
