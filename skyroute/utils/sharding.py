"""Map-to-shard assignment, output locations and atomic writes."""
from __future__ import annotations

import os
from typing import List

import pandas as pd

from ..config import REPO_ROOT


def shard_maps(map_ids: List[str], shard: int, num_shards: int) -> List[str]:
    """Round-robin over the fixed sorted order keeps city types balanced across shards."""
    if not (0 <= shard < num_shards):
        raise ValueError("need 0 <= shard < num_shards")
    return sorted(map_ids)[shard::num_shards]


def output_root() -> str:
    """results/ of the repository (override with --root, or the SKYROUTE_RESULTS environment variable)."""
    if os.environ.get("SKYROUTE_RESULTS"):
        return os.environ["SKYROUTE_RESULTS"]
    return os.path.join(REPO_ROOT, "results")


def raw_dir(experiment: str, shard: int, root: str = None) -> str:
    """<root>/raw/<experiment>/shard_<K>: per-map output of one shard (merged by `skyroute merge`)."""
    d = os.path.join(root or output_root(), "raw", experiment, "shard_%d" % shard)
    os.makedirs(d, exist_ok=True)
    return d


def atomic_write_csv(df: pd.DataFrame, path: str) -> None:
    tmp = path + ".tmp"
    df.to_csv(tmp, index=False)
    os.replace(tmp, path)
