"""Store returned paths so references and shortcut passes can be recomputed and audited.

One compressed .npz per (experiment, shard, map), keys "<query_id>|<planner>|<seed>|<budget>"
(budget "-" when the planner has no time budget).
"""
from __future__ import annotations

import os
from typing import Dict

import numpy as np


def path_key(query_id: str, planner: str, seed, budget=None) -> str:
    b = "-" if budget is None or (isinstance(budget, float) and np.isnan(budget)) else "%g" % budget
    return "%s|%s|%s|%s" % (query_id, planner, int(seed), b)


def save_paths(path: str, paths: Dict[str, np.ndarray]) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp.npz"
    np.savez_compressed(tmp, **{k: np.asarray(v, dtype=np.float64) for k, v in paths.items()})
    os.replace(tmp, path)


def load_paths(path: str) -> Dict[str, np.ndarray]:
    with np.load(path) as z:
        return {k: z[k] for k in z.files}
