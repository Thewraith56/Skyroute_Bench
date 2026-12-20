"""The identical-query guard of every cross-planner comparison (skyroute.analysis.common.check_scope)."""
from __future__ import annotations

import pandas as pd
import pytest

from skyroute.analysis.common import check_scope


def _df(rows):
    return pd.DataFrame(rows, columns=["key", "map_id", "query_id", "success"])


def test_check_scope_passes_on_identical_pairs():
    d = _df([("own:astar", "m", "m_q00", True), ("own:astar", "m", "m_q01", False),
             ("own:lazy_theta", "m", "m_q00", True), ("own:lazy_theta", "m", "m_q01", True)])
    out = check_scope(d, ["own:astar", "own:lazy_theta"], {("m", "m_q00"), ("m", "m_q01")}, "t")
    assert len(out) == 4


def test_check_scope_fails_loudly_on_missing_pair():
    d = _df([("own:astar", "m", "m_q00", True), ("own:astar", "m", "m_q01", True),
             ("own:lazy_theta", "m", "m_q00", True)])
    with pytest.raises(SystemExit) as e:
        check_scope(d, ["own:astar", "own:lazy_theta"], {("m", "m_q00"), ("m", "m_q01")}, "t")
    assert "IDENTICAL-QUERY CHECK FAILED" in str(e.value)


def test_check_scope_restricts_to_scope():
    d = _df([("own:astar", "m", "m_q00", True), ("own:astar", "m", "m_q05", True),
             ("own:lazy_theta", "m", "m_q00", True)])
    out = check_scope(d, ["own:astar", "own:lazy_theta"], {("m", "m_q00")}, "t")
    assert set(out.query_id) == {"m_q00"}
