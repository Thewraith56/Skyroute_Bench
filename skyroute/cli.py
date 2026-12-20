"""The `skyroute` command line.

    skyroute list
    skyroute run <experiment> [--shard K --num-shards N] [--workers W] [--maps ID ...] [--mode ...]
    skyroute merge [--from-zips FOLDER ...]
    skyroute analyse [--no-figures]
    skyroute check-env
"""
from __future__ import annotations

import argparse
import os
import sys


def _cmd_list(args):
    from . import experiments as ex
    from .config import load_config
    rows = ex.table(load_config(args.config))
    w = max(len(r["experiment"]) for r in rows)
    print("%-*s  %-18s %-7s %-8s %9s  %s" % (w, "experiment", "config section", "where", "kind", "exp. rows",
                                            "description"))
    for r in rows:
        print("%-*s  %-18s %-7s %-8s %9d  %s" % (w, r["experiment"], r["section"], r["where"], r["kind"],
                                                r["expected_rows"], r["description"]))
    print("\nwhere: laptop = any machine; linux = Linux/WSL (OMPL has no Windows build); wsl = Linux/WSL "
          "(Drake has no Windows build). Time-budgeted experiments must not share the machine with other timed work.")
    return 0


def _cmd_run(args):
    from . import experiments as ex
    from .config import NO_TIME_CAP_ENV
    if args.no_time_cap:
        os.environ[NO_TIME_CAP_ENV] = "1"   # inherited by every worker process
    mod = ex.get(args.experiment)
    kw = dict(cfg_path=args.config, shard=args.shard, num_shards=args.num_shards, workers=args.workers,
              maps=args.maps, root=args.root)
    if args.experiment == "clearance_matched" and args.mode == "calibrate":
        return mod.calibrate(args.config, args.workers, args.root)
    if args.experiment == "visibility_graph_reference":
        return mod.run(mode=args.mode or "reference", **kw)
    return mod.run(**kw)


def _cmd_merge(args):
    from .analysis.merge import run
    return run(root=args.root, folders=args.from_zips, cfg_path=args.config)


def _cmd_analyse(args):
    from .analysis import run
    from .analysis.common import set_paths
    from .config import load_config
    if args.data:
        set_paths(data=args.data)
    if args.out:
        set_paths(tables=os.path.join(args.out, "tables"), figures=os.path.join(args.out, "figures"))
    n = run(load_config(args.config), figures=not args.no_figures)
    return 1 if n.get("FAIL", 0) else 0


def _cmd_check_env(args):
    from .utils.env_check import main
    return main()


def main(argv=None) -> int:
    os.environ.setdefault("NUMBA_NUM_THREADS", "1")
    ap = argparse.ArgumentParser(prog="skyroute", description="SkyRoute Bench: 3D path planners for drones in cities")
    ap.add_argument("--config", default=None, help="config file (default: config.yaml of the repository)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="every experiment with its config section, expected rows and where it runs")
    r = sub.add_parser("run", help="run one experiment (or one shard of it)")
    r.add_argument("experiment")
    r.add_argument("--shard", type=int, default=0)
    r.add_argument("--num-shards", type=int, default=1)
    r.add_argument("--workers", type=int, default=4)
    r.add_argument("--maps", nargs="*", default=None, help="restrict to these map ids")
    r.add_argument("--no-time-cap", action="store_true",
                   help="lift the shared 10 s wall-clock cap (expansion cap stays): reproduces the stored "
                        "deterministic results on a slower machine")
    r.add_argument("--root", default=None, help="output root (default: results/)")
    r.add_argument("--mode", default=None, help="clearance_matched: calibrate | run; visibility_graph_reference: "
                                                "reference | check")
    m = sub.add_parser("merge", help="merge raw shards (and output zips from other machines) into results/data")
    m.add_argument("--from-zips", nargs="*", default=None, help="folders with output zips copied from other machines")
    m.add_argument("--root", default=None)
    a = sub.add_parser("analyse", help="regenerate every table, figure and CHECKS.md from results/data")
    a.add_argument("--no-figures", action="store_true")
    a.add_argument("--data", default=None, help="data folder (default results/data)")
    a.add_argument("--out", default=None, help="output folder for tables/ and figures/ (default results/)")
    sub.add_parser("check-env", help="check Python and package versions")
    args = ap.parse_args(argv)
    return {"list": _cmd_list, "run": _cmd_run, "merge": _cmd_merge, "analyse": _cmd_analyse,
            "check-env": _cmd_check_env}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
