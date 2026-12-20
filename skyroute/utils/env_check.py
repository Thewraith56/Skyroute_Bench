"""Environment check: run first everywhere (locally and as the first notebook cell).

Prints Python version, OS, CPU count and package versions; exits 1 with a clear message if a required
package is missing or broken (including a numba/numpy mismatch, caught by compiling a tiny function).
OMPL and Drake are optional and only reported.
"""
from __future__ import annotations

import importlib
import os
import platform
import sys

REQUIRED = ["numpy", "numba", "scipy", "pandas", "matplotlib", "yaml", "sklearn"]
OPTIONAL = ["ompl", "pydrake", "pyarrow"]
DISPLAY = {"yaml": "pyyaml", "sklearn": "scikit-learn", "pydrake": "drake"}


def version_of(name):
    try:
        mod = importlib.import_module(name)
    except Exception as e:  # ImportError or a broken binary
        return None, "%s: %s" % (type(e).__name__, e)
    return getattr(mod, "__version__", "installed (no __version__)"), ""


def main() -> int:
    problems = []
    print("python   ", sys.version.replace("\n", " "))
    print("os       ", platform.platform())
    print("cpu_count", os.cpu_count())
    if sys.version_info < (3, 10):
        problems.append("Python >= 3.10 required, found %s" % platform.python_version())
    elif sys.version_info >= (3, 14):
        print("WARNING: tested on Python 3.10 to 3.13; found %s" % platform.python_version())
    if sys.version_info >= (3, 13):
        try:
            import numba
            if tuple(int(x) for x in numba.__version__.split(".")[:2]) < (0, 61):
                problems.append("Python 3.13 needs numba >= 0.61, found %s" % numba.__version__)
        except ImportError:
            pass
    for name in REQUIRED:
        v, err = version_of(name)
        print("%-12s %s" % (DISPLAY.get(name, name), v if v else "MISSING (%s)" % err))
        if v is None:
            problems.append("required package %s missing or broken: %s" % (DISPLAY.get(name, name), err))
    for name in OPTIONAL:
        v, _ = version_of(name)
        print("%-12s %s" % (DISPLAY.get(name, name), v if v else "not installed (optional)"))
    if not problems:
        try:
            import numba
            import numpy as np

            @numba.njit(cache=False)
            def _f(a):
                s = 0.0
                for x in a:
                    s += x
                return s

            assert _f(np.arange(4.0)) == 6.0
            print("numba jit OK")
        except Exception as e:
            problems.append("numba cannot compile with this numpy: %s: %s" % (type(e).__name__, e))
    if problems:
        print("\nENVIRONMENT CHECK FAILED:")
        for p in problems:
            print("  -", p)
        print("Install with: pip install -e .   (or pip install -r requirements.txt)")
        return 1
    print("\nENVIRONMENT OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
