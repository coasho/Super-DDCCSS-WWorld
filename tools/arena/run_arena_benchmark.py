#!/usr/bin/env python3
"""Standalone CLI entrypoint for multi-seed Arena evaluation and VecEnv benchmarking.

Examples:
  python tools/arena/run_arena_benchmark.py eval sead_sam_suppression --seeds 1001,1002 --duration 90 --json-out eval.json --md-out eval.md
  python tools/arena/run_arena_benchmark.py vecenv --num-envs 16 --steps 200 --json-out vec.json
"""

from __future__ import annotations

import os
from pathlib import Path
import sys


def _bootstrap_python_path() -> None:
    here = Path(__file__).resolve()
    root = here.parent.parent.parent
    candidates = [
        root / "build" / "ucrt64-release" / "python",
        root / "build" / "ucrt64-headless" / "python",
        root / "python",
    ]
    env_py = os.environ.get("FSIM_PYTHON_DIR")
    if env_py:
        candidates.insert(0, Path(env_py))
    for cand in candidates:
        if (cand / "fsim" / "_native.pyd").is_file():
            if str(cand) not in sys.path:
                sys.path.insert(0, str(cand))
            break
    # Allow repository source python/fsim/*.py to overlay staged pure-Python modules when running from checkout.
    src_py = root / "python"
    if (src_py / "fsim" / "arena_benchmark.py").is_file() and str(src_py) not in sys.path:
        sys.path.append(str(src_py))


def main() -> int:
    _bootstrap_python_path()
    from fsim.arena_benchmark import main as bench_main

    return int(bench_main(sys.argv[1:]))


if __name__ == "__main__":
    raise SystemExit(main())
