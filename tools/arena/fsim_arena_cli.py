#!/usr/bin/env python3
"""Command-line validator, catalog lister, headless batch runner, and Viewer publisher
for declarative ``fsim.scenario.v1`` scenarios.

Examples::

    python tools/arena/fsim_arena_cli.py list
    python tools/arena/fsim_arena_cli.py validate scenarios/
    python tools/arena/fsim_arena_cli.py run bvr_1v1_fox3 --duration 10 --record out.fsrec
    python tools/arena/fsim_arena_cli.py run bvr_4v4_awacs_ew --publish --world bvr4v4 --realtime
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
from typing import Any

SCENARIO_SCHEMA = "fsim.scenario.v1"
VALID_VIEW_MODES = frozenset({"realistic", "tacview"})
VALID_SIDES = frozenset({"blue", "red", "neutral"})
VALID_BEHAVIORS = frozenset({"bvr_patrol", "awacs_orbit", "tanker_orbit", "carrier_case1", "dogfight", "none"})
VALID_WEATHER_PRESETS = frozenset({"clear", "few", "scattered", "broken", "overcast", "rain"})
VALID_ROLES = frozenset({"ADMIN", "QB", "AVC", "LRE", "OBSERVER"})


def _repo_root() -> Path:
    return Path(__file__).resolve().parent.parent.parent


def _resolve_scenarios_dir(explicit: str | None) -> Path:
    if explicit:
        return Path(explicit).resolve()
    cwd_s = Path.cwd() / "scenarios"
    if cwd_s.is_dir():
        return cwd_s.resolve()
    return (_repo_root() / "scenarios").resolve()


def validate_spec_standalone(spec: Any) -> list[str]:
    """Pure-Python schema validator usable even without a compiled native fsim extension."""
    errors: list[str] = []
    if not isinstance(spec, dict):
        return ["scenario root must be a JSON object"]
    if spec.get("schema") != SCENARIO_SCHEMA:
        errors.append(f"schema must be {SCENARIO_SCHEMA!r}, got {spec.get('schema')!r}")
    if not isinstance(spec.get("id"), str) or not spec["id"].strip():
        errors.append("id must be a non-empty string")
    if not isinstance(spec.get("title_zh"), str) or not spec["title_zh"].strip():
        errors.append("title_zh must be a non-empty string")
    if not isinstance(spec.get("summary_zh"), str):
        errors.append("summary_zh must be a string")
    vm = spec.get("recommended_view_mode", "realistic")
    if vm not in VALID_VIEW_MODES:
        errors.append(f"recommended_view_mode must be in {sorted(VALID_VIEW_MODES)}, got {vm!r}")
    dur = spec.get("duration_s", 180.0)
    if not isinstance(dur, (int, float)) or not math.isfinite(dur) or dur <= 0.0:
        errors.append("duration_s must be positive finite")

    env = spec.get("environment")
    if env is not None:
        if not isinstance(env, dict):
            errors.append("environment must be an object")
        else:
            wp = env.get("weather_preset")
            if wp is not None and wp not in VALID_WEATHER_PRESETS:
                errors.append(f"environment.weather_preset invalid: {wp!r}")
            sea = env.get("sea_state")
            if sea is not None and (not isinstance(sea, (int, float)) or sea < 0 or sea > 6):
                errors.append("environment.sea_state must be in [0, 6]")

    aircraft = spec.get("aircraft")
    if not isinstance(aircraft, list) or not aircraft:
        errors.append("aircraft must be a non-empty list")
        return errors

    callsigns: set[str] = set()
    for i, ac in enumerate(aircraft):
        pfx = f"aircraft[{i}]"
        if not isinstance(ac, dict):
            errors.append(f"{pfx} must be an object")
            continue
        cs = ac.get("callsign")
        if not isinstance(cs, str) or not cs.strip():
            errors.append(f"{pfx}.callsign must be a non-empty string")
        elif cs in callsigns:
            errors.append(f"{pfx}.callsign duplicate {cs!r}")
        else:
            callsigns.add(cs)
        if not isinstance(ac.get("type"), str) or not ac["type"].strip():
            errors.append(f"{pfx}.type must be a non-empty string")
        if ac.get("side", "neutral") not in VALID_SIDES:
            errors.append(f"{pfx}.side invalid: {ac.get('side')!r}")
        for key, lo, hi in (
            ("latitude_deg", -90.0, 90.0),
            ("longitude_deg", -180.0, 180.0),
            ("altitude_msl_m", -500.0, 60000.0),
            ("airspeed_ms", 0.0, 1500.0),
        ):
            val = ac.get(key)
            if not isinstance(val, (int, float)) or not math.isfinite(val) or not (lo <= val <= hi):
                errors.append(f"{pfx}.{key} must be in [{lo}, {hi}]")
        ff = ac.get("fuel_fraction", 0.8)
        if not isinstance(ff, (int, float)) or not (0.01 <= ff <= 1.0):
            errors.append(f"{pfx}.fuel_fraction must be in [0.01, 1.0]")
        if ac.get("behavior", "none") not in VALID_BEHAVIORS:
            errors.append(f"{pfx}.behavior invalid: {ac.get('behavior')!r}")

    for idx, dl in enumerate(spec.get("datalinks", []) or []):
        if not isinstance(dl, dict):
            errors.append(f"datalinks[{idx}] must be an object")
            continue
        for m in dl.get("members", []) or []:
            if m not in callsigns:
                errors.append(f"datalinks[{idx}] references unknown callsign {m!r}")

    for idx, role in enumerate(spec.get("c2_roles", []) or []):
        if not isinstance(role, dict):
            errors.append(f"c2_roles[{idx}] must be an object")
            continue
        if role.get("callsign") not in callsigns:
            errors.append(f"c2_roles[{idx}] references unknown callsign {role.get('callsign')!r}")
        if str(role.get("role", "QB")).upper() not in VALID_ROLES:
            errors.append(f"c2_roles[{idx}].role invalid")
        for sub in role.get("subordinates", []) or []:
            if sub not in callsigns:
                errors.append(f"c2_roles[{idx}] references unknown subordinate {sub!r}")

    return errors


def _cmd_list(args: argparse.Namespace) -> int:
    sdir = _resolve_scenarios_dir(args.dir)
    if not sdir.is_dir():
        print(f"scenarios directory not found: {sdir}", file=sys.stderr)
        return 1
    rows = []
    for p in sorted(sdir.glob("*.json")):
        try:
            spec = json.loads(p.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if validate_spec_standalone(spec):
            continue
        rows.append({
            "id": spec["id"],
            "title_zh": spec.get("title_zh", spec["id"]),
            "category_zh": spec.get("category_zh", ""),
            "recommended_view_mode": spec.get("recommended_view_mode", "realistic"),
            "aircraft_count": len(spec.get("aircraft", [])),
            "duration_s": spec.get("duration_s", 180.0),
            "path": str(p),
        })
    if args.json:
        print(json.dumps(rows, ensure_ascii=False, indent=2))
    else:
        for r in rows:
            print(f"{r['id']:32s} [{r['recommended_view_mode']:9s}] {r['aircraft_count']:2d} ac  {r['title_zh']}")
    return 0


def _cmd_validate(args: argparse.Namespace) -> int:
    target = Path(args.target)
    files: list[Path] = []
    if target.is_dir():
        files = sorted(target.glob("*.json"))
    elif target.is_file():
        files = [target]
    else:
        print(f"path not found: {target}", file=sys.stderr)
        return 2
    if not files:
        print(f"no .json scenario files found under {target}", file=sys.stderr)
        return 2

    failures = 0
    results = []
    for f in files:
        try:
            spec = json.loads(f.read_text(encoding="utf-8"))
            errs = validate_spec_standalone(spec)
        except Exception as exc:
            errs = [str(exc)]
        ok = len(errs) == 0
        if not ok:
            failures += 1
        results.append({"file": str(f), "valid": ok, "errors": errs})
        if not args.json:
            status = "OK" if ok else "FAIL"
            print(f"[{status}] {f.name}" + ("" if ok else " -> " + "; ".join(errs)))

    if args.json:
        print(json.dumps({"checked": len(files), "failures": failures, "results": results}, ensure_ascii=False, indent=2))
    return 0 if failures == 0 else 1


def _configure_python_sdk_path(extra_path: str | None) -> None:
    if extra_path:
        p = Path(extra_path).resolve()
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))
        bin_dir = p / "fsim" / "bin"
        if bin_dir.is_dir() and not os.environ.get("FSIM_DLL_DIR"):
            os.environ["FSIM_DLL_DIR"] = str(bin_dir)
        build_bin = p.parent / "bin"
        if build_bin.is_dir() and (build_bin / "libfsim.dll").is_file() and not os.environ.get("FSIM_DLL_DIR"):
            os.environ["FSIM_DLL_DIR"] = str(build_bin)

    repo_py = _repo_root() / "python"
    if repo_py.is_dir() and str(repo_py) not in sys.path:
        sys.path.append(str(repo_py))


def _cmd_run(args: argparse.Namespace) -> int:
    _configure_python_sdk_path(args.python_path)
    import fsim  # noqa: E402
    repo_fsim = _repo_root() / "python" / "fsim"
    if repo_fsim.is_dir():
        pkg_path = getattr(fsim, "__path__", None)
        if isinstance(pkg_path, list) and str(repo_fsim) not in pkg_path:
            pkg_path.insert(0, str(repo_fsim))
    from fsim import arena  # noqa: E402

    stop_requested = False

    def _handle_signal(_signum: int, _frame: Any) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _handle_signal)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _handle_signal)

    sdir = _resolve_scenarios_dir(args.dir)
    with arena.ArenaEnv(
        args.scenario,
        world_name=args.world,
        publish=bool(args.publish),
        record_path=args.record,
        live_carriers_path=args.live_carriers,
        weather_override=args.weather or None,
        loadout_override=args.loadout or None,
        seed_override=args.seed,
        scenarios_dir=sdir,
        auto_reset=True,
    ) as env:
        step_s = max(1e-4, env.step_seconds)
        if args.steps is not None:
            total_steps = max(1, int(args.steps))
        elif args.duration is not None:
            total_steps = max(1, int(round(float(args.duration) / step_s)))
        else:
            dur = float(env.spec.get("duration_s", 180.0))
            total_steps = max(1, int(round(dur / step_s)))

        batch = max(1, int(args.step_batch))
        wall_start = time.perf_counter()
        steps_done = 0
        debrief: dict[str, Any] = env.debrief()

        while not stop_requested and steps_done < total_steps:
            chunk = min(batch, total_steps - steps_done)
            _obs, debrief, done, _info = env.step(steps=chunk)
            steps_done += chunk

            if args.realtime:
                target_wall = wall_start + env.sim_time
                remaining = target_wall - time.perf_counter()
                if remaining > 0.001:
                    time.sleep(min(remaining, 0.05))
            if done and not args.publish:
                break

        debrief["steps_executed"] = steps_done
        debrief["wall_seconds"] = round(time.perf_counter() - wall_start, 3)
        if args.json:
            print(json.dumps(debrief, ensure_ascii=False, indent=2))
        else:
            print(
                f"scenario={debrief['scenario_id']} sim_time={debrief['sim_time']:.2f}s "
                f"steps={steps_done} alive={debrief['alive_by_side']} "
                f"weapons={debrief['weapons_released']} hits={debrief['weapon_hits']}"
            )
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="fsim_arena_cli",
        description="Declarative fsim.scenario.v1 validator, catalog lister, and runner.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_list = sub.add_parser("list", help="List available fsim.scenario.v1 scenarios")
    p_list.add_argument("--dir", default=None, help="Scenarios directory (default: scenarios/)")
    p_list.add_argument("--json", action="store_true", help="Output JSON")
    p_list.set_defaults(func=_cmd_list)

    p_val = sub.add_parser("validate", help="Validate a scenario JSON file or directory")
    p_val.add_argument("target", help="Scenario .json file or directory")
    p_val.add_argument("--json", action="store_true", help="Output JSON")
    p_val.set_defaults(func=_cmd_validate)

    p_run = sub.add_parser("run", help="Run a scenario headless or publish live to flightsim-viewer")
    p_run.add_argument("scenario", help="Scenario ID, stem, or path to .json file")
    p_run.add_argument("--dir", default=None, help="Scenarios directory override")
    p_run.add_argument("--python-path", default=None, help="Built fsim python package directory")
    p_run.add_argument("--world", default=None, help="Published world name")
    p_run.add_argument("--publish", action="store_true", help="Publish live world to shared memory for flightsim-viewer")
    p_run.add_argument("--realtime", action="store_true", help="Pace simulation clock to 1x wall-clock time")
    p_run.add_argument("--record", default=None, help="Optional .fsrec recording output path")
    p_run.add_argument("--live-carriers", default=None, help="Optional atomic live carrier state JSON path for Viewer sync")
    p_run.add_argument("--weather", default=None, help="Override weather preset (clear|few|scattered|broken|overcast|rain)")
    p_run.add_argument("--loadout", default=None, help="Override loadout (clean|air_superiority|external_tanks)")
    p_run.add_argument("--seed", type=int, default=None, help="Override scenario RNG seed")
    p_run.add_argument("--steps", type=int, default=None, help="Exact number of ArenaEnv steps to run")
    p_run.add_argument("--duration", type=float, default=None, help="Simulation duration in seconds")
    p_run.add_argument("--step-batch", type=int, default=3, help="World steps per behavior/pacing tick")
    p_run.add_argument("--json", action="store_true", help="Print debrief summary as JSON")
    p_run.set_defaults(func=_cmd_run)
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
