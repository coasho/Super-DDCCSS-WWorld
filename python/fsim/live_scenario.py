"""Executable Python Live Scenario projects (`scenarios/<id>/main.py` or legacy `scenario.py`) and strict child replay runs.

Core product architecture:
1. A Live Real-Time Scenario project (`scenarios/<id>/`) is the ONLY first-class entity.
   Each project directory contains an entry script (`main.py` preferred, falling back cleanly
   to `scenario.py` for backward compatibility) plus arbitrary Python submodules, subdirectories
   (e.g. `carriers/fleet.py`, `agents/airwing.py`, `weather.py`, `params.json`), and strictly
   nested derived replays under `runs/`.
2. Recorded replays (`scenarios/<id>/runs/<run_id>.fsrec`) are strictly child derivatives of
   their parent Live Scenario (`1 Live Scenario -> 0..N Child Replay Runs`). Orphan replays
   without a parent entry script (`main.py` or `scenario.py`) are rejected and purgeable via
   `ScenarioStore`.
3. Every entry script exposes:
   - A top-level literal dict `SCENARIO_META = {...}` parseable safely via `ast.literal_eval`
     in < 1 ms without importing or executing user code.
   - `setup(sim)` to configure environment, carriers, aircraft, datalinks, C2 roles & behaviors
     (may leave 0 entities for a clean full 3-D WGS-84 Earth initial view).
   - Optional `on_step(sim, t, dt)` for closed-loop real-time dynamics & stochastic perturbations.
   - Optional `on_command(sim, cmd)` for live interactive runtime commands from the Viewer or MCP.
"""

from __future__ import annotations

import ast
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
import hashlib
import importlib
import importlib.util
import json
import math
import os
from pathlib import Path, PureWindowsPath
import random
import re
import secrets
import shutil
import sys
from typing import Any, Callable, Mapping, Sequence

SCENARIO_RUN_SCHEMA = "fsim.live_run.v1"
VALID_WEATHER_PRESETS = ("clear", "few", "scattered", "broken", "overcast", "rain")
VALID_VIEW_MODES = ("realistic", "tacview")
VALID_SIDES = ("blue", "red", "neutral")
ENTRY_SCRIPT_CANDIDATES = ("main.py", "scenario.py")
MAX_PROJECT_FILE_BYTES = 2 * 1024 * 1024

SCENARIO_ID_RE = re.compile(r"^[a-z0-9][a-z0-9_-]{0,63}$")
RUN_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,95}$")
_RESERVED_FS_NAMES = frozenset({
    "con", "prn", "aux", "nul",
    *(f"com{i}" for i in range(1, 10)),
    *(f"lpt{i}" for i in range(1, 10)),
})
_INVALID_PATH_CHARS_RE = re.compile(r'[<>:"|?*\x00-\x1f]')
_LOADED_PROJECT_ROOTS: set[Path] = set()

_WEATHER_TABLE: dict[str, dict[str, float]] = {
    "clear": {"cloud_cover": 0.0, "cloud_base_m": 3500.0, "visibility_m": 50000.0, "precipitation": 0.0},
    "few": {"cloud_cover": 0.2, "cloud_base_m": 2400.0, "visibility_m": 45000.0, "precipitation": 0.0},
    "scattered": {"cloud_cover": 0.4, "cloud_base_m": 1800.0, "visibility_m": 38000.0, "precipitation": 0.0},
    "broken": {"cloud_cover": 0.7, "cloud_base_m": 1200.0, "visibility_m": 25000.0, "precipitation": 0.0},
    "overcast": {"cloud_cover": 0.95, "cloud_base_m": 900.0, "visibility_m": 16000.0, "precipitation": 0.1},
    "rain": {"cloud_cover": 1.0, "cloud_base_m": 600.0, "visibility_m": 8000.0, "precipitation": 0.8},
}

_EARTH_MEAN_R = 6371008.8

DEFAULT_SCENARIO_META: dict[str, Any] = {
    "title": "",
    "description": "",
    "tags": [],
    "origin_lat": 37.6,
    "origin_lon": -122.4,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 3,
    "default_view": "realistic",
    "duration_s": 240.0,
}

_SIDECAR_SUFFIXES = (
    ".run.json",
    ".carriers.json",
    ".meta.json",
    ".fsrec.carriers.json",
    ".fsrec.meta.json",
    ".fsrec.tact",
    ".fsrec.vfx",
    ".fsrec.debris",
    ".fsrec.m15",
    ".fsrec.wdiag",
)


def _wrap_angle_rad(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _sha256_text(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def resolve_entry_script(project_dir: Path | str) -> Path | None:
    """Resolve a scenario project's entry script, preferring `main.py` and falling back to `scenario.py`."""
    pdir = Path(project_dir)
    if not pdir.is_dir():
        return None
    for part in pdir.parts:
        if part.lower() == ".codex":
            return None
    for name in ENTRY_SCRIPT_CANDIDATES:
        cand = pdir / name
        if cand.is_file():
            return cand.resolve()
    return None


def make_blank_scenario_code(
    scenario_id: str,
    *,
    title: str | None = None,
    description: str = "",
    origin_lat: float = 22.0,
    origin_lon: float = 112.0,
) -> str:
    """Generate a clean blank empty-Earth `main.py` scenario (0 entities -> full 3-D WGS-84 Earth)."""
    clean_title = (title or "").strip() or str(scenario_id)
    clean_desc = (description or "").strip()
    return (
        '"""Live Scenario project entry point."""\n\n'
        "SCENARIO_META = {\n"
        f'    "title": {json.dumps(clean_title, ensure_ascii=False)},\n'
        f'    "description": {json.dumps(clean_desc, ensure_ascii=False)},\n'
        '    "tags": ["live"],\n'
        f'    "origin_lat": {float(origin_lat)!r},\n'
        f'    "origin_lon": {float(origin_lon)!r},\n'
        '    "local_solar_hour": 14.2,\n'
        '    "weather": "few",\n'
        '    "sea_state": 3,\n'
        '    "default_view": "realistic",\n'
        '    "duration_s": 240.0,\n'
        "}\n\n\n"
        "def setup(sim):\n"
        "    pass\n\n\n"
        "def on_step(sim, t, dt):\n"
        "    pass\n"
    )


def _validate_project_rel_path(project_dir: Path, rel_path: str) -> tuple[str, Path]:
    """Validate and resolve a safe relative POSIX path strictly inside `project_dir` (never `runs/` or `.codex`)."""
    if not isinstance(rel_path, str):
        raise ValueError("project file path must be a string")
    raw = rel_path.strip()
    if not raw:
        raise ValueError("project file path must not be empty")
    if len(raw) > 256:
        raise ValueError("project file path exceeds maximum length (256)")
    if "\x00" in raw:
        raise ValueError("project file path must not contain NUL bytes")
    if raw.startswith(("/", "\\")) or ":" in raw or Path(raw).is_absolute() or PureWindowsPath(raw).is_absolute():
        raise ValueError(f"absolute or drive-qualified project file path is forbidden: {rel_path!r}")

    normalized = raw.replace("\\", "/")
    parts = normalized.split("/")
    for seg in parts:
        if not seg or seg in (".", ".."):
            raise ValueError(f"path traversal or empty segment is forbidden: {rel_path!r}")
        low = seg.lower()
        if low == ".codex":
            raise ValueError(f"access to restricted .codex path is forbidden: {rel_path!r}")
        if seg.startswith("."):
            raise ValueError(f"hidden file or directory segment is forbidden: {rel_path!r}")
        if low == "__pycache__":
            raise ValueError(f"__pycache__ path is forbidden: {rel_path!r}")
        if _INVALID_PATH_CHARS_RE.search(seg):
            raise ValueError(f"invalid character in project file path: {rel_path!r}")
        stem = seg.split(".", 1)[0].lower()
        if stem in _RESERVED_FS_NAMES:
            raise ValueError(f"reserved filename is forbidden: {rel_path!r}")

    if parts[0].lower() == "runs":
        raise ValueError(f"direct project file access inside runs/ is forbidden: {rel_path!r}")

    norm_posix = "/".join(parts)
    proj_resolved = project_dir.resolve()
    target = (proj_resolved / norm_posix).resolve()
    try:
        target.relative_to(proj_resolved)
    except ValueError as exc:
        raise ValueError(f"path escapes scenario project directory: {rel_path!r}") from exc
    for p in target.parts:
        if p.lower() == ".codex":
            raise ValueError(f"access to restricted .codex path is forbidden: {rel_path!r}")
    return norm_posix, target


def _list_project_files_in_dir(project_dir: Path, entry_name: str | None = None) -> list[str]:
    """List sorted relative POSIX file paths inside `project_dir`, excluding `runs/`, `__pycache__/`, and dotfiles."""
    if not project_dir.is_dir():
        return []
    proj_resolved = project_dir.resolve()
    found: list[str] = []
    for root_str, dirnames, filenames in os.walk(proj_resolved):
        # Prune disallowed directories in-place so os.walk never enters them.
        dirnames[:] = sorted(
            d for d in dirnames
            if d
            and not d.startswith(".")
            and d.lower() not in ("runs", "__pycache__", ".codex")
        )
        root_path = Path(root_str)
        for fname in sorted(filenames):
            if not fname or fname.startswith(".") or fname.lower() == ".codex":
                continue
            fpath = root_path / fname
            try:
                resolved = fpath.resolve()
                rel = resolved.relative_to(proj_resolved)
            except (OSError, ValueError):
                continue
            if not fpath.is_file():
                continue
            rel_posix = rel.as_posix()
            if any(part.startswith(".") or part.lower() in ("runs", "__pycache__", ".codex") for part in rel.parts):
                continue
            found.append(rel_posix)
    found.sort()
    eff_entry = entry_name
    if eff_entry is None:
        resolved_entry = resolve_entry_script(project_dir)
        eff_entry = resolved_entry.name if resolved_entry is not None else None
    if eff_entry and eff_entry in found:
        found.remove(eff_entry)
        found.insert(0, eff_entry)
    return found


def _atomic_write_text(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def _extract_meta_ast_node(tree: ast.Module) -> ast.AST | None:
    for node in tree.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == "SCENARIO_META":
                    return node.value
        elif isinstance(node, ast.AnnAssign):
            if isinstance(node.target, ast.Name) and node.target.id == "SCENARIO_META":
                return node.value
    return None


@dataclass(frozen=True)
class ScenarioValidationResult:
    """Result of static AST validation of a `scenario.py` script (never executes code)."""

    valid: bool
    errors: tuple[str, ...] = ()
    meta: dict[str, Any] = field(default_factory=dict)
    hooks: tuple[str, ...] = ()

    def to_dict(self) -> dict[str, Any]:
        return {
            "valid": self.valid,
            "errors": list(self.errors),
            "meta": dict(self.meta),
            "hooks": list(self.hooks),
        }


def validate_scenario_code(code: str) -> ScenarioValidationResult:
    """Validate Python syntax, literal `SCENARIO_META`, and hook signatures via `ast` alone."""
    if not isinstance(code, str) or not code.strip():
        return ScenarioValidationResult(False, ("scenario code must be a non-empty string",))

    try:
        tree = ast.parse(code, filename="scenario.py")
    except SyntaxError as exc:
        loc = f"line {exc.lineno}, col {exc.offset}" if exc.lineno else "unknown location"
        return ScenarioValidationResult(False, (f"Python syntax error at {loc}: {exc.msg}",))

    errors: list[str] = []
    meta = dict(DEFAULT_SCENARIO_META)
    meta["tags"] = []

    meta_node = _extract_meta_ast_node(tree)
    if meta_node is None:
        errors.append("missing top-level SCENARIO_META = {...} dictionary")
    else:
        try:
            raw_meta = ast.literal_eval(meta_node)
        except Exception as exc:
            errors.append(f"SCENARIO_META must be a literal dict parseable by ast.literal_eval: {exc}")
            raw_meta = None

        if raw_meta is not None:
            if not isinstance(raw_meta, dict):
                errors.append("SCENARIO_META must be a dict")
            else:
                title = raw_meta.get("title")
                if not isinstance(title, str) or not title.strip():
                    errors.append("SCENARIO_META['title'] must be a non-empty string")
                else:
                    meta["title"] = title.strip()

                desc = raw_meta.get("description", "")
                if not isinstance(desc, str):
                    errors.append("SCENARIO_META['description'] must be a string")
                else:
                    meta["description"] = desc.strip()

                tags = raw_meta.get("tags", [])
                if not isinstance(tags, (list, tuple)) or not all(isinstance(t, str) for t in tags):
                    errors.append("SCENARIO_META['tags'] must be a list of strings")
                else:
                    meta["tags"] = [t.strip() for t in tags if t.strip()]

                lat = raw_meta.get("origin_lat", DEFAULT_SCENARIO_META["origin_lat"])
                if not isinstance(lat, (int, float)) or not math.isfinite(lat) or not (-90.0 <= float(lat) <= 90.0):
                    errors.append("SCENARIO_META['origin_lat'] must be in [-90, 90]")
                else:
                    meta["origin_lat"] = float(lat)

                lon = raw_meta.get("origin_lon", DEFAULT_SCENARIO_META["origin_lon"])
                if not isinstance(lon, (int, float)) or not math.isfinite(lon) or not (-180.0 <= float(lon) <= 180.0):
                    errors.append("SCENARIO_META['origin_lon'] must be in [-180, 180]")
                else:
                    meta["origin_lon"] = float(lon)

                solar = raw_meta.get("local_solar_hour", DEFAULT_SCENARIO_META["local_solar_hour"])
                if not isinstance(solar, (int, float)) or not math.isfinite(solar) or not (0.0 <= float(solar) <= 24.0):
                    errors.append("SCENARIO_META['local_solar_hour'] must be in [0, 24]")
                else:
                    meta["local_solar_hour"] = float(solar)

                weather = raw_meta.get("weather", DEFAULT_SCENARIO_META["weather"])
                if not isinstance(weather, str) or weather not in VALID_WEATHER_PRESETS:
                    errors.append(f"SCENARIO_META['weather'] must be one of {list(VALID_WEATHER_PRESETS)}")
                else:
                    meta["weather"] = weather

                sea_state = raw_meta.get("sea_state", DEFAULT_SCENARIO_META["sea_state"])
                if isinstance(sea_state, bool) or not isinstance(sea_state, (int, float)) or not (0 <= int(sea_state) <= 6):
                    errors.append("SCENARIO_META['sea_state'] must be an integer in [0, 6]")
                else:
                    meta["sea_state"] = int(sea_state)

                default_view = raw_meta.get("default_view", DEFAULT_SCENARIO_META["default_view"])
                if not isinstance(default_view, str) or default_view not in VALID_VIEW_MODES:
                    errors.append(f"SCENARIO_META['default_view'] must be one of {list(VALID_VIEW_MODES)}")
                else:
                    meta["default_view"] = default_view

                dur = raw_meta.get("duration_s", DEFAULT_SCENARIO_META["duration_s"])
                if isinstance(dur, bool) or not isinstance(dur, (int, float)) or not math.isfinite(dur) or float(dur) <= 0.0:
                    errors.append("SCENARIO_META['duration_s'] must be a positive finite number")
                else:
                    meta["duration_s"] = float(dur)

                # Preserve any additional literal metadata keys cleanly
                for k, v in raw_meta.items():
                    if k not in meta and isinstance(k, str):
                        meta[k] = v

    funcs: dict[str, ast.FunctionDef] = {}
    for node in tree.body:
        if isinstance(node, ast.FunctionDef):
            funcs[node.name] = node

    found_hooks: list[str] = []
    if "setup" not in funcs:
        errors.append("missing required hook function: def setup(sim):")
    else:
        found_hooks.append("setup")
        s_args = funcs["setup"].args
        pos_count = len(s_args.posonlyargs) + len(s_args.args)
        if pos_count < 1 and s_args.vararg is None:
            errors.append("setup() must accept at least one argument: def setup(sim):")

    if "on_step" in funcs:
        found_hooks.append("on_step")
        st_args = funcs["on_step"].args
        pos_count = len(st_args.posonlyargs) + len(st_args.args)
        if pos_count < 3 and st_args.vararg is None:
            errors.append("on_step() must accept (sim, t, dt)")

    if "on_command" in funcs:
        found_hooks.append("on_command")
        cmd_args = funcs["on_command"].args
        pos_count = len(cmd_args.posonlyargs) + len(cmd_args.args)
        if pos_count < 2 and cmd_args.vararg is None:
            errors.append("on_command() must accept (sim, cmd)")

    return ScenarioValidationResult(
        valid=(len(errors) == 0),
        errors=tuple(errors),
        meta=meta,
        hooks=tuple(found_hooks),
    )


def parse_scenario_meta(source: str | Path) -> dict[str, Any]:
    """Parse `SCENARIO_META` from a `scenario.py` path or source string in < 1 ms using `ast`."""
    if isinstance(source, Path) or (isinstance(source, str) and "\n" not in source and Path(source).is_file()):
        code = Path(source).read_text(encoding="utf-8")
    else:
        code = str(source)
    res = validate_scenario_code(code)
    if not res.valid and not res.meta.get("title"):
        raise ValueError("invalid scenario.py: " + "; ".join(res.errors))
    return dict(res.meta)


@dataclass(frozen=True)
class ChildRunRecord:
    """A derived replay run strictly owned by `scenarios/<scenario_id>/runs/<run_id>.fsrec`."""

    scenario_id: str
    run_id: str
    fsrec_path: Path
    run_json_path: Path
    created_at: str
    seed: int
    duration_s: float
    script_sha256: str
    file_size_bytes: int
    has_carriers_sidecar: bool
    sidecars: dict[str, str] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "scenario_id": self.scenario_id,
            "run_id": self.run_id,
            "fsrec_path": str(self.fsrec_path),
            "run_json_path": str(self.run_json_path),
            "created_at": self.created_at,
            "seed": self.seed,
            "duration_s": self.duration_s,
            "script_sha256": self.script_sha256,
            "file_size_bytes": self.file_size_bytes,
            "has_carriers_sidecar": self.has_carriers_sidecar,
            "sidecars": dict(self.sidecars),
        }


@dataclass(frozen=True)
class LiveScenarioRecord:
    """Summary of one executable Live Scenario project (`scenarios/<id>/`) and its child runs."""

    id: str
    title: str
    description: str
    tags: tuple[str, ...]
    origin_lat: float
    origin_lon: float
    local_solar_hour: float
    weather: str
    sea_state: int
    default_view: str
    duration_s: float
    script_path: Path
    script_sha256: str
    derived_runs: tuple[ChildRunRecord, ...] = ()
    meta: dict[str, Any] = field(default_factory=dict)
    entry_file: str = "main.py"
    files: tuple[str, ...] = ()

    @property
    def derived_run_count(self) -> int:
        return len(self.derived_runs)

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "title": self.title,
            "description": self.description,
            "tags": list(self.tags),
            "origin_lat": self.origin_lat,
            "origin_lon": self.origin_lon,
            "local_solar_hour": self.local_solar_hour,
            "weather": self.weather,
            "sea_state": self.sea_state,
            "default_view": self.default_view,
            "duration_s": self.duration_s,
            "entry_file": self.entry_file,
            "files": list(self.files),
            "script_path": str(self.script_path),
            "script_sha256": self.script_sha256,
            "derived_run_count": self.derived_run_count,
            "derived_runs": [r.to_dict() for r in self.derived_runs],
        }


@dataclass(frozen=True)
class LiveScenarioDetail(LiveScenarioRecord):
    """Full Live Scenario payload including readable/editable Python source code."""

    python_code: str = ""

    def to_dict(self) -> dict[str, Any]:
        d = super().to_dict()
        d["python_code"] = self.python_code
        d["metadata"] = dict(self.meta)
        return d


def find_live_scenarios_dir(root: str | Path | None = None) -> Path:
    """Locate the repository or configured `scenarios/` root directory."""
    if root is not None:
        return Path(root).resolve()
    cwd_s = Path.cwd() / "scenarios"
    if cwd_s.is_dir():
        return cwd_s.resolve()
    here = Path(__file__).resolve()
    for base in (here.parent.parent.parent, here.parent.parent.parent.parent):
        cand = base / "scenarios"
        if cand.is_dir():
            return cand.resolve()
    return cwd_s.resolve()


class ScenarioStore:
    """Filesystem store enforcing `1 Live Scenario (scenario.py) -> 0..N Child Runs (runs/*.fsrec)`.

    Orphan `.fsrec` files without a parent `scenarios/<id>/scenario.py` are NEVER listed and
    can be detected/purged explicitly via `find_orphan_runs()` / `purge_orphan_runs()`.
    """

    def __init__(self, scenarios_root: str | Path | None = None):
        self.root = find_live_scenarios_dir(scenarios_root)

    @staticmethod
    def validate_scenario_id(scenario_id: str) -> str:
        sid = str(scenario_id or "").strip()
        if not SCENARIO_ID_RE.match(sid):
            raise ValueError(
                f"invalid scenario_id {scenario_id!r}: must match {SCENARIO_ID_RE.pattern}"
            )
        return sid

    @staticmethod
    def validate_run_id(run_id: str) -> str:
        rid = str(run_id or "").strip()
        if not RUN_ID_RE.match(rid) or ".." in rid or "/" in rid or "\\" in rid:
            raise ValueError(f"invalid run_id {run_id!r}")
        return rid

    @staticmethod
    def validate_scenario_code(code: str) -> ScenarioValidationResult:
        return validate_scenario_code(code)

    def scenario_dir(self, scenario_id: str) -> Path:
        sid = self.validate_scenario_id(scenario_id)
        return self.root / sid

    def entry_script_path(self, scenario_id: str) -> Path | None:
        return resolve_entry_script(self.scenario_dir(scenario_id))

    def script_path(self, scenario_id: str) -> Path:
        sdir = self.scenario_dir(scenario_id)
        resolved = resolve_entry_script(sdir)
        return resolved if resolved is not None else (sdir / "main.py")

    def runs_dir(self, scenario_id: str) -> Path:
        return self.scenario_dir(scenario_id) / "runs"

    def _scan_child_runs(self, scenario_id: str) -> tuple[ChildRunRecord, ...]:
        rdir = self.runs_dir(scenario_id)
        if not rdir.is_dir():
            return ()
        records: list[ChildRunRecord] = []
        for fsrec in sorted(rdir.glob("*.fsrec")):
            if not fsrec.is_file():
                continue
            run_id = fsrec.stem
            if not RUN_ID_RE.match(run_id):
                continue
            run_json_path = rdir / f"{run_id}.run.json"
            created_at = ""
            seed = 0
            duration_s = 0.0
            script_sha = ""
            if run_json_path.is_file():
                try:
                    meta = json.loads(run_json_path.read_text(encoding="utf-8"))
                    if isinstance(meta, dict):
                        rec_sid = str(meta.get("scenario_id", scenario_id))
                        if rec_sid and rec_sid != scenario_id:
                            # Reject mis-parented / moved orphan run
                            continue
                        created_at = str(meta.get("created_at", ""))
                        seed = int(meta.get("seed", 0))
                        duration_s = float(meta.get("duration_s", 0.0))
                        script_sha = str(meta.get("script_sha256", ""))
                except (OSError, ValueError, TypeError):
                    pass
            st = fsrec.stat()
            if not created_at:
                created_at = datetime.fromtimestamp(st.st_mtime, tz=timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

            sidecars: dict[str, str] = {}
            car1 = rdir / f"{run_id}.carriers.json"
            car2 = rdir / f"{run_id}.fsrec.carriers.json"
            if car1.is_file():
                sidecars["carriers"] = str(car1)
            elif car2.is_file():
                sidecars["carriers"] = str(car2)
            for tag, ext in (("tact", ".fsrec.tact"), ("vfx", ".fsrec.vfx"), ("debris", ".fsrec.debris"), ("m15", ".fsrec.m15")):
                cand = rdir / f"{run_id}{ext}"
                if cand.is_file():
                    sidecars[tag] = str(cand)
            if run_json_path.is_file():
                sidecars["run_json"] = str(run_json_path)

            records.append(
                ChildRunRecord(
                    scenario_id=scenario_id,
                    run_id=run_id,
                    fsrec_path=fsrec.resolve(),
                    run_json_path=run_json_path.resolve(),
                    created_at=created_at,
                    seed=seed,
                    duration_s=duration_s,
                    script_sha256=script_sha,
                    file_size_bytes=int(st.st_size),
                    has_carriers_sidecar=("carriers" in sidecars),
                    sidecars=sidecars,
                )
            )
        records.sort(key=lambda r: (r.created_at, r.run_id), reverse=True)
        return tuple(records)

    def _build_record(self, scenario_id: str, *, include_code: bool = False) -> LiveScenarioRecord:
        sdir = self.scenario_dir(scenario_id)
        spath = resolve_entry_script(sdir)
        if spath is None or not spath.is_file():
            raise FileNotFoundError(f"live scenario not found: {scenario_id!r} ({sdir})")
        code = spath.read_text(encoding="utf-8")
        val = validate_scenario_code(code)
        meta = dict(val.meta) if val.meta.get("title") else dict(DEFAULT_SCENARIO_META)
        if not meta.get("title"):
            meta["title"] = scenario_id
        runs = self._scan_child_runs(scenario_id)
        proj_files = tuple(_list_project_files_in_dir(sdir, spath.name))
        sha = _sha256_text(code)
        common = dict(
            id=scenario_id,
            title=str(meta["title"]),
            description=str(meta.get("description", "")),
            tags=tuple(str(t) for t in meta.get("tags", ())),
            origin_lat=float(meta.get("origin_lat", 37.6)),
            origin_lon=float(meta.get("origin_lon", -122.4)),
            local_solar_hour=float(meta.get("local_solar_hour", 14.2)),
            weather=str(meta.get("weather", "few")),
            sea_state=int(meta.get("sea_state", 3)),
            default_view=str(meta.get("default_view", "realistic")),
            duration_s=float(meta.get("duration_s", 240.0)),
            script_path=spath.resolve(),
            script_sha256=sha,
            derived_runs=runs,
            meta=meta,
            entry_file=spath.name,
            files=proj_files,
        )
        if include_code:
            return LiveScenarioDetail(**common, python_code=code)
        return LiveScenarioRecord(**common)

    def list_scenarios(self) -> list[LiveScenarioRecord]:
        """List every valid `scenarios/<id>/` project (`main.py` or `scenario.py`) and its strictly nested child runs."""
        if not self.root.is_dir():
            return []
        out: list[LiveScenarioRecord] = []
        for entry in sorted(self.root.iterdir(), key=lambda p: p.name):
            if not entry.is_dir():
                continue
            sid = entry.name
            if not SCENARIO_ID_RE.match(sid):
                continue
            if resolve_entry_script(entry) is None:
                # Strictly ignore directories without an entry script (never expose orphan runs!)
                continue
            try:
                out.append(self._build_record(sid, include_code=False))
            except Exception:
                continue
        return out

    def get_scenario(self, scenario_id: str) -> LiveScenarioDetail:
        sid = self.validate_scenario_id(scenario_id)
        rec = self._build_record(sid, include_code=True)
        assert isinstance(rec, LiveScenarioDetail)
        return rec

    def create_scenario(
        self,
        scenario_id: str,
        code: str | None = None,
        *,
        title: str | None = None,
        description: str = "",
        files: Mapping[str, str] | None = None,
        overwrite: bool = False,
        entry_file: str = "main.py",
    ) -> LiveScenarioDetail:
        sid = self.validate_scenario_id(scenario_id)
        if entry_file not in ENTRY_SCRIPT_CANDIDATES:
            raise ValueError(f"entry_file must be one of {ENTRY_SCRIPT_CANDIDATES}, got {entry_file!r}")

        sdir = self.scenario_dir(sid)
        existing_entry = resolve_entry_script(sdir)
        if existing_entry is not None and not overwrite:
            raise FileExistsError(f"live scenario already exists: {sid!r}")

        validated_extras: list[tuple[str, Path, str]] = []
        entry_from_files: str | None = None
        chosen_entry = entry_file

        if files is not None:
            if not isinstance(files, Mapping):
                raise ValueError("files must be a mapping of relative path -> file content")
            for raw_rel, raw_content in files.items():
                norm_rel, target = _validate_project_rel_path(sdir, raw_rel)
                if not isinstance(raw_content, str):
                    raise ValueError(f"content for {norm_rel!r} must be a string")
                if "\x00" in raw_content:
                    raise ValueError(f"content for {norm_rel!r} must not contain NUL bytes")
                if len(raw_content.encode("utf-8")) > MAX_PROJECT_FILE_BYTES:
                    raise ValueError(f"content for {norm_rel!r} exceeds maximum allowed size (2 MiB)")
                if norm_rel == entry_file:
                    entry_from_files = raw_content
                    continue
                if norm_rel in ENTRY_SCRIPT_CANDIDATES and code is None and entry_from_files is None:
                    chosen_entry = norm_rel
                    entry_from_files = raw_content
                    continue
                if norm_rel.lower().endswith(".py"):
                    try:
                        ast.parse(raw_content, filename=norm_rel)
                    except SyntaxError as exc:
                        loc = f"line {exc.lineno}, col {exc.offset}" if exc.lineno else "unknown location"
                        raise ValueError(f"Python syntax error in {norm_rel} at {loc}: {exc.msg}") from exc
                validated_extras.append((norm_rel, target, raw_content))

        eff_code = code if code is not None else entry_from_files
        if eff_code is None:
            eff_code = make_blank_scenario_code(sid, title=title, description=description)

        val = validate_scenario_code(eff_code)
        if not val.valid:
            raise ValueError(f"invalid {chosen_entry}: " + "; ".join(val.errors))

        sdir.mkdir(parents=True, exist_ok=True)
        (sdir / "runs").mkdir(parents=True, exist_ok=True)
        spath = sdir / chosen_entry
        _atomic_write_text(spath, eff_code)
        if overwrite and existing_entry is not None and existing_entry.name != chosen_entry and existing_entry.is_file():
            try:
                existing_entry.unlink()
            except OSError:
                pass
        for _norm_rel, target, content in validated_extras:
            _atomic_write_text(target, content)
        return self.get_scenario(sid)

    def update_scenario(self, scenario_id: str, code: str) -> LiveScenarioDetail:
        sid = self.validate_scenario_id(scenario_id)
        spath = resolve_entry_script(self.scenario_dir(sid))
        if spath is None or not spath.is_file():
            raise FileNotFoundError(f"live scenario not found: {sid!r}")
        val = validate_scenario_code(code)
        if not val.valid:
            raise ValueError(f"invalid {spath.name}: " + "; ".join(val.errors))
        _atomic_write_text(spath, code)
        return self.get_scenario(sid)

    def clone_scenario(self, source_id: str, new_id: str, *, new_title: str | None = None) -> LiveScenarioDetail:
        src = self.get_scenario(source_id)
        code = src.python_code
        if new_title:
            escaped = json.dumps(new_title, ensure_ascii=False)
            code = re.sub(
                r'(["\']title["\']\s*:\s*)(["\']).*?\2',
                rf"\g<1>{escaped}",
                code,
                count=1,
            )
        extra_files: dict[str, str] = {}
        for rel in src.files:
            if rel == src.entry_file:
                continue
            extra_files[rel] = self.read_project_file(source_id, rel)
        return self.create_scenario(
            new_id,
            code,
            files=extra_files or None,
            overwrite=False,
            entry_file=src.entry_file,
        )

    def list_project_files(self, scenario_id: str) -> list[str]:
        """List sorted relative POSIX file paths inside `scenarios/<id>/`, excluding `runs/` and dotfiles."""
        sid = self.validate_scenario_id(scenario_id)
        sdir = self.scenario_dir(sid)
        entry = resolve_entry_script(sdir)
        if entry is None:
            raise FileNotFoundError(f"live scenario not found: {sid!r}")
        return _list_project_files_in_dir(sdir, entry.name)

    def read_project_file(self, scenario_id: str, rel_path: str) -> str:
        """Read UTF-8 content of a file inside `scenarios/<id>/` (rejects traversal, `.codex`, and `runs/`)."""
        sid = self.validate_scenario_id(scenario_id)
        sdir = self.scenario_dir(sid)
        if resolve_entry_script(sdir) is None:
            raise FileNotFoundError(f"live scenario not found: {sid!r}")
        norm_rel, target = _validate_project_rel_path(sdir, rel_path)
        if not target.is_file():
            raise FileNotFoundError(f"project file {norm_rel!r} not found in scenario {sid!r}")
        return target.read_text(encoding="utf-8")

    def write_project_file(self, scenario_id: str, rel_path: str, content: str) -> dict[str, Any]:
        """Create or update a file inside `scenarios/<id>/` with path, AST syntax, and `SCENARIO_META` guards."""
        sid = self.validate_scenario_id(scenario_id)
        sdir = self.scenario_dir(sid)
        entry = resolve_entry_script(sdir)
        if entry is None:
            raise FileNotFoundError(f"live scenario not found: {sid!r}")
        norm_rel, target = _validate_project_rel_path(sdir, rel_path)
        if not isinstance(content, str):
            raise ValueError("file content must be a string")
        if "\x00" in content:
            raise ValueError("file content must not contain NUL bytes")
        encoded = content.encode("utf-8")
        if len(encoded) > MAX_PROJECT_FILE_BYTES:
            raise ValueError("file content exceeds maximum allowed size (2 MiB)")

        is_entry = (norm_rel == entry.name)
        if norm_rel.lower().endswith(".py"):
            if is_entry:
                val = validate_scenario_code(content)
                if not val.valid:
                    raise ValueError(f"invalid {norm_rel}: " + "; ".join(val.errors))
            else:
                try:
                    ast.parse(content, filename=norm_rel)
                except SyntaxError as exc:
                    loc = f"line {exc.lineno}, col {exc.offset}" if exc.lineno else "unknown location"
                    raise ValueError(f"Python syntax error in {norm_rel} at {loc}: {exc.msg}") from exc

        _atomic_write_text(target, content)
        return {
            "scenario_id": sid,
            "path": norm_rel,
            "file_path": str(target.resolve()),
            "is_entry": is_entry,
            "sha256": _sha256_text(content),
            "size_bytes": len(encoded),
            "files": self.list_project_files(sid),
        }

    def delete_project_file(self, scenario_id: str, rel_path: str) -> bool:
        """Delete a non-entry file inside `scenarios/<id>/` (refuses deleting entry script or `runs/`)."""
        sid = self.validate_scenario_id(scenario_id)
        sdir = self.scenario_dir(sid)
        entry = resolve_entry_script(sdir)
        if entry is None:
            raise FileNotFoundError(f"live scenario not found: {sid!r}")
        norm_rel, target = _validate_project_rel_path(sdir, rel_path)
        if norm_rel == entry.name:
            raise ValueError(f"refusing to delete scenario entry script: {norm_rel!r}")
        if not target.is_file():
            return False
        target.unlink()
        # Clean up empty parent directories strictly inside sdir
        proj_resolved = sdir.resolve()
        parent = target.parent
        while parent != proj_resolved and parent.is_dir():
            try:
                parent.rmdir()
            except OSError:
                break
            parent = parent.parent
        return True

    def delete_scenario(self, scenario_id: str) -> bool:
        """Delete `scenarios/<id>/` including all derived child `runs/` so zero orphans remain."""
        sid = self.validate_scenario_id(scenario_id)
        sdir = self.scenario_dir(sid)
        if not sdir.is_dir():
            return False
        shutil.rmtree(sdir)
        return True

    def list_runs(self, scenario_id: str) -> list[ChildRunRecord]:
        sid = self.validate_scenario_id(scenario_id)
        if not self.script_path(sid).is_file():
            raise FileNotFoundError(f"parent live scenario missing for runs: {sid!r}")
        return list(self._scan_child_runs(sid))

    def get_run(self, scenario_id: str, run_id: str) -> ChildRunRecord:
        rid = self.validate_run_id(run_id)
        for rec in self.list_runs(scenario_id):
            if rec.run_id == rid:
                return rec
        raise FileNotFoundError(f"child run {rid!r} not found under scenario {scenario_id!r}")

    def delete_run(self, scenario_id: str, run_id: str) -> bool:
        sid = self.validate_scenario_id(scenario_id)
        rid = self.validate_run_id(run_id)
        if not self.script_path(sid).is_file():
            raise FileNotFoundError(f"parent live scenario missing: {sid!r}")
        rdir = self.runs_dir(sid)
        fsrec = rdir / f"{rid}.fsrec"
        removed = False
        targets = [fsrec] + [rdir / f"{rid}{sfx}" for sfx in _SIDECAR_SUFFIXES]
        for t in targets:
            if t.is_file():
                try:
                    t.unlink()
                    removed = True
                except OSError:
                    pass
        return removed

    def allocate_run_path(self, scenario_id: str, *, seed: int, run_id: str | None = None) -> Path:
        sid = self.validate_scenario_id(scenario_id)
        if not self.script_path(sid).is_file():
            raise FileNotFoundError(f"cannot allocate child run without parent scenario.py: {sid!r}")
        rdir = self.runs_dir(sid)
        rdir.mkdir(parents=True, exist_ok=True)
        if run_id is not None:
            rid = self.validate_run_id(run_id)
        else:
            stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
            rid = f"run_{stamp}_s{int(seed) & 0xFFFFFFFF}"
            cand = rdir / f"{rid}.fsrec"
            suffix = 1
            while cand.exists():
                rid = f"run_{stamp}_s{int(seed) & 0xFFFFFFFF}_{suffix}"
                cand = rdir / f"{rid}.fsrec"
                suffix += 1
        return (rdir / f"{rid}.fsrec").resolve()

    def validate_child_run_path(self, scenario_id: str, fsrec_path: str | Path) -> Path:
        """Verify that `fsrec_path` lives strictly inside `scenarios/<scenario_id>/runs/*.fsrec`."""
        sid = self.validate_scenario_id(scenario_id)
        if not self.script_path(sid).is_file():
            raise ValueError(f"orphan replay forbidden: parent scenario.py does not exist for {sid!r}")
        p = Path(fsrec_path).resolve()
        expected_dir = self.runs_dir(sid).resolve()
        if p.parent != expected_dir or p.suffix.lower() != ".fsrec":
            raise ValueError(
                f"orphan replay forbidden: recording path {p} must live strictly inside {expected_dir} as <run_id>.fsrec"
            )
        self.validate_run_id(p.stem)
        return p

    def find_orphan_runs(self) -> list[Path]:
        """Find any `.fsrec` file under `scenarios_root` lacking a valid parent `<id>/main.py` or `<id>/scenario.py`."""
        if not self.root.is_dir():
            return []
        orphans: list[Path] = []
        for fsrec in sorted(self.root.rglob("*.fsrec")):
            if not fsrec.is_file():
                continue
            try:
                rel = fsrec.resolve().relative_to(self.root.resolve())
            except ValueError:
                orphans.append(fsrec)
                continue
            parts = rel.parts
            # Valid layout is strictly: <scenario_id>/runs/<run_id>.fsrec
            valid_parent = (
                len(parts) == 3
                and parts[1] == "runs"
                and SCENARIO_ID_RE.match(parts[0]) is not None
                and resolve_entry_script(self.root / parts[0]) is not None
            )
            if not valid_parent:
                orphans.append(fsrec.resolve())
        return orphans

    def purge_orphan_runs(self) -> list[Path]:
        """Delete orphan `.fsrec` files and their companion sidecars under `scenarios_root`."""
        purged: list[Path] = []
        for fsrec in self.find_orphan_runs():
            stem = fsrec.stem
            parent = fsrec.parent
            for cand in [fsrec] + [parent / f"{stem}{sfx}" for sfx in _SIDECAR_SUFFIXES]:
                if cand.is_file():
                    try:
                        cand.unlink()
                    except OSError:
                        pass
            purged.append(fsrec)
        return purged

    def resolve_scenario_script(self, id_or_path: str | Path) -> tuple[str, Path]:
        """Resolve either a `scenario_id`, a project directory, or a path to `main.py` / `scenario.py`."""
        raw = Path(id_or_path)
        if raw.is_file() and raw.name in ENTRY_SCRIPT_CANDIDATES:
            sid = raw.resolve().parent.name
            self.validate_scenario_id(sid)
            return sid, raw.resolve()
        if raw.is_dir():
            entry = resolve_entry_script(raw)
            if entry is not None:
                sid = raw.resolve().name
                self.validate_scenario_id(sid)
                return sid, entry
        sid = self.validate_scenario_id(str(id_or_path))
        spath = resolve_entry_script(self.scenario_dir(sid))
        if spath is None or not spath.is_file():
            raise FileNotFoundError(
                f"live scenario not found: {id_or_path!r} (looked in {self.scenario_dir(sid)})"
            )
        return sid, spath.resolve()


def _path_is_under(candidate: Path, root: Path) -> bool:
    try:
        candidate.resolve().relative_to(root.resolve())
        return True
    except (OSError, ValueError):
        return False


def _purge_project_modules(project_dir: Path) -> None:
    """Evict cached modules imported from `project_dir` or prior scenario projects so reloads stay fresh."""
    roots_to_clean = set(_LOADED_PROJECT_ROOTS)
    roots_to_clean.add(project_dir.resolve())

    stale_names: list[str] = []
    for name, mod in list(sys.modules.items()):
        if mod is None:
            continue
        mod_file = getattr(mod, "__file__", None)
        if mod_file:
            p = Path(str(mod_file))
            if any(_path_is_under(p, r) for r in roots_to_clean):
                stale_names.append(name)
                continue
        mod_path = getattr(mod, "__path__", None)
        if mod_path is not None:
            try:
                for entry in list(mod_path):
                    if any(_path_is_under(Path(str(entry)), r) for r in roots_to_clean):
                        stale_names.append(name)
                        break
            except TypeError:
                pass
    for name in stale_names:
        sys.modules.pop(name, None)

    for old_root in list(_LOADED_PROJECT_ROOTS):
        old_str = str(old_root)
        while old_str in sys.path:
            sys.path.remove(old_str)


def _load_scenario_module(scenario_id: str, script_path: Path) -> Any:
    resolved_script = script_path.resolve()
    project_dir = resolved_script.parent
    code = resolved_script.read_text(encoding="utf-8")
    val = validate_scenario_code(code)
    if not val.valid:
        raise ValueError(f"invalid scenario script {resolved_script}: " + "; ".join(val.errors))

    _purge_project_modules(project_dir)
    proj_str = str(project_dir)
    while proj_str in sys.path:
        sys.path.remove(proj_str)
    sys.path.insert(0, proj_str)
    _LOADED_PROJECT_ROOTS.add(project_dir)
    importlib.invalidate_caches()

    mod_name = f"_fsim_live_scenario_{scenario_id}_{abs(hash(str(resolved_script))) & 0xFFFFFF:x}"
    sys.modules.pop(mod_name, None)
    spec = importlib.util.spec_from_file_location(mod_name, str(resolved_script))
    if spec is None or spec.loader is None:
        raise ImportError(f"unable to load scenario module from {resolved_script}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = module
    try:
        spec.loader.exec_module(module)
    except Exception:
        sys.modules.pop(mod_name, None)
        raise
    return module


def _offset_geodetic_deg(lat_deg: float, lon_deg: float, bearing_deg: float, dist_m: float) -> tuple[float, float]:
    brg = math.radians(bearing_deg)
    dn = dist_m * math.cos(brg)
    de = dist_m * math.sin(brg)
    c_lat = max(math.cos(math.radians(lat_deg)), 1e-6)
    return (
        lat_deg + math.degrees(dn / _EARTH_MEAN_R),
        lon_deg + math.degrees(de / (_EARTH_MEAN_R * c_lat)),
    )


def _ne_offset_m(lat1_rad: float, lon1_rad: float, lat2_rad: float, lon2_rad: float) -> tuple[float, float]:
    dn = (lat2_rad - lat1_rad) * _EARTH_MEAN_R
    de = (lon2_rad - lon1_rad) * _EARTH_MEAN_R * max(math.cos(0.5 * (lat1_rad + lat2_rad)), 1e-6)
    return dn, de


def _ned_to_body(phi: float, theta: float, psi: float, vn: float, ve: float, vd: float) -> tuple[float, float, float]:
    cp, sp = math.cos(phi), math.sin(phi)
    ct, st = math.cos(theta), math.sin(theta)
    cy, sy = math.cos(psi), math.sin(psi)
    x1 = cy * vn + sy * ve
    y1 = -sy * vn + cy * ve
    bx = ct * x1 - st * vd
    bz1 = st * x1 + ct * vd
    by = cp * y1 + sp * bz1
    bz = -sp * y1 + cp * bz1
    return bx, by, bz


def _build_friendly_positions(agent: Any, own: Any, now_s: float, max_age_s: float = 6.0) -> list[tuple[float, float, float]]:
    """Build strictly legal friendly 3-D positions from ownship + datalink PPLI (`agent.peers()`)."""
    friendlies: list[tuple[float, float, float]] = [
        (float(own.latitude_rad), float(own.longitude_rad), float(own.altitude_msl_m))
    ]
    for peer in agent.peers():
        if not getattr(peer, "has_position", False):
            continue
        dt_p = max(0.0, min(max_age_s, now_s - float(peer.time_s)))
        p_lat = float(peer.latitude_rad)
        p_lon = float(peer.longitude_rad)
        c_lat = max(math.cos(p_lat), 1e-6)
        p_vn, p_ve, p_vd = float(peer.velocity_ned_ms[0]), float(peer.velocity_ned_ms[1]), float(peer.velocity_ned_ms[2])
        friendlies.append((
            p_lat + (p_vn * dt_p) / _EARTH_MEAN_R,
            p_lon + (p_ve * dt_p) / (_EARTH_MEAN_R * c_lat),
            float(peer.altitude_msl_m) - p_vd * dt_p,
        ))
    return friendlies


def _is_near_friendly(
    lat_rad: float,
    lon_rad: float,
    alt_m: float,
    friendlies: Sequence[tuple[float, float, float]],
    threshold_m: float,
) -> bool:
    for fla, flo, falt in friendlies:
        dn, de = _ne_offset_m(fla, flo, lat_rad, lon_rad)
        dz = alt_m - falt
        if math.sqrt(dn * dn + de * de + dz * dz) < threshold_m:
            return True
    return False


class LiveSimulation:
    """Real-time executable Python scenario runtime over native `fsim.World` + strict `fsim.Agent` handles.

    Passed as `sim` into `setup(sim)`, `on_step(sim, t, dt)`, and `on_command(sim, cmd)`.
    """

    def __init__(
        self,
        *,
        scenario_id: str,
        script_path: Path | None = None,
        meta: Mapping[str, Any] | None = None,
        seed: int | None = None,
        ipc_name: str | None = None,
        publish: bool = True,
        publish_interval_s: float = 1.0 / 60.0,
        record_path: str | Path | None = None,
        record_interval_s: float = 0.05,
        live_carriers_path: str | Path | None = None,
        weather_override: str | None = None,
        dt: float = 1.0 / 120.0,
        frame_skip: int = 2,
        terrain: bool = True,
        terrain_offline: bool = True,
        destruction_mode: str = "lightweight_debris",
        capacity: int = 128,
        workers: int = 0,
    ):
        self.scenario_id = str(scenario_id)
        self.script_path = Path(script_path).resolve() if script_path is not None else None
        self.meta: dict[str, Any] = dict(DEFAULT_SCENARIO_META)
        if meta:
            self.meta.update(meta)

        if seed is None or int(seed) < 0:
            self.seed = secrets.randbelow(0x7FFFFFFF) + 1
        else:
            self.seed = int(seed)
        self.rng = random.Random(self.seed)

        safe_id = re.sub(r"[^A-Za-z0-9_-]", "-", self.scenario_id)[:28]
        self.ipc_name = (ipc_name or f"live-{safe_id}-{os.getpid()}")[:48]
        self._publish = bool(publish)
        self._publish_interval_s = float(publish_interval_s)
        self._record_interval_s = float(record_interval_s)
        self._live_carriers_path = Path(live_carriers_path).resolve() if live_carriers_path else None
        self._weather_override = weather_override
        self._dt = float(dt)
        self._frame_skip = int(frame_skip)
        self._terrain = bool(terrain)
        self._terrain_offline = bool(terrain_offline)
        self._destruction_mode = str(destruction_mode)
        self._capacity = int(capacity)
        self._workers = int(workers)

        # Enforce strict child replay hierarchy: record_path MUST live inside scenarios/<id>/runs/*.fsrec
        self._record_path: Path | None = None
        if record_path is not None:
            rp = Path(record_path).resolve()
            if self.script_path is not None:
                expected_runs = (self.script_path.parent / "runs").resolve()
                if rp.parent != expected_runs or rp.suffix.lower() != ".fsrec":
                    raise ValueError(
                        f"orphan replay forbidden: --record-run ({rp}) must reside strictly inside {expected_runs}/*.fsrec"
                    )
                ScenarioStore.validate_run_id(rp.stem)
                expected_runs.mkdir(parents=True, exist_ok=True)
            else:
                rp.parent.mkdir(parents=True, exist_ok=True)
            self._record_path = rp

        self._script_sha256 = (
            _sha256_text(self.script_path.read_text(encoding="utf-8"))
            if (self.script_path is not None and self.script_path.is_file())
            else ""
        )

        # Internal native handles and scenario registries
        self._world: Any = None
        self._setup_world: Any = None
        self._referee: Any = None
        self._setup_vehicles: dict[str, Any] = {}
        self._agents: dict[str, Any] = {}
        self._agent_meta: dict[str, dict[str, Any]] = {}
        self._behavior_state: dict[str, dict[str, Any]] = {}
        self._carrier_ids: dict[str, int] = {}
        self._carrier_specs: dict[str, dict[str, Any]] = {}
        self._vehicle_ids: dict[str, int] = {}
        self._vehicle_slots: dict[str, int] = {}
        self._pending_catapults: list[dict[str, Any]] = []
        self._pending_c2_roles: list[dict[str, Any]] = []
        self._carrier_frames: list[dict[str, Any]] = []
        self._live_carrier_ring: deque[dict[str, Any]] = deque(maxlen=24)
        self._last_carrier_record_s: float = -1e9
        self._last_live_carrier_sample_s: float = -1e9
        self._last_live_carrier_write_s: float = -1e9
        self._focus_callsign: str | None = None
        self._env_cache: dict[str, float] = {
            "wind_direction_deg": 0.0,
            "wind_speed_ms": 0.0,
            "sea_state": float(self.meta.get("sea_state", 3)),
        }
        self._events: list[dict[str, Any]] = []
        self._on_step_hook: Callable[..., Any] | None = None
        self._on_command_hook: Callable[..., Any] | None = None
        self._started = False
        self._closed = False
        self._stop_requested = False
        self._stop_reason = ""
        self._created_at = _utc_now_iso()
        self._run_json_written: Path | None = None
        self._user_state: dict[str, Any] = {}

    def _active_world(self) -> Any:
        return self._world if self._world is not None else self._setup_world

    # ------------------------------------------------------------------
    # Public properties
    # ------------------------------------------------------------------
    @property
    def time(self) -> float:
        w = self._active_world()
        return 0.0 if w is None else float(w.time)

    @property
    def sim_time(self) -> float:
        return self.time

    @property
    def step_seconds(self) -> float:
        w = self._active_world()
        return self._dt * self._frame_skip if w is None else float(w.step_seconds)

    @property
    def published(self) -> bool:
        w = self._active_world()
        return False if w is None else bool(w.published)

    @property
    def recording(self) -> bool:
        w = self._active_world()
        return False if w is None else bool(w.recording)

    @property
    def record_path(self) -> Path | None:
        return self._record_path

    @property
    def run_json_path(self) -> Path | None:
        return self._run_json_written

    @property
    def agents(self) -> dict[str, Any]:
        return dict(self._agents)

    @property
    def referee(self) -> Any:
        if self._referee is None:
            raise RuntimeError("referee is available after setup(sim) completes")
        return self._referee

    @property
    def carriers(self) -> dict[str, int]:
        return dict(self._carrier_ids)

    @property
    def stop_requested(self) -> bool:
        return self._stop_requested

    @property
    def user_state(self) -> dict[str, Any]:
        """Scratchpad dictionary for scenario scripts to keep custom per-run state."""
        return self._user_state

    @property
    def events(self) -> list[dict[str, Any]]:
        return list(self._events)

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------
    @classmethod
    def from_script(
        cls,
        script_or_id: str | Path,
        *,
        scenarios_dir: str | Path | None = None,
        seed: int | None = None,
        ipc_name: str | None = None,
        publish: bool = True,
        publish_interval_s: float = 1.0 / 60.0,
        record_path: str | Path | None = None,
        record_interval_s: float = 0.05,
        live_carriers_path: str | Path | None = None,
        weather_override: str | None = None,
        dt: float = 1.0 / 120.0,
        frame_skip: int = 2,
        terrain: bool = True,
        terrain_offline: bool = True,
        destruction_mode: str = "lightweight_debris",
        auto_start: bool = True,
    ) -> LiveSimulation:
        store = ScenarioStore(scenarios_dir)
        scenario_id, script_path = store.resolve_scenario_script(script_or_id)
        meta = parse_scenario_meta(script_path)
        module = _load_scenario_module(scenario_id, script_path)
        sim = cls(
            scenario_id=scenario_id,
            script_path=script_path,
            meta=meta,
            seed=seed,
            ipc_name=ipc_name,
            publish=publish,
            publish_interval_s=publish_interval_s,
            record_path=record_path,
            record_interval_s=record_interval_s,
            live_carriers_path=live_carriers_path,
            weather_override=weather_override,
            dt=dt,
            frame_skip=frame_skip,
            terrain=terrain,
            terrain_offline=terrain_offline,
            destruction_mode=destruction_mode,
        )
        sim._setup_hook = getattr(module, "setup")
        sim._on_step_hook = getattr(module, "on_step", None)
        sim._on_command_hook = getattr(module, "on_command", None)
        if auto_start:
            sim.start()
        return sim

    def start(self, setup_fn: Callable[[LiveSimulation], Any] | None = None) -> None:
        """Create the native `World`, execute `setup(sim)`, seal the World, and publish frame 0."""
        if self._started:
            return
        from .world import World

        world_kwargs: dict[str, Any] = {
            "name": self.ipc_name,
            "dt": self._dt,
            "frame_skip": self._frame_skip,
            "seed": self.seed,
            "capacity": self._capacity,
            "publish": self._publish,
            "publish_interval_s": self._publish_interval_s,
            "terrain": self._terrain,
            "terrain_offline": self._terrain_offline,
            "destruction_mode": self._destruction_mode,
        }
        if self._workers > 0:
            world_kwargs["workers"] = self._workers
        if self._record_path is not None:
            world_kwargs["record_path"] = str(self._record_path)
            world_kwargs["record_interval_s"] = self._record_interval_s

        world = World(**world_kwargs)
        self._setup_world = world

        try:
            # Apply baseline weather from SCENARIO_META (and optional CLI override)
            preset = self._weather_override or str(self.meta.get("weather", "few"))
            if preset in _WEATHER_TABLE:
                world.set_environment(**_WEATHER_TABLE[preset])

            hook = setup_fn if setup_fn is not None else getattr(self, "_setup_hook", None)
            if hook is not None:
                hook(self)

            # Create strictly permission-scoped Agent handle per aircraft before sealing
            for cs, veh in self._setup_vehicles.items():
                self._agents[cs] = world.create_agent(veh, cs)

            # Apply C2 roles via modeled DMS
            from .world import (
                ROLE_ADMIN, ROLE_AVC, ROLE_LRE, ROLE_OBSERVER, ROLE_QB,
                STRIKE_AUTO_APPROVE, STRIKE_AUTO_REJECT, STRIKE_REQUIRES_APPROVAL,
            )
            role_map = {"ADMIN": ROLE_ADMIN, "QB": ROLE_QB, "AVC": ROLE_AVC, "LRE": ROLE_LRE, "OBSERVER": ROLE_OBSERVER}
            policy_map = {
                "auto_approve": STRIKE_AUTO_APPROVE,
                "auto_reject": STRIKE_AUTO_REJECT,
                "requires_approval": STRIKE_REQUIRES_APPROVAL,
            }
            for c2 in self._pending_c2_roles:
                cs = c2["callsign"]
                role_id = role_map.get(str(c2["role"]).upper(), ROLE_QB)
                policy_id = policy_map.get(str(c2["strike_policy"]).lower(), STRIKE_AUTO_APPROVE)
                c2_agent = self._agents.get(cs)
                sub_systems: list[int] = []
                for sub in c2["subordinates"]:
                    sub_veh = self._setup_vehicles.get(sub)
                    if sub_veh is not None:
                        world.set_strike_policy(sub_veh, policy_id)
                    sub_ag = self._agents.get(sub)
                    if sub_ag is not None and sub_ag.system > 0:
                        sub_systems.append(sub_ag.system)
                if c2_agent is not None and c2_agent.system > 0:
                    try:
                        c2_agent.declare_role(role_id, cs, sub_systems)
                    except Exception:
                        pass

            # Seal the World: from here onward aircraft control flows exclusively via Agent handles!
            self._world = world.seal()
            self._setup_world = None
            self._referee = self._world.referee()
            self._setup_vehicles.clear()
            self._started = True
        except Exception:
            self.close()
            raise

        # Initialize all aircraft behaviors strictly through their Agent handles
        for cs, agent in self._agents.items():
            self._init_behavior(cs, agent)

        if self._focus_callsign and self._focus_callsign in self._vehicle_ids and self._world.published:
            try:
                self._world.focus_viewer(self._vehicle_ids[self._focus_callsign])
            except Exception:
                pass

        if self._world.published:
            try:
                self._world.publish_now()
            except Exception:
                pass
        self._record_carrier_snapshot(force=True)
        self.log(f"started live scenario '{self.scenario_id}' (seed={self.seed}, ipc='{self.ipc_name}')")

    # ------------------------------------------------------------------
    # Authoring & Runtime API exposed to scenario.py (`sim`)
    # ------------------------------------------------------------------
    def log(self, message: str) -> None:
        self._events.append({"t": round(self.time, 3), "msg": str(message)})
        if len(self._events) > 128:
            self._events = self._events[-128:]

    def stop(self, reason: str = "completed") -> None:
        self._stop_requested = True
        self._stop_reason = str(reason)

    def set_environment(
        self,
        weather: str | None = None,
        sea_state: int | None = None,
        **changes: float,
    ) -> None:
        """Configure or dynamically update atmospheric weather, wind, gusts, turbulence, or precipitation."""
        w = self._active_world()
        if w is None:
            raise RuntimeError("world is not open")
        payload: dict[str, float] = {}
        eff_weather = self._weather_override if (not self._started and self._weather_override) else weather
        if eff_weather and eff_weather in _WEATHER_TABLE:
            payload.update(_WEATHER_TABLE[eff_weather])
        for k, v in changes.items():
            if v is not None:
                if k == "wind_from_deg":
                    payload["wind_direction_deg"] = float(v) % 360.0
                elif k == "local_solar_hour":
                    self._env_cache["local_solar_hour"] = float(v)
                else:
                    payload[k] = float(v)
        if payload:
            w.set_environment(**payload)
            self._env_cache.update(payload)
        if sea_state is not None:
            self._env_cache["sea_state"] = float(int(sea_state))
        if self._started and w.published:
            try:
                w.publish_now()
            except Exception:
                pass

    def set_wind(self, direction_deg: float, speed_ms: float, gust_ms: float = 0.0, turbulence: float = 0.0) -> None:
        self.set_environment(
            wind_direction_deg=float(direction_deg) % 360.0,
            wind_speed_ms=max(0.0, float(speed_ms)),
            wind_gust_ms=max(0.0, float(gust_ms)),
            turbulence=max(0.0, float(turbulence)),
        )

    def add_carrier(
        self,
        name: str = "CVN-78",
        lat: float | None = None,
        lon: float | None = None,
        heading_deg: float = 0.0,
        speed_ms: float = 12.0,
        sea_state: int | None = None,
        *,
        preset: str | None = None,
        carrier_id: str | None = None,
        latitude_deg: float | None = None,
        longitude_deg: float | None = None,
        wave_direction_deg: float | None = None,
        seed: int | None = None,
        side: str = "blue",
    ) -> str:
        """Spawn a dynamic 6-DOF sea-surface aircraft carrier (`CV-16`/`CV-17`/`CV-18`/`CVN-68`/`CVN-76`/`CVN-78`)."""
        w = self._setup_world if self._setup_world is not None else self._world
        if w is None:
            raise RuntimeError("world is not open")
        eff_name = str(preset or name)
        eff_lat = float(latitude_deg if latitude_deg is not None else (lat if lat is not None else self.meta.get("origin_lat", 0.0)))
        eff_lon = float(longitude_deg if longitude_deg is not None else (lon if lon is not None else self.meta.get("origin_lon", 0.0)))
        key = str(carrier_id or eff_name.split()[0].lower())
        ss = int(self._env_cache.get("sea_state", self.meta.get("sea_state", 3))) if sea_state is None else int(sea_state)
        c_seed = int(seed) if seed is not None else ((self.seed * 2654435761 + len(self._carrier_ids) * 97) & 0xFFFFFFFF)
        cid = w.add_carrier(
            name=eff_name,
            latitude_deg=eff_lat,
            longitude_deg=eff_lon,
            heading_deg=float(heading_deg),
            speed_ms=float(speed_ms),
            sea_state=ss,
            wave_direction_deg=wave_direction_deg,
            seed=c_seed,
        )
        self._carrier_ids[key] = cid
        self._carrier_specs[key] = {
            "id": key,
            "native_id": cid,
            "name": eff_name,
            "side": str(side),
            "latitude_deg": eff_lat,
            "longitude_deg": eff_lon,
            "heading_deg": float(heading_deg),
            "speed_ms": float(speed_ms),
            "sea_state": ss,
        }
        return key

    def carrier_state(self, carrier_key_or_id: str | int) -> Any:
        w = self._active_world()
        if w is None:
            return None
        cid = self._carrier_ids.get(str(carrier_key_or_id), carrier_key_or_id) if isinstance(carrier_key_or_id, str) else int(carrier_key_or_id)
        return w.carrier_state(int(cid))

    def add_aircraft(
        self,
        callsign: str,
        type: str | None = None,
        side: str = "blue",
        lat: float | None = None,
        lon: float | None = None,
        alt_m: float | None = None,
        heading_deg: float = 0.0,
        airspeed_ms: float | None = None,
        *,
        aircraft_type: str | None = None,
        latitude_deg: float | None = None,
        longitude_deg: float | None = None,
        altitude_msl_m: float | None = None,
        speed_ms: float | None = None,
        pitch_deg: float = 0.0,
        roll_deg: float = 0.0,
        on_ground: bool = False,
        loadout: str | None = "",
        stores: Mapping[int, str] | None = None,
        fuel_fraction: float = 0.75,
        carrier: str | None = None,
        deck_phase: str | None = None,
        catapult_index: int = 0,
        stobar_spot: int = 0,
        fire_delay_s: float = 6.5,
        target_end_airspeed_ms: float = 76.0,
        range_aft_m: float = 1560.0,
        glideslope_deg: float = 3.5,
        hook_down: bool = True,
        behavior: str | None = None,
        behavior_params: Mapping[str, Any] | None = None,
    ) -> str:
        """Spawn a 6-DOF JSBSim aircraft during `setup(sim)` with optional carrier deck/approach alignment."""
        if self._setup_world is None:
            raise RuntimeError("add_aircraft() must be called during setup(sim)")
        from . import arena as _arena
        from .world import STRIKE_AUTO_APPROVE

        world = self._setup_world
        cs = str(callsign)
        raw_type = aircraft_type if aircraft_type is not None else (type if type is not None else "jsbsim:f16c")
        ac_type = str(raw_type)
        if ":" not in ac_type:
            ac_type = f"jsbsim:{ac_type}"
        loadout = "" if loadout is None else str(loadout)

        bparams = dict(behavior_params or {})
        beh = str(behavior) if behavior is not None else ("carrier_case1" if (carrier and deck_phase) else "none")
        lat_in = latitude_deg if latitude_deg is not None else lat
        lon_in = longitude_deg if longitude_deg is not None else lon
        alt_in = altitude_msl_m if altitude_msl_m is not None else alt_m
        spd_in = airspeed_ms if airspeed_ms is not None else (speed_ms if speed_ms is not None else 0.0)
        lat_deg = float(self.meta.get("origin_lat", 37.6)) if lat_in is None else float(lat_in)
        lon_deg = float(self.meta.get("origin_lon", -122.4)) if lon_in is None else float(lon_in)
        alt_m = 3000.0 if alt_in is None else float(alt_in)
        hdg_deg = float(heading_deg)
        spd_ms = float(spd_in)
        gnd = bool(on_ground)

        cid_for_ac = 0
        c_geom: dict[str, Any] | None = None
        phase = str(deck_phase or bparams.get("phase", "")).lower()
        c_key = str(carrier or bparams.get("carrier_id", ""))
        if c_key:
            cid_for_ac = self._carrier_ids.get(c_key, next(iter(self._carrier_ids.values()), 0))
        elif beh == "carrier_case1" and self._carrier_ids:
            cid_for_ac = next(iter(self._carrier_ids.values()), 0)

        if cid_for_ac and phase in ("catapult", "stobar", "approach"):
            cst = world.carrier_state(cid_for_ac)
            if cst is not None:
                c_geom = _arena._resolve_carrier_class_geom(cst.name)
                if phase in ("catapult", "stobar"):
                    is_stobar = (phase == "stobar") or bool(c_geom["is_stobar"])
                    if is_stobar and c_geom["stobar_spots"]:
                        spots = c_geom["stobar_spots"]
                        cx, cy, c_hdg_off = spots[int(stobar_spot) % len(spots)]
                    else:
                        tracks = c_geom["catapult_tracks"]
                        cx, cy, c_hdg_off = tracks[int(catapult_index) % max(1, len(tracks))]
                    deck_h = _arena._carrier_deck_height_local_m(c_geom, cx)
                    lat_deg, lon_deg, deck_alt = _arena._ship_local_to_geodetic(cst, (cx, cy, -deck_h))
                    gear_off = 2.2 if _arena._aircraft_id_from_type(ac_type) == "su27s" else 2.1
                    alt_m = deck_alt + gear_off
                    hdg_deg = (math.degrees(cst.steady_heading_rad) + c_hdg_off) % 360.0
                    spd_ms = 0.0
                    gnd = True
                elif phase == "approach":
                    init_tas = float(bparams.get("target_speed_ms", spd_ms or 73.5))
                    r_aft = float(bparams.get("range_aft_m", range_aft_m))
                    gs = float(bparams.get("glideslope_deg", glideslope_deg))
                    aim_along = _arena._carrier_target_wire_along_m(c_geom)
                    sx, sy = _arena._angled_to_ship_xy(
                        aim_along - r_aft,
                        0.0,
                        cst.angled_deck_deg,
                        c_geom["ramp_start_x"],
                        c_geom["ramp_start_y"],
                    )
                    start_h = 3.10 + r_aft * math.tan(math.radians(gs))
                    lat_deg, lon_deg, alt_m = _arena._ship_local_to_geodetic(
                        cst, (sx, sy, -(cst.deck_height_msl_m + start_h))
                    )
                    w_dir = math.radians(self._env_cache.get("wind_direction_deg", 0.0))
                    w_spd = self._env_cache.get("wind_speed_ms", 0.0)
                    wind_to_n = -w_spd * math.cos(w_dir)
                    wind_to_e = -w_spd * math.sin(w_dir)
                    final_course = (cst.yaw_rad + math.radians(cst.angled_deck_deg)) % (2.0 * math.pi)
                    u_n, u_e = math.cos(final_course), math.sin(final_course)
                    smw_n = cst.velocity_ned_ms[0] - wind_to_n
                    smw_e = cst.velocity_ned_ms[1] - wind_to_e
                    rel_mag = init_tas - (smw_n * u_n + smw_e * u_e)
                    hdg_deg = math.degrees(math.atan2(smw_e + rel_mag * u_e, smw_n + rel_mag * u_n)) % 360.0
                    spd_ms = init_tas
                    gnd = False
                    if abs(float(pitch_deg)) < 1e-6:
                        pitch_deg = 7.5

            bparams.setdefault("carrier_id", c_key)
            bparams.setdefault("phase", phase)
            bparams.setdefault("catapult_index", int(catapult_index))
            bparams.setdefault("stobar_spot", int(stobar_spot))
            bparams.setdefault("fire_delay_s", float(fire_delay_s))
            bparams.setdefault("target_end_airspeed_ms", float(target_end_airspeed_ms))
            bparams.setdefault("range_aft_m", float(range_aft_m))
            bparams.setdefault("glideslope_deg", float(glideslope_deg))
            bparams.setdefault("hook_down", bool(hook_down))
            bparams.setdefault("target_speed_ms", float(spd_ms or 73.5))

        v = world.create_vehicle(
            name=cs,
            type=ac_type,
            latitude_deg=lat_deg,
            longitude_deg=lon_deg,
            altitude_msl_m=alt_m,
            heading_deg=hdg_deg,
            pitch_deg=float(pitch_deg),
            roll_deg=float(roll_deg),
            airspeed_ms=spd_ms,
            on_ground=gnd,
            fuel_fraction=float(fuel_fraction),
        )
        if loadout:
            try:
                v.load_loadout(str(loadout))
            except Exception:
                pass
        if stores:
            for st_idx, st_card in stores.items():
                try:
                    v.load_store(int(st_idx), str(st_card))
                except Exception:
                    pass
        world.set_strike_policy(v, STRIKE_AUTO_APPROVE)

        has_carrier_deck = False
        if cid_for_ac and phase in ("catapult", "stobar"):
            has_carrier_deck = world.carrier_deck_telemetry(v) is not None
            is_stobar = (phase == "stobar") or bool(c_geom and c_geom["is_stobar"])
            idx_lim = 3 if is_stobar else max(1, len(c_geom["catapult_tracks"]) if c_geom else 4)
            cat_idx = (int(stobar_spot) if is_stobar else int(catapult_index)) % idx_lim
            end_spd = 0.0 if is_stobar else float(target_end_airspeed_ms)
            if has_carrier_deck and world.arm_carrier_catapult(v, cat_idx, end_spd):
                self._pending_catapults.append(
                    {
                        "callsign": cs,
                        "vehicle_id": int(v.id),
                        "fire_delay_s": float(fire_delay_s),
                        "fired": False,
                    }
                )
        elif cid_for_ac and phase == "approach" and hook_down:
            has_carrier_deck = world.carrier_deck_telemetry(v) is not None
            if has_carrier_deck:
                world.set_carrier_hook(v, deploy=True, immediate=True)

        slot_idx = len(self._vehicle_slots)
        self._setup_vehicles[cs] = v
        self._vehicle_ids[cs] = int(v.id)
        self._vehicle_slots[cs] = slot_idx
        self._agent_meta[cs] = {
            "side": str(side),
            "type": ac_type,
            "behavior": beh,
            "behavior_params": bparams,
            "carrier_native_id": cid_for_ac,
            "has_carrier_deck": has_carrier_deck,
            "initial_latitude_deg": lat_deg,
            "initial_longitude_deg": lon_deg,
            "initial_heading_deg": hdg_deg,
            "initial_altitude_m": alt_m,
            "initial_speed_ms": spd_ms,
            "initial_on_ground": gnd,
        }
        return cs

    def add_datalink(
        self,
        name: str,
        members: Sequence[str],
        *,
        range_m: float = 300000.0,
        position_period_s: float = 1.0,
        status_period_s: float = 2.0,
        tracks_period_s: float = 1.0,
    ) -> int:
        """Create a modeled RF datalink net and enroll member aircraft during `setup(sim)`."""
        if self._setup_world is None:
            raise RuntimeError("add_datalink() must be called during setup(sim)")
        net_id = self._setup_world.create_net(str(name), range_m=float(range_m))
        for member in members:
            veh = self._setup_vehicles.get(str(member))
            if veh is not None:
                self._setup_world.join_net(veh, net_id)
                self._setup_world.set_dissemination(
                    veh,
                    position_period_s=float(position_period_s),
                    status_period_s=float(status_period_s),
                    tracks_period_s=float(tracks_period_s),
                )
        return int(net_id)

    def assign_c2_role(
        self,
        callsign: str,
        role: str = "QB",
        *,
        subordinates: Sequence[str] = (),
        strike_policy: str = "auto_approve",
    ) -> None:
        self._pending_c2_roles.append(
            {
                "callsign": str(callsign),
                "role": str(role),
                "subordinates": [str(s) for s in subordinates],
                "strike_policy": str(strike_policy),
            }
        )

    def bind_c2_role(
        self,
        callsign: str,
        role: str = "QB",
        *,
        subordinates: Sequence[str] = (),
        strike_policy: str = "auto_approve",
    ) -> None:
        """Alias of `assign_c2_role` matching MCP `get_python_api_guide`."""
        self.assign_c2_role(callsign, role, subordinates=subordinates, strike_policy=strike_policy)

    def submit_behavior(self, callsign: str, behavior: str, **params: Any) -> None:
        """Assign or live-update an aircraft's autonomous behavior (setup or runtime)."""
        cs = str(callsign)
        if cs not in self._agent_meta:
            raise KeyError(f"unknown aircraft callsign: {cs!r}")
        meta = self._agent_meta[cs]
        meta["behavior"] = str(behavior)
        merged = dict(meta.get("behavior_params", {}))
        merged.update(params)
        meta["behavior_params"] = merged
        c_ref = params.get("carrier_id") or params.get("carrier")
        if c_ref is not None:
            c_key = str(c_ref).split()[0].lower()
            if str(c_ref) in self._carrier_ids:
                meta["carrier_native_id"] = self._carrier_ids[str(c_ref)]
            elif c_key in self._carrier_ids:
                meta["carrier_native_id"] = self._carrier_ids[c_key]
        if self._started and cs in self._agents:
            self._init_behavior(cs, self._agents[cs])

    def focus_camera(self, callsign: str) -> None:
        cs = str(callsign)
        self._focus_callsign = cs
        if self._started and self._world is not None and self._world.published and cs in self._vehicle_ids:
            try:
                self._world.focus_viewer(self._vehicle_ids[cs])
            except Exception:
                pass

    def agent(self, callsign: str) -> Any:
        return self._agents[str(callsign)]

    def state(self, callsign: str) -> Any:
        """Legal own-platform navigation/air-data report (`Agent.ownship()`)."""
        return self._agents[str(callsign)].ownship()

    def referee_state(self, callsign: str) -> Any:
        """Read-only referee truth state (kept strictly outside actor observations)."""
        return self.referee.state(self._vehicle_ids[str(callsign)])

    def command_hsa(
        self,
        callsign: str,
        *,
        heading_deg: float | None = None,
        speed_ms: float | None = None,
        altitude_m: float | None = None,
    ) -> None:
        from .world import AltitudeReference, SpeedReference

        ag = self._agents[str(callsign)]
        kwargs: dict[str, Any] = {}
        if heading_deg is not None:
            kwargs["heading_rad"] = _wrap_angle_rad(math.radians(float(heading_deg)))
        if speed_ms is not None:
            kwargs["speed"] = float(speed_ms)
            kwargs["speed_reference"] = SpeedReference.TRUE_AIRSPEED
        if altitude_m is not None:
            kwargs["altitude_m"] = float(altitude_m)
            kwargs["altitude_reference"] = AltitudeReference.MSL
        if kwargs:
            ag.submit_hsa(**kwargs)

    def command_actuator(self, callsign: str, **fields: float) -> None:
        from .world import Level

        self._agents[str(callsign)].submit(Level.ACTUATOR, **fields)

    def dispense(self, callsign: str, kind: str = "chaff") -> bool:
        """Dispense a chaff or flare countermeasure via the Agent handle if inventory remains."""
        ag = self._agents[str(callsign)]
        k = str(kind).lower()
        try:
            cm = ag.countermeasures()
            avail = int(getattr(cm, "chaff", 0) if k == "chaff" else getattr(cm, "flare", 0))
            if avail <= 0:
                return False
        except Exception:
            pass
        ag.dispense(k)
        return True

    def fire_catapult(self, callsign: str) -> bool:
        """Immediately release holdback and fire the armed carrier catapult/STOBAR launch for `callsign`."""
        cs = str(callsign)
        if self._world is None or cs not in self._vehicle_ids:
            return False
        vid = self._vehicle_ids[cs]
        st = self._behavior_state.get(cs)
        ag = self._agents.get(cs)
        if st is not None and ag is not None:
            if st.get("cat_hold_mode") and st.get("cat_hold_stage") == "spool":
                try:
                    ag.submit_behavior(
                        "launch",
                        carrier_mode=1.0,
                        carrier_id=float(st.get("cat_cid", 0)),
                        catapult=float(st.get("cat_idx", 0)),
                        complete_agl_m=float(st.get("cat_complete_agl_m", 140.0)),
                    )
                except Exception:
                    pass
                st["cat_hold_stage"] = "launched"
                st["cat_hold_mode"] = False
            elif st.get("stobar_actuator_mode") and st.get("stobar_stage") == "spool":
                st["stobar_stage"] = "roll"
                self.log(f"STOBAR holdback released for {cs}")
                return True
        for cat in self._pending_catapults:
            if cat["callsign"] == cs:
                cat["fired"] = True
        meta = self._agent_meta.get(cs, {})
        if not meta.get("has_carrier_deck", True):
            return False
        ok = bool(self._world.fire_carrier_catapult(vid))
        if ok:
            self.log(f"catapult fired for {cs}")
        return ok

    def set_carrier_hook(self, callsign: str, deploy: bool = True, immediate: bool = False) -> bool:
        cs = str(callsign)
        if self._world is None or cs not in self._vehicle_ids:
            return False
        return bool(self._world.set_carrier_hook(self._vehicle_ids[cs], deploy=deploy, immediate=immediate))

    def release_arrestment(self, callsign: str) -> bool:
        cs = str(callsign)
        if self._world is None or cs not in self._vehicle_ids:
            return False
        ok = bool(self._world.release_carrier_arrestment(self._vehicle_ids[cs]))
        if ok:
            self.log(f"arresting wire released for {cs}")
        return ok

    # ------------------------------------------------------------------
    # Closed-loop autonomous behaviors (strictly via Agent handles)
    # ------------------------------------------------------------------
    def _ensure_sensors_active(
        self,
        callsign: str,
        agent: Any,
        st: dict[str, Any],
        beh: str,
        params: Mapping[str, Any],
    ) -> None:
        from .world import AmtiMode, PayloadState

        r_idx = st.get("radar_payload")
        if r_idx is not None and not st.get("radar_ready"):
            try:
                p_info = agent.payloads[r_idx]
                if p_info.state == PayloadState.OPERATE:
                    rs = agent.radar_status(r_idx)
                    if rs is not None and getattr(rs, "rotodome", False):
                        agent.amti_search(r_idx, AmtiMode.SURVEILLANCE, range_scale_m=320000.0)
                    elif beh == "bvr_patrol":
                        agent.amti_search(
                            r_idx,
                            AmtiMode.TRACK_WHILE_SCAN,
                            azimuth_half_width_rad=math.radians(40.0),
                            bars=4,
                            range_scale_m=150000.0,
                        )
                    elif beh == "dogfight":
                        agent.amti_search(
                            r_idx,
                            AmtiMode.RANGE_WHILE_SEARCH,
                            azimuth_half_width_rad=math.radians(55.0),
                            bars=4,
                            range_scale_m=25000.0,
                        )
                    else:
                        agent.amti_search(r_idx, AmtiMode.RANGE_WHILE_SEARCH)
                    st["radar_ready"] = True
            except Exception:
                pass

        j_idx = st.get("jammer_payload")
        if j_idx is not None and not st.get("jam_active"):
            try:
                p_info = agent.payloads[j_idx]
                if p_info.state == PayloadState.OPERATE:
                    agent.jam(j_idx, azimuth_centre_rad=0.0, azimuth_half_width_rad=math.radians(45.0))
                    st["jam_active"] = True
                    self.log(f"{callsign} EA jammer active")
            except Exception:
                pass

    def _safe_dispense(self, agent: Any, preferred: str, *, allow_fallback: bool = False) -> str | None:
        try:
            cm = agent.countermeasures()
            chaff = int(getattr(cm, "chaff", 0))
            flare = int(getattr(cm, "flare", 0))
        except Exception:
            return None
        if preferred == "chaff":
            if chaff > 0:
                agent.dispense("chaff")
                return "chaff"
            if allow_fallback and flare > 0:
                agent.dispense("flare")
                return "flare"
        else:
            if flare > 0:
                agent.dispense("flare")
                return "flare"
            if allow_fallback and chaff > 0:
                agent.dispense("chaff")
                return "chaff"
        return None

    def _init_behavior(self, callsign: str, agent: Any) -> None:
        from . import arena as _arena
        from .world import AltitudeReference, Level, PatternKind, PayloadState, SpeedReference

        meta = self._agent_meta[callsign]
        beh = meta["behavior"]
        params = meta["behavior_params"]
        st: dict[str, Any] = {
            "initialized": True,
            "last_action_s": -1e9,
            "shots": 0,
            "last_shot_s": -99.0,
            "last_cm_s": -99.0,
            "cm_dispensed": 0,
            "radar_payload": None,
            "radar_ready": False,
            "stores_payload": None,
            "gun_payload": None,
            "last_gun_s": -99.0,
            "esm_payloads": [],
            "cmds_payload": None,
            "jammer_payload": None,
            "jam_active": False,
            "dogfight_phase": 0,
            "refuel_payload": None,
            "refuel_deployed": False,
            "tanker_system": 0,
        }
        self._behavior_state[callsign] = st
        if beh == "none":
            return

        def _power_on(p_obj: Any) -> None:
            if p_obj.state not in (PayloadState.OPERATE, PayloadState.STARTING):
                agent.set_payload_state(p_obj.index, PayloadState.OPERATE)

        want_radar = bool(params.get("radar_search", beh in ("bvr_patrol", "awacs_orbit", "dogfight")))
        want_combat = beh in ("bvr_patrol", "dogfight") or bool(params.get("weapon_store"))
        want_esm = beh in ("bvr_patrol", "dogfight", "awacs_orbit")
        want_relay = bool(params.get("relay_enabled", False))
        want_jam = bool(params.get("jamming_support", False))
        want_refuel = beh == "tanker_orbit" and params.get("role") != "receiver" and bool(params.get("boom_ready", True))

        try:
            payloads = list(agent.payloads)
        except Exception:
            payloads = []

        for p in payloads:
            try:
                if want_radar and p.family == "air_radar" and st["radar_payload"] is None:
                    _power_on(p)
                    st["radar_payload"] = p.index
                elif want_combat and p.family == "store_station" and st["stores_payload"] is None:
                    _power_on(p)
                    st["stores_payload"] = p.index
                elif want_combat and p.family == "gun" and st["gun_payload"] is None:
                    _power_on(p)
                    st["gun_payload"] = p.name
                elif want_esm and p.family == "esm":
                    _power_on(p)
                    st["esm_payloads"].append(p.index)
                elif want_combat and p.family == "countermeasures" and st["cmds_payload"] is None:
                    _power_on(p)
                    st["cmds_payload"] = p.index
                elif want_relay and (p.family == "comm_relay" or "relay" in p.name or "relay" in p.card) and "relay_payload" not in st:
                    _power_on(p)
                    st["relay_payload"] = p.name
                elif want_jam and p.family == "electronic_attack" and st["jammer_payload"] is None:
                    _power_on(p)
                    st["jammer_payload"] = p.index
                elif want_refuel and (p.family == "refuel" or p.name == "refuel" or "boom" in p.card or "refuel" in p.card) and st["refuel_payload"] is None:
                    _power_on(p)
                    st["refuel_payload"] = p.name
                    st["refuel_payload_idx"] = p.index
            except Exception:
                pass

        # Fallback for custom jammer cards if no explicit electronic_attack family was found
        if want_jam and st["jammer_payload"] is None:
            for p in payloads:
                if p.family != "esm" and ("jam" in p.name or "jam" in p.card):
                    try:
                        _power_on(p)
                        st["jammer_payload"] = p.index
                        break
                    except Exception:
                        pass

        self._ensure_sensors_active(callsign, agent, st, beh, params)

        if beh == "tanker_orbit" and params.get("role") == "receiver":
            t_cs = str(params.get("tanker_callsign", ""))
            if t_cs in self._agents:
                st["tanker_system"] = int(self._agents[t_cs].system)
            st["refuel_phase"] = "observation" if int(params.get("queue_position", 1)) > 1 else "astern"
            st["precontact_stable_s"] = 0.0
            st["contact_seen"] = False
            try:
                st["initial_fuel_kg"] = float(agent.ownship().fuel_kg)
            except Exception:
                st["initial_fuel_kg"] = 0.0

        try:
            if beh == "carrier_case1":
                cid = int(meta.get("carrier_native_id", 0))
                phase = str(params.get("phase", "")).lower()
                if phase == "approach" and cid > 0:
                    agent.submit_behavior(
                        "recovery",
                        carrier_mode=1.0,
                        carrier_id=float(cid),
                        hook_down=1.0 if bool(params.get("hook_down", True)) else 0.0,
                        approach_speed_ms=float(params.get("target_speed_ms", 73.5)),
                        glideslope_deg=float(params.get("glideslope_deg", 3.5)),
                    )
                elif phase in ("catapult", "stobar") and cid > 0:
                    idx_val = int(params.get("stobar_spot", params.get("catapult_index", 0))) if phase == "stobar" else int(params.get("catapult_index", 0))
                    fire_delay = float(params.get("fire_delay_s", 6.5))
                    complete_agl = float(params.get("complete_agl_m", 140.0))
                    ac_id = _arena._aircraft_id_from_type(meta["type"])
                    has_deck = bool(meta.get("has_carrier_deck", False))
                    if ac_id == "su27s" or not has_deck:
                        # Honest STOBAR ski-jump actuator rollout (never submit unsupported catapult behavior)
                        st["stobar_actuator_mode"] = True
                        st["stobar_stage"] = "spool"
                        st["stobar_launch_hdg_rad"] = math.radians(meta["initial_heading_deg"])
                        st["stobar_fire_delay_s"] = fire_delay
                        agent.submit(
                            Level.ACTUATOR,
                            aileron=0.0, elevator=0.0, rudder=0.0,
                            throttle=0.35, flaps=0.5, gear_down=1.0,
                            brake_left=1.0, brake_right=1.0,
                        )
                    elif fire_delay <= 0.40:
                        agent.submit_behavior(
                            "launch",
                            carrier_mode=1.0,
                            carrier_id=float(cid),
                            catapult=float(idx_val % 4),
                            complete_agl_m=complete_agl,
                        )
                    else:
                        # Hold on deck behind JBD with visible engine spool-up until fire_delay_s
                        st["cat_hold_mode"] = True
                        st["cat_hold_stage"] = "spool"
                        st["cat_fire_delay_s"] = fire_delay
                        st["cat_cid"] = cid
                        st["cat_idx"] = idx_val % 4
                        st["cat_complete_agl_m"] = complete_agl
                        agent.submit(
                            Level.ACTUATOR,
                            aileron=0.0, elevator=0.0, rudder=0.0,
                            throttle=0.45, flaps=0.5, gear_down=1.0,
                            brake_left=1.0, brake_right=1.0,
                        )
                else:
                    c_lat = float(params.get("orbit_lat_deg", meta["initial_latitude_deg"]))
                    c_lon = float(params.get("orbit_lon_deg", meta["initial_longitude_deg"]))
                    c_spec = self._carrier_specs.get(str(params.get("carrier_id", "")))
                    if c_spec:
                        c_lat = float(c_spec.get("latitude_deg", c_lat))
                        c_lon = float(c_spec.get("longitude_deg", c_lon))
                    agent.submit_pattern(
                        pattern=PatternKind.ORBIT,
                        latitude_rad=math.radians(c_lat),
                        longitude_rad=math.radians(c_lon),
                        altitude_m=float(params.get("pattern_altitude_m", meta["initial_altitude_m"])),
                        radius_m=float(params.get("orbit_radius_m", 6000.0)),
                        clockwise=True,
                        speed=float(params.get("target_speed_ms", meta["initial_speed_ms"])),
                        speed_reference=SpeedReference.TRUE_AIRSPEED,
                    )
            elif beh in ("awacs_orbit", "orbit"):
                own = agent.ownship()
                lat_rad = math.radians(float(params.get("orbit_lat_deg", math.degrees(own.latitude_rad))))
                lon_rad = math.radians(float(params.get("orbit_lon_deg", math.degrees(own.longitude_rad))))
                agent.submit_pattern(
                    pattern=PatternKind.ORBIT,
                    latitude_rad=lat_rad,
                    longitude_rad=lon_rad,
                    altitude_m=float(params.get("orbit_altitude_m", meta["initial_altitude_m"])),
                    radius_m=float(params.get("orbit_radius_m", 15000.0)),
                    clockwise=bool(params.get("clockwise", True)),
                    speed=float(params.get("orbit_speed_ms", meta["initial_speed_ms"])),
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                )
            elif beh == "tanker_orbit" and params.get("role") != "receiver":
                hdg_deg = float(params.get("track_heading_deg", meta["initial_heading_deg"]))
                alt_m = float(params.get("orbit_altitude_m", meta["initial_altitude_m"]))
                spd_ms = float(params.get("orbit_speed_ms", meta["initial_speed_ms"]))
                agent.submit_hsa(
                    heading_rad=_wrap_angle_rad(math.radians(hdg_deg)),
                    speed=spd_ms,
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                    altitude_m=alt_m,
                    altitude_reference=AltitudeReference.MSL,
                )
            elif beh == "runway_landing":
                st["runway_hdg_rad"] = math.radians(float(params.get("runway_heading_deg", meta["initial_heading_deg"])))
                st["threshold_lat_rad"] = math.radians(float(params.get("threshold_lat_deg", meta["initial_latitude_deg"])))
                st["threshold_lon_rad"] = math.radians(float(params.get("threshold_lon_deg", meta["initial_longitude_deg"])))
                st["glideslope_deg"] = float(params.get("glideslope_deg", 3.2))
                st["aimpoint_along_m"] = float(params.get("aimpoint_along_m", 160.0))
                st["approach_speed_ms"] = float(params.get("approach_speed_ms", 76.0))
                st["brake_level"] = float(params.get("brake_level", 0.92))
                st["int_thr"] = 0.0
                init_gnd = bool(meta.get("initial_on_ground", False))
                st["touchdown_seen"] = init_gnd
                st["touchdown_time_s"] = 0.0 if init_gnd else None
                if not init_gnd:
                    agent.submit_support("gear", down=1.0)
                    agent.submit_support("flaps", position=0.65)
                    agent.submit(
                        Level.ATTITUDE,
                        roll_rad=0.0,
                        pitch_rad=math.radians(5.0),
                        max_bank_rad=math.radians(22.0),
                        throttle=0.58,
                    )
                else:
                    agent.submit(
                        Level.ACTUATOR,
                        aileron=0.0, elevator=0.08, rudder=0.0,
                        throttle=0.0, flaps=0.65, gear_down=1.0,
                        brake_left=st["brake_level"], brake_right=st["brake_level"],
                    )
            elif beh == "runway_takeoff":
                st["runway_hdg_rad"] = math.radians(float(params.get("runway_heading_deg", meta["initial_heading_deg"])))
                st["origin_lat_rad"] = math.radians(meta["initial_latitude_deg"])
                st["origin_lon_rad"] = math.radians(meta["initial_longitude_deg"])
                st["v_rotate_ms"] = float(params.get("v_rotate_ms", 74.0))
                st["climb_alt_m"] = float(params.get("climb_altitude_m", 600.0))
                delay_s = float(params.get("takeoff_delay_s", 0.0))
                st["takeoff_delay_s"] = delay_s
                st["takeoff_stage"] = "spool" if delay_s > 0.05 else "roll"
                st["liftoff_time_s"] = None
                if st["takeoff_stage"] == "spool":
                    agent.submit(
                        Level.ACTUATOR,
                        aileron=0.0, elevator=0.0, rudder=0.0,
                        throttle=0.35, flaps=0.35, gear_down=1.0,
                        brake_left=1.0, brake_right=1.0,
                    )
                else:
                    agent.submit(
                        Level.ACTUATOR,
                        aileron=0.0, elevator=0.0, rudder=0.0,
                        throttle=1.0, flaps=0.35, gear_down=1.0,
                        brake_left=0.0, brake_right=0.0,
                    )
            elif beh == "actuator":
                agent.submit(
                    Level.ACTUATOR,
                    aileron=float(params.get("aileron", 0.0)),
                    elevator=float(params.get("elevator", 0.0)),
                    rudder=float(params.get("rudder", 0.0)),
                    throttle=float(params.get("throttle", 0.5)),
                    flaps=float(params.get("flaps", 0.0)),
                    gear_down=float(params.get("gear_down", 0.0)),
                    brake_left=float(params.get("brake_left", 0.0)),
                    brake_right=float(params.get("brake_right", 0.0)),
                )
            elif beh == "midair_pass":
                hdg_deg = float(params.get("heading_deg", meta["initial_heading_deg"]))
                alt_m = float(params.get("altitude_m", meta["initial_altitude_m"]))
                spd_ms = float(params.get("speed_ms", meta["initial_speed_ms"]))
                agent.submit_hsa(
                    heading_rad=_wrap_angle_rad(math.radians(hdg_deg)),
                    speed=spd_ms,
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                    altitude_m=alt_m,
                    altitude_reference=AltitudeReference.MSL,
                )
            elif beh == "dogfight":
                st["turn_sign"] = -1.0 if str(params.get("turn_direction", "left")).lower() == "left" else 1.0
                st["merged"] = False
                st["merge_t"] = None
                st["last_bandit"] = None
                st["max_g"] = 0.0
                st["min_sep_m"] = 99999.0
                hdg_deg = float(params.get("heading_deg", meta["initial_heading_deg"]))
                alt_m = float(params.get("combat_altitude_m", meta["initial_altitude_m"]))
                spd_ms = float(params.get("combat_speed_ms", meta["initial_speed_ms"]))
                agent.submit_hsa(
                    heading_rad=_wrap_angle_rad(math.radians(hdg_deg)),
                    speed=spd_ms,
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                    altitude_m=alt_m,
                    altitude_reference=AltitudeReference.MSL,
                )
            else:
                st["bvr_phase"] = "commit"
                st["bvr_phase_until"] = 0.0
                st["crank_sign"] = 1.0 if float(params.get("crank_deg", 50.0)) >= 0.0 else -1.0
                st["last_radar_az"] = 0.0
                st["crank_count"] = 0
                st["notch_count"] = 0
                hdg_deg = float(params.get("patrol_heading_deg", params.get("heading_deg", meta["initial_heading_deg"])))
                alt_m = float(params.get("patrol_altitude_m", params.get("combat_altitude_m", params.get("altitude_m", meta["initial_altitude_m"]))))
                spd_ms = float(params.get("patrol_speed_ms", params.get("combat_speed_ms", params.get("speed_ms", meta["initial_speed_ms"]))))
                agent.submit_hsa(
                    heading_rad=_wrap_angle_rad(math.radians(hdg_deg)),
                    speed=spd_ms,
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                    altitude_m=alt_m,
                    altitude_reference=AltitudeReference.MSL,
                )
        except Exception:
            pass

    def _step_behavior(self, callsign: str, agent: Any, now_s: float) -> None:
        from . import arena as _arena
        from .world import (
            AltitudeReference,
            AmtiMode,
            EmitterMode,
            Level,
            PayloadState,
            RefuelAction,
            RefuelMethod,
            SpeedReference,
            TaskKind,
        )

        meta = self._agent_meta[callsign]
        beh = meta["behavior"]
        if beh in ("none", "hsa", "orbit", "actuator", "midair_pass"):
            return
        st = self._behavior_state[callsign]
        params = meta["behavior_params"]
        if beh in ("runway_landing", "runway_takeoff"):
            cadence_s = 1.0 / 30.0
        elif st.get("cat_hold_mode") or st.get("stobar_actuator_mode"):
            cadence_s = 0.05
        elif beh == "tanker_orbit":
            cadence_s = 0.12
        elif beh == "dogfight":
            cadence_s = 0.15
        elif beh == "bvr_patrol":
            cadence_s = 0.50
        else:
            cadence_s = 0.50
        if now_s - st["last_action_s"] < cadence_s - 1e-6:
            return
        st["last_action_s"] = now_s

        # 1a. Carrier CATOBAR / deck-equipped STOBAR spool-up hold before fire_delay_s
        if st.get("cat_hold_mode"):
            if st.get("cat_hold_stage") == "spool":
                dly = float(st.get("cat_fire_delay_s", 6.5))
                if now_s >= dly - 0.35:
                    try:
                        agent.submit_behavior(
                            "launch",
                            carrier_mode=1.0,
                            carrier_id=float(st.get("cat_cid", 0)),
                            catapult=float(st.get("cat_idx", 0)),
                            complete_agl_m=float(st.get("cat_complete_agl_m", 140.0)),
                        )
                    except Exception:
                        pass
                    st["cat_hold_stage"] = "launched"
                    st["cat_hold_mode"] = False
                else:
                    # Ramp engine spool visibly in final 2.5 s while remaining safely below 0.88 auto-fire threshold
                    thr = 0.45 if now_s < dly - 2.5 else min(0.80, 0.45 + 0.35 * ((now_s - (dly - 2.5)) / 2.15))
                    try:
                        agent.submit(
                            Level.ACTUATOR,
                            aileron=0.0, elevator=0.0, rudder=0.0,
                            throttle=thr, flaps=0.5, gear_down=1.0,
                            brake_left=1.0, brake_right=1.0,
                        )
                    except Exception:
                        pass
            return

        # 1b. STOBAR ski-jump rollout for non-catapult airframes (e.g. Su-27S / J-15)
        if st.get("stobar_actuator_mode"):
            stage = st.get("stobar_stage", "spool")
            if stage == "climb":
                return
            try:
                own = agent.ownship()
                launch_hdg = float(st.get("stobar_launch_hdg_rad", 0.0))
                phi = float(own.euler_rad[0])
                theta = float(own.euler_rad[1])
                psi = float(own.euler_rad[2])
                hdg_err = _wrap_angle_rad(launch_hdg - psi)
                alt_msl = float(own.altitude_msl_m)
                tas = float(own.airspeed_true_ms)
                on_gnd = bool(getattr(own, "on_ground", alt_msl < 28.0))
                dly = float(st.get("stobar_fire_delay_s", 10.5))
                if stage == "spool":
                    if now_s >= dly:
                        st["stobar_stage"] = "roll"
                        stage = "roll"
                    else:
                        # Keep throttle below wheel-brake slip threshold until last 0.8 s before release
                        thr = 0.35 if now_s < dly - 0.8 else min(1.0, 0.35 + 0.65 * ((now_s - (dly - 0.8)) / 0.8))
                        agent.submit(
                            Level.ACTUATOR,
                            aileron=0.0, elevator=0.0, rudder=0.0,
                            throttle=thr, flaps=0.5, gear_down=1.0,
                            brake_left=1.0, brake_right=1.0,
                        )
                        return
                if stage == "roll":
                    if (not on_gnd and tas > 44.0) or alt_msl > 30.0:
                        st["stobar_stage"] = "bow_clear"
                        stage = "bow_clear"
                    else:
                        aero_blend = max(0.0, min(1.0, (tas - 12.0) / 20.0))
                        steer_blend = max(0.0, min(1.0, (tas - 3.0) / 8.0))
                        rud = steer_blend * max(-0.28, min(0.28, -1.2 * hdg_err))
                        ail = aero_blend * max(-0.5, min(0.5, -1.8 * phi))
                        elev = -0.06 if tas > 45.0 else 0.0
                        agent.submit(
                            Level.ACTUATOR,
                            aileron=ail, elevator=elev, rudder=rud,
                            throttle=1.0, flaps=0.5, gear_down=1.0,
                            brake_left=0.0, brake_right=0.0,
                        )
                        return
                if stage == "bow_clear":
                    if alt_msl >= 55.0 and tas >= 75.0:
                        st["stobar_stage"] = "climb"
                        st["stobar_actuator_mode"] = False
                        agent.submit_hsa(
                            heading_rad=_wrap_angle_rad(launch_hdg),
                            speed=175.0,
                            speed_reference=SpeedReference.TRUE_AIRSPEED,
                            altitude_m=max(450.0, float(params.get("complete_agl_m", 140.0)) + 260.0),
                            altitude_reference=AltitudeReference.MSL,
                        )
                    else:
                        pitch_err = math.radians(15.0) - theta
                        elev = max(-0.45, min(0.20, -1.6 * pitch_err))
                        ail = max(-0.5, min(0.5, -2.0 * phi))
                        gear_cmd = 0.0 if alt_msl > 38.0 else 1.0
                        agent.submit(
                            Level.ACTUATOR,
                            aileron=ail, elevator=elev, rudder=0.0,
                            throttle=1.0, flaps=0.5, gear_down=gear_cmd,
                            brake_left=0.0, brake_right=0.0,
                        )
            except Exception:
                pass
            return

        # 2. Paved runway short-final glideslope + crosswind flare + touchdown + heavy braking rollout
        if beh == "runway_landing":
            try:
                own = agent.ownship()
                rwy_rad = float(st.get("runway_hdg_rad", 0.0))
                u_n, u_e = math.cos(rwy_rad), math.sin(rwy_rad)
                r_n, r_e = -u_e, u_n
                thr_lat = float(st.get("threshold_lat_rad", own.latitude_rad))
                thr_lon = float(st.get("threshold_lon_rad", own.longitude_rad))
                c_lat = max(math.cos(thr_lat), 1e-6)
                dn = (float(own.latitude_rad) - thr_lat) * _EARTH_MEAN_R
                de = (float(own.longitude_rad) - thr_lon) * _EARTH_MEAN_R * c_lat
                along = dn * u_n + de * u_e
                cross = dn * r_n + de * r_e
                vn, ve, vd = float(own.velocity_ned_ms[0]), float(own.velocity_ned_ms[1]), float(own.velocity_ned_ms[2])
                v_along = vn * u_n + ve * u_e
                v_cross = vn * r_n + ve * r_e
                vz = -vd
                agl = float(own.altitude_agl_m)
                tas = float(own.airspeed_true_ms)
                phi, theta, psi = float(own.euler_rad[0]), float(own.euler_rad[1]), float(own.euler_rad[2])
                p_rate, q_rate, r_rate = (
                    float(own.angular_rate_body_rad_s[0]),
                    float(own.angular_rate_body_rad_s[1]),
                    float(own.angular_rate_body_rad_s[2]),
                )
                on_gnd = bool(getattr(own, "on_ground", False))

                if (on_gnd or (agl < 2.15 and along > -20.0)) and not st.get("touchdown_seen"):
                    st["touchdown_seen"] = True
                    st["touchdown_time_s"] = now_s
                    self.log(
                        f"{callsign} touchdown at t={now_s:.1f}s (along={along:.0f}m, cross={cross:+.1f}m, vz={vz:.2f}m/s)"
                    )

                if st.get("touchdown_seen"):
                    t_since_td = max(0.0, now_s - float(st.get("touchdown_time_s") or 0.0))
                    gnd_spd = math.hypot(vn, ve)
                    hdg_err = _wrap_angle_rad(rwy_rad - psi)
                    cl_hdg_corr = max(-math.radians(8.0), min(math.radians(8.0), -0.006 * cross - 0.018 * v_cross))
                    eff_hdg_err = _wrap_angle_rad((rwy_rad + cl_hdg_corr) - psi)
                    # Quiet aerodynamic control surfaces cleanly as the aircraft slows and comes to a stop
                    surf_blend = max(0.0, min(1.0, (gnd_spd - 4.0) / 16.0))
                    steer_blend = max(0.0, min(1.0, (gnd_spd - 2.0) / 8.0))
                    rud = steer_blend * max(-0.85, min(0.85, -3.0 * eff_hdg_err + 0.35 * r_rate))
                    ail = surf_blend * max(-0.5, min(0.5, -2.8 * phi - 0.55 * p_rate))
                    if t_since_td < 1.2 and tas > 45.0:
                        target_pitch = math.radians(max(0.0, 4.0 * (1.0 - t_since_td / 1.2)))
                        elev = max(-0.4, min(0.35, -2.5 * (target_pitch - theta) + 0.6 * q_rate))
                    else:
                        elev = surf_blend * 0.12
                    brake_base = float(st.get("brake_level", 0.92))
                    brake = brake_base if gnd_spd > 4.0 else 1.0
                    diff_b = (
                        steer_blend * max(-0.18, min(0.18, 0.012 * cross + 0.035 * v_cross + 1.2 * hdg_err))
                    )
                    bl = max(0.0, min(1.0, brake - diff_b))
                    br = max(0.0, min(1.0, brake + diff_b))
                    agent.submit(
                        Level.ACTUATOR,
                        aileron=ail, elevator=elev, rudder=rud,
                        throttle=0.0, flaps=0.65, gear_down=1.0,
                        brake_left=bl, brake_right=br,
                    )
                else:
                    gs_deg = float(st.get("glideslope_deg", 3.2))
                    aim_along = float(st.get("aimpoint_along_m", 160.0))
                    dist_to_aim = max(0.0, aim_along - along)
                    h_gs = 2.0 + dist_to_aim * math.tan(math.radians(gs_deg))
                    in_flare = (agl < 13.0 and along > -40.0) or (agl < 7.5 and along > -120.0)
                    if in_flare:
                        vz_des = -max(1.15, min(2.6, 0.18 * max(0.0, agl - 1.8) + 0.85))
                        vz_err = vz_des - vz
                        v_target = float(st.get("approach_speed_ms", 76.0)) - 3.0
                        v_err = v_target - tas
                        pitch_cmd = max(math.radians(5.0), min(math.radians(10.8), math.radians(8.2) + 0.045 * vz_err))
                        thr_cmd = 0.05 if agl < 3.5 else max(0.20, min(0.75, 0.40 + 0.035 * v_err + 0.05 * vz_err))
                    else:
                        v_target = float(st.get("approach_speed_ms", 76.0))
                        h_err = h_gs - agl
                        vz_nom = -max(50.0, v_along) * math.tan(math.radians(gs_deg))
                        vz_des = max(-5.0, min(3.0, vz_nom + 0.40 * h_err))
                        vz_err = vz_des - vz
                        v_err = v_target - tas
                        e_err = (vz_err / 9.0) + (v_err / 13.0)
                        int_thr = max(-0.20, min(0.45, float(st.get("int_thr", 0.0)) + 0.18 * e_err * cadence_s))
                        st["int_thr"] = int_thr
                        thr_cmd = max(0.15, min(0.95, 0.56 + 0.50 * e_err + int_thr))
                        gamma_des = math.asin(max(-0.14, min(0.14, vz_des / max(tas, 55.0))))
                        pitch_cmd = max(math.radians(-1.0), min(math.radians(10.5), gamma_des + math.radians(6.2) + 0.040 * vz_err))

                    if agl > 8.0:
                        trk_corr = max(-math.radians(20.0), min(math.radians(20.0), -0.0055 * cross - 0.024 * v_cross))
                        des_trk = _wrap_angle_rad(rwy_rad + trk_corr)
                        cur_trk = math.atan2(ve, vn) if math.hypot(vn, ve) > 10.0 else psi
                        trk_err = _wrap_angle_rad(des_trk - cur_trk)
                        roll_cmd = max(-math.radians(18.0), min(math.radians(18.0), 1.8 * trk_err))
                    else:
                        roll_cmd = max(-math.radians(3.0), min(math.radians(3.0), -0.002 * cross - 0.015 * v_cross))

                    agent.submit(
                        Level.ATTITUDE,
                        roll_rad=roll_cmd,
                        pitch_rad=pitch_cmd,
                        max_bank_rad=math.radians(22.0),
                        throttle=thr_cmd,
                    )
            except Exception:
                pass
            return

        # 3. Paved runway crosswind takeoff (optional brake-hold engine spool -> roll -> rotate -> climb)
        if beh == "runway_takeoff":
            stage = st.get("takeoff_stage", "roll")
            if stage == "climb":
                return
            try:
                own = agent.ownship()
                rwy_rad = float(st.get("runway_hdg_rad", 0.0))
                u_n, u_e = math.cos(rwy_rad), math.sin(rwy_rad)
                r_n, r_e = -u_e, u_n
                phi, theta, psi = float(own.euler_rad[0]), float(own.euler_rad[1]), float(own.euler_rad[2])
                p_rate, q_rate, r_rate = (
                    float(own.angular_rate_body_rad_s[0]),
                    float(own.angular_rate_body_rad_s[1]),
                    float(own.angular_rate_body_rad_s[2]),
                )
                tas = float(own.airspeed_true_ms)
                agl = float(own.altitude_agl_m)
                on_gnd = bool(getattr(own, "on_ground", False))
                orig_lat = float(st.get("origin_lat_rad", own.latitude_rad))
                orig_lon = float(st.get("origin_lon_rad", own.longitude_rad))
                c_lat = max(math.cos(orig_lat), 1e-6)
                dn = (float(own.latitude_rad) - orig_lat) * _EARTH_MEAN_R
                de = (float(own.longitude_rad) - orig_lon) * _EARTH_MEAN_R * c_lat
                cross = dn * r_n + de * r_e
                v_cross = float(own.velocity_ned_ms[0]) * r_n + float(own.velocity_ned_ms[1]) * r_e

                if stage == "spool":
                    dly = float(st.get("takeoff_delay_s", 0.0))
                    if now_s >= dly:
                        st["takeoff_stage"] = "roll"
                        stage = "roll"
                        self.log(f"{callsign} brakes released for takeoff roll at t={now_s:.1f}s")
                    else:
                        # Hold stationary on wheel brakes until last 0.6 s, then spool up for brake release
                        spool_thr = 0.35 if now_s < dly - 0.6 else min(0.85, 0.35 + 0.50 * ((now_s - (dly - 0.6)) / 0.6))
                        agent.submit(
                            Level.ACTUATOR,
                            aileron=0.0, elevator=0.0, rudder=0.0,
                            throttle=spool_thr, flaps=0.35, gear_down=1.0,
                            brake_left=1.0, brake_right=1.0,
                        )
                        return

                if stage == "roll":
                    if not on_gnd and agl > 4.0 and st.get("liftoff_time_s") is None:
                        st["liftoff_time_s"] = now_s
                        self.log(f"{callsign} liftoff at t={now_s:.1f}s (tas={tas:.1f}m/s)")
                    if agl >= 65.0 and tas >= 95.0:
                        st["takeoff_stage"] = "climb"
                        agent.submit_hsa(
                            heading_rad=_wrap_angle_rad(rwy_rad),
                            speed=180.0,
                            speed_reference=SpeedReference.TRUE_AIRSPEED,
                            altitude_m=float(st.get("climb_alt_m", 600.0)),
                            altitude_reference=AltitudeReference.MSL,
                        )
                    else:
                        if on_gnd:
                            cl_corr = max(-math.radians(6.0), min(math.radians(6.0), -0.005 * cross - 0.015 * v_cross))
                            hdg_err = _wrap_angle_rad((rwy_rad + cl_corr) - psi)
                            steer_blend = max(0.0, min(1.0, (tas - 2.5) / 6.5))
                            rud = steer_blend * max(-0.5, min(0.5, -2.2 * hdg_err + 0.35 * r_rate))
                            ail_blend = max(0.0, min(1.0, (tas - 20.0) / 25.0))
                            ail = ail_blend * max(-0.5, min(0.5, -2.2 * phi - 0.55 * p_rate))
                        else:
                            hdg_err = _wrap_angle_rad(rwy_rad - psi)
                            rud = max(-0.35, min(0.35, -1.2 * hdg_err + 0.35 * r_rate))
                            ail = max(-0.5, min(0.5, -2.2 * phi - 0.55 * p_rate))
                        v_rot = float(st.get("v_rotate_ms", 74.0))
                        if tas >= v_rot:
                            elev = max(-0.55, min(0.20, -2.2 * (math.radians(12.0) - theta) + 0.65 * q_rate))
                        else:
                            elev = 0.0
                        gear_cmd = 0.0 if agl > 22.0 else 1.0
                        flaps_cmd = 0.0 if agl > 50.0 else 0.35
                        agent.submit(
                            Level.ACTUATOR,
                            aileron=ail, elevator=elev, rudder=rud,
                            throttle=1.0, flaps=flaps_cmd, gear_down=gear_cmd,
                            brake_left=0.0, brake_right=0.0,
                        )
            except Exception:
                pass
            return

        # Ensure radar & EA jammers start operating as soon as native warmup completes
        self._ensure_sensors_active(callsign, agent, st, beh, params)

        # Auto-approve pending C2 release consent through Agent handle
        try:
            for req in agent.consent_requests():
                agent.answer_consent(req.system, req.request_id, True)
        except Exception:
            pass

        if beh == "awacs_orbit":
            return

        # 4. Tanker & honest long-range PPLI aerial refueling rendezvous
        if beh == "tanker_orbit":
            if params.get("role") != "receiver":
                r_name = st.get("refuel_payload")
                if r_name is not None:
                    try:
                        p_info = agent.payload(r_name)
                        if p_info is not None and p_info.state == PayloadState.OPERATE:
                            if not st.get("refuel_deployed"):
                                method_name = str(params.get("refuel_method", "boom")).lower()
                                ch_method = int(RefuelMethod.PROBE_AND_DROGUE if method_name == "drogue" else RefuelMethod.FLYING_BOOM)
                                agent.submit_task(r_name, TaskKind.REFUEL, rounds=int(RefuelAction.DEPLOY), chaff=ch_method)
                                st["refuel_deployed"] = True
                            rep = {kv.name: float(kv.value) for kv in agent.payload_report(r_name)}
                            t_own = agent.ownship()
                            st["tanker_radio_status"] = {
                                "state": int(round(rep.get("state", 0.0))),
                                "method": int(round(rep.get("method", 0.0))),
                                "pitch_rad": float(t_own.euler_rad[1]),
                                "pivot_body_m": (
                                    rep.get("boom_pivot_x_m", -15.0),
                                    rep.get("boom_pivot_y_m", 0.0),
                                    rep.get("boom_pivot_z_m", 0.42),
                                ),
                                "tip_body_m": (
                                    rep.get("boom_tip_x_m", -24.7),
                                    rep.get("boom_tip_y_m", 0.0),
                                    rep.get("boom_tip_z_m", 6.02),
                                ),
                            }
                    except Exception:
                        pass
                return

            t_sys = int(st.get("tanker_system", 0))
            if t_sys <= 0:
                return
            try:
                own = agent.ownship()
                peer = next((p for p in agent.peers() if int(p.system) == t_sys and bool(p.has_position)), None)
                if peer is None:
                    return
                dt_age = max(0.0, min(5.0, float(own.time_s) - float(peer.time_s)))
                p_vn, p_ve, p_vd = float(peer.velocity_ned_ms[0]), float(peer.velocity_ned_ms[1]), float(peer.velocity_ned_ms[2])
                c_lat = max(math.cos(float(peer.latitude_rad)), 1e-6)
                t_lat = float(peer.latitude_rad) + (p_vn * dt_age) / _EARTH_MEAN_R
                t_lon = float(peer.longitude_rad) + (p_ve * dt_age) / (_EARTH_MEAN_R * c_lat)
                t_alt = float(peer.altitude_msl_m) - p_vd * dt_age
                t_hdg = float(peer.heading_rad)
                t_tas = float(peer.airspeed_true_ms)
                t_vs = -p_vd

                tanker_cs = str(params.get("tanker_callsign", ""))
                t_radio = self._behavior_state.get(tanker_cs, {}).get("tanker_radio_status") or {}
                t_refuel_state = int(t_radio.get("state", 0))

                ac_id = _arena._aircraft_id_from_type(meta["type"])
                t_ac_id = _arena._aircraft_id_from_type(self._agent_meta.get(tanker_cs, {}).get("type", "kc135r"))
                hw_kind, port_body = _arena._REFUEL_PORT_BODY_M.get(ac_id, ("boom", (0.0, 0.0, 0.0)))
                is_drogue = str(params.get("refuel_method", hw_kind)).lower() == "drogue"
                pivot_body = tuple(t_radio.get("pivot_body_m", _arena._TANKER_PIVOT_BODY_M.get(t_ac_id, (-15.0, 0.0, 0.42))))

                fwd_n, fwd_e = math.cos(t_hdg), math.sin(t_hdg)
                rgt_n, rgt_e = -fwd_e, fwd_n
                rel_n = (float(own.latitude_rad) - t_lat) * _EARTH_MEAN_R
                rel_e = (float(own.longitude_rad) - t_lon) * _EARTH_MEAN_R * c_lat
                own_ahead = rel_n * fwd_n + rel_e * fwd_e
                own_right = rel_n * rgt_n + rel_e * rgt_e
                own_below = t_alt - float(own.altitude_msl_m)
                range_to_tanker = math.sqrt(own_ahead * own_ahead + own_right * own_right + own_below * own_below)

                t_pitch = float(t_radio.get("pitch_rad", 0.035)) if range_to_tanker < 120.0 else 0.035
                c_tp, s_tp = math.cos(t_pitch), math.sin(t_pitch)
                piv_ahead = pivot_body[0] * c_tp + pivot_body[2] * s_tp
                piv_below = -pivot_body[0] * s_tp + pivot_body[2] * c_tp

                if is_drogue:
                    hose_aft, hose_drop = _arena._solve_hose_catenary(15.2, t_alt, t_tas)
                    tip_ahead, tip_right, tip_below = piv_ahead - hose_aft, pivot_body[1], piv_below + hose_drop
                    if range_to_tanker < 85.0 and "tip_body_m" in t_radio and t_refuel_state in (2, 3):
                        tb = t_radio["tip_body_m"]
                        if t_refuel_state == 2:
                            tip_ahead = tb[0] * c_tp + tb[2] * s_tp + 0.45
                            tip_right = tb[1]
                            tip_below = -tb[0] * s_tp + tb[2] * c_tp
                            st["drogue_latch_tip"] = (tb[0] * c_tp + tb[2] * s_tp, tip_right, tip_below)
                        else:
                            c_el = max(0.0, now_s - float(st.get("contact_start_s", now_s)))
                            push_in_m = min(0.95, 0.15 + 0.30 * c_el)
                            blend = min(1.0, c_el / 2.2)
                            l_ah, l_rg, l_bl = st.get("drogue_latch_tip", (tip_ahead, tip_right, tip_below))
                            tip_ahead = l_ah + ((piv_ahead - (hose_aft - push_in_m)) - l_ah) * blend
                            tip_right = l_rg + (pivot_body[1] - l_rg) * blend
                            tip_below = l_bl + ((piv_below + hose_drop) - l_bl) * blend
                else:
                    boom_tip_b = (
                        pivot_body[0] - 11.2 * math.cos(math.radians(30.0)),
                        pivot_body[1],
                        pivot_body[2] + 11.2 * math.sin(math.radians(30.0)),
                    )
                    tip_ahead = boom_tip_b[0] * c_tp + boom_tip_b[2] * s_tp
                    tip_right = boom_tip_b[1]
                    tip_below = -boom_tip_b[0] * s_tp + boom_tip_b[2] * c_tp

                r_pitch = float(own.euler_rad[1])
                c_rp, s_rp = math.cos(r_pitch), math.sin(r_pitch)
                port_ahead = port_body[0] * c_rp + port_body[2] * s_rp
                port_below = -port_body[0] * s_rp + port_body[2] * c_rp
                contact_ahead = tip_ahead - port_ahead
                contact_right = tip_right - port_body[1]
                contact_below = tip_below - port_below

                phase = str(st.get("refuel_phase", "astern"))
                lead_cs = str(params.get("lead_receiver_callsign", "") or "")
                lead_done = True
                if lead_cs:
                    lead_done = str(self._behavior_state.get(lead_cs, {}).get("refuel_phase", "astern")) in ("disconnect", "echelon")
                target_transfer_kg = float(params.get("target_transfer_kg", 400.0))
                fuel_gained_kg = float(own.fuel_kg) - float(st.get("initial_fuel_kg", float(own.fuel_kg)))
                if t_refuel_state == 3 and range_to_tanker < 65.0 and not st.get("contact_seen"):
                    st["contact_seen"] = True
                    st["contact_start_s"] = now_s

                if phase == "observation":
                    slot_ahead, slot_right, slot_below = -65.0, -55.0, 12.0
                    if lead_done and range_to_tanker < 220.0:
                        phase = "pre_contact"
                elif phase == "astern":
                    slot_ahead = -58.0 if is_drogue else -54.0
                    slot_right, slot_below = contact_right, contact_below + 5.5
                    if abs(own_ahead - slot_ahead) < 28.0 and abs(own_right - slot_right) < 15.0:
                        phase = "pre_contact"
                elif phase == "pre_contact":
                    slot_ahead = (contact_ahead - 11.0) if is_drogue else (contact_ahead - 14.0)
                    slot_right = contact_right
                    slot_below = contact_below if is_drogue else (contact_below + 2.0)
                elif phase in ("cleared", "contact"):
                    slot_ahead, slot_right, slot_below = contact_ahead, contact_right, contact_below
                    if st.get("contact_seen") and fuel_gained_kg >= target_transfer_kg:
                        phase = "disconnect"
                        st["int_along"] = 0.0
                    elif phase == "contact" and t_refuel_state == 4:
                        phase = "disconnect" if fuel_gained_kg >= 0.85 * target_transfer_kg else "pre_contact"
                        st["int_along"] = 0.0
                        st["precontact_stable_s"] = 0.0
                elif phase == "disconnect":
                    slot_ahead, slot_right, slot_below = contact_ahead - 17.0, contact_right, contact_below + 6.5
                    if own_ahead <= contact_ahead - 12.0 and own_below >= contact_below + 4.8:
                        phase = "echelon"
                else:
                    slot_ahead, slot_right, slot_below = -55.0, 60.0, 8.0

                des_n = (t_lat - float(own.latitude_rad)) * _EARTH_MEAN_R + slot_ahead * fwd_n + slot_right * rgt_n
                des_e = (t_lon - float(own.longitude_rad)) * _EARTH_MEAN_R * c_lat + slot_ahead * fwd_e + slot_right * rgt_e
                along_err = des_n * fwd_n + des_e * fwd_e
                cross_err = des_n * rgt_n + des_e * rgt_e
                alt_err = (t_alt - slot_below) - float(own.altitude_msl_m)

                own_vn, own_ve, own_vd = float(own.velocity_ned_ms[0]), float(own.velocity_ned_ms[1]), float(own.velocity_ned_ms[2])
                rel_along_v = (own_vn - p_vn) * fwd_n + (own_ve - p_ve) * fwd_e
                rel_cross_v = (own_vn - p_vn) * rgt_n + (own_ve - p_ve) * rgt_e
                rel_alt_v = (-own_vd) - t_vs
                rel_spd = math.sqrt(rel_along_v * rel_along_v + rel_cross_v * rel_cross_v + rel_alt_v * rel_alt_v)

                dt_ctl = max(0.05, min(0.25, cadence_s))
                if phase == "pre_contact":
                    err_mag = math.sqrt(along_err * along_err + cross_err * cross_err + alt_err * alt_err)
                    alt_ready = (abs(alt_err) < 1.0) if is_drogue else (abs(alt_err) < 3.0)
                    if err_mag < 9.0 and alt_ready and rel_spd < 3.5 and t_refuel_state >= 2:
                        st["precontact_stable_s"] = float(st.get("precontact_stable_s", 0.0)) + dt_ctl
                    else:
                        st["precontact_stable_s"] = 0.0
                    if st["precontact_stable_s"] >= 0.8 and t_refuel_state == 2:
                        phase = "cleared"
                elif phase == "cleared" and t_refuel_state == 3:
                    phase = "contact"
                    st["contact_start_s"] = now_s
                st["refuel_phase"] = phase

                int_along = float(st.get("int_along", 0.0))
                if phase in ("astern", "observation") and abs(along_err) > 15.0:
                    v_des = math.copysign(min(55.0, math.sqrt(2.0 * 0.90 * abs(along_err))), along_err)
                    int_along *= 0.85
                    spd_corr = max(-30.0, min(55.0, v_des - 0.85 * (rel_along_v - v_des)))
                elif phase == "pre_contact" and abs(along_err) > 18.0:
                    v_des = math.copysign(min(40.0, math.sqrt(2.0 * 0.85 * abs(along_err))), along_err)
                    int_along *= 0.85
                    spd_corr = max(-25.0, min(40.0, v_des - 0.85 * (rel_along_v - v_des)))
                elif phase == "cleared":
                    v_cap = (0.90 if is_drogue else 0.65) if abs(along_err) < 3.5 else 3.8
                    v_des = max(-v_cap, min(v_cap, 0.45 * along_err))
                    vel_err = v_des - rel_along_v
                    int_along = max(-5.0, min(5.0, int_along + 0.55 * vel_err * dt_ctl))
                    spd_corr = max(-8.0, min(8.0, v_des + int_along + 1.55 * vel_err))
                elif phase == "contact":
                    v_des = max(-0.55, min(0.55, 0.35 * along_err))
                    vel_err = v_des - rel_along_v
                    int_along = max(-5.0, min(5.0, int_along + 0.45 * vel_err * dt_ctl))
                    spd_corr = max(-6.0, min(6.0, v_des + int_along + 1.65 * vel_err))
                elif phase == "disconnect":
                    v_des = max(-5.5, min(0.2, 0.45 * along_err))
                    vel_err = v_des - rel_along_v
                    int_along *= 0.70
                    spd_corr = max(-8.0, min(1.0, v_des + int_along + 1.35 * vel_err))
                else:
                    v_des = max(-14.0, min(14.0, 0.48 * along_err))
                    vel_err = v_des - rel_along_v
                    int_along = max(-5.0, min(5.0, int_along + 0.45 * vel_err * dt_ctl))
                    spd_corr = max(-18.0, min(18.0, v_des + int_along + 1.50 * vel_err))
                st["int_along"] = int_along

                int_cross = float(st.get("int_cross", 0.0))
                if abs(cross_err) < 5.0 and abs(rel_cross_v) < 1.8:
                    int_cross = max(-0.08, min(0.08, int_cross + 0.004 * cross_err * dt_ctl))
                else:
                    int_cross *= 0.85
                st["int_cross"] = int_cross

                int_alt = float(st.get("int_alt", 0.0))
                if abs(alt_err) < 14.0 and abs(rel_alt_v) < 2.5:
                    int_alt = max(-22.0, min(22.0, int_alt + 0.65 * alt_err * dt_ctl))
                else:
                    int_alt *= 0.90
                st["int_alt"] = int_alt

                if phase == "contact":
                    hdg_corr = max(-0.10, min(0.10, 0.011 * cross_err + int_cross - 0.032 * rel_cross_v))
                    alt_lead = max(-18.0, min(18.0, 1.5 * t_vs + 0.58 * alt_err + int_alt - 1.70 * rel_alt_v))
                else:
                    hdg_corr = max(-0.30, min(0.30, 0.014 * cross_err + int_cross - 0.028 * rel_cross_v))
                    alt_lead = max(-28.0, min(28.0, 1.8 * t_vs + 0.72 * alt_err + int_alt - 1.55 * rel_alt_v))

                agent.submit_hsa(
                    heading_rad=_wrap_angle_rad(t_hdg + hdg_corr),
                    speed=max(155.0, min(275.0, t_tas + spd_corr)),
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                    altitude_m=max(500.0, (t_alt - slot_below) + alt_lead),
                    altitude_reference=AltitudeReference.MSL,
                )
            except Exception:
                pass
            return

        # 5. WVR Dogfight ACM (1-circle / 2-circle BFM, corner-speed yo-yo, WEZ-gated HOBS Fox-2 & 20/30mm gun bursts)
        if beh == "dogfight" or st.get("wvr_engaged"):
            try:
                own = agent.ownship()
                phi, theta, psi = float(own.euler_rad[0]), float(own.euler_rad[1]), float(own.euler_rad[2])
                tas = float(own.airspeed_true_ms)
                alt = float(own.altitude_msl_m)
                st["max_g"] = max(float(st.get("max_g", 0.0)), abs(float(own.load_factor)))
                turn_sign = float(st.get("turn_sign", -1.0 if str(params.get("turn_direction", "left")).lower() == "left" else 1.0))
                r_idx = st.get("radar_payload")

                # Switch own radar into wide ACM scan (±58 deg, 28 km) once merged so targets stay locked during 7G turns
                if r_idx is not None and st.get("radar_ready") and not st.get("acm_radar_set"):
                    try:
                        agent.amti_search(
                            r_idx,
                            AmtiMode.TRACK_WHILE_SCAN,
                            azimuth_centre_rad=0.0,
                            azimuth_half_width_rad=math.radians(58.0),
                            bars=4,
                            range_scale_m=30000.0,
                        )
                        st["acm_radar_set"] = True
                    except Exception:
                        pass

                friendlies = _build_friendly_positions(agent, own, now_s, max_age_s=3.0)
                bandits: list[dict[str, Any]] = []
                incoming_missile = False
                if r_idx is not None and st.get("radar_ready"):
                    for trk in agent.amti_tracks(r_idx):
                        assert getattr(trk, "truth", 0) == 0, "Agent track leaked referee truth!"
                        vx, vy, vz = float(trk.velocity_ned_ms[0]), float(trk.velocity_ned_ms[1]), float(trk.velocity_ned_ms[2])
                        t_spd = math.sqrt(vx * vx + vy * vy + vz * vz)
                        dn, de = _ne_offset_m(float(own.latitude_rad), float(own.longitude_rad), float(trk.latitude_rad), float(trk.longitude_rad))
                        dd = alt - float(trk.height_m)
                        rng = math.sqrt(dn * dn + de * de + dd * dd)
                        if t_spd > 430.0:
                            if rng < 9000.0:
                                incoming_missile = True
                            continue
                        if _is_near_friendly(float(trk.latitude_rad), float(trk.longitude_rad), float(trk.height_m), friendlies, 380.0):
                            continue
                        bandits.append({
                            "kind": "radar",
                            "trk": trk,
                            "range_m": rng,
                            "lat": float(trk.latitude_rad),
                            "lon": float(trk.longitude_rad),
                            "alt": float(trk.height_m),
                            "vel": (vx, vy, vz),
                            "t_obs": now_s,
                        })
                for lt in agent.link_tracks():
                    assert getattr(lt, "truth", 0) == 0, "Agent link track leaked referee truth!"
                    if now_s - float(lt.received_s) > 4.0 or now_s - float(lt.time_s) > 5.0:
                        continue
                    vx, vy, vz = float(lt.velocity_ned_ms[0]), float(lt.velocity_ned_ms[1]), float(lt.velocity_ned_ms[2])
                    l_spd = math.sqrt(vx * vx + vy * vy + vz * vz)
                    if l_spd > 430.0 or l_spd < 65.0:
                        continue
                    dt_l = max(0.0, min(2.5, now_s - float(lt.time_s)))
                    c_la = max(math.cos(float(lt.latitude_rad)), 1e-6)
                    lla = float(lt.latitude_rad) + (vx * dt_l) / _EARTH_MEAN_R
                    llo = float(lt.longitude_rad) + (vy * dt_l) / (_EARTH_MEAN_R * c_la)
                    lalt = float(lt.height_m) - vz * dt_l
                    if _is_near_friendly(lla, llo, lalt, friendlies, 380.0):
                        continue
                    if any(math.hypot(*_ne_offset_m(b["lat"], b["lon"], lla, llo)) < 350.0 for b in bandits):
                        continue
                    dn, de = _ne_offset_m(float(own.latitude_rad), float(own.longitude_rad), lla, llo)
                    dd = alt - lalt
                    bandits.append({
                        "kind": "link",
                        "lt": lt,
                        "range_m": math.sqrt(dn * dn + de * de + dd * dd),
                        "lat": lla,
                        "lon": llo,
                        "alt": lalt,
                        "vel": (vx, vy, vz),
                        "t_obs": now_s,
                    })

                # Prefer own-radar track if close, otherwise nearest bandit (wingman sorts second target if wide split)
                bandits.sort(key=lambda b: (b["range_m"] + (0.0 if b["kind"] == "radar" else 350.0)))
                if callsign.endswith("-2") and len(bandits) >= 2 and bandits[1]["range_m"] < 5500.0 and not st.get("merged"):
                    tgt = bandits[1]
                else:
                    tgt = bandits[0] if bandits else None

                if tgt is not None:
                    st["last_bandit"] = dict(tgt)
                    st["min_sep_m"] = min(float(st.get("min_sep_m", 99999.0)), tgt["range_m"])
                    if not st.get("merged") and tgt["range_m"] < 1050.0:
                        st["merged"] = True
                        st["merge_t"] = now_s
                        self.log(f"{callsign} WVR merge at t={now_s:.1f}s (sep={tgt['range_m']:.0f}m)")
                elif st.get("last_bandit") is not None and (now_s - float(st["last_bandit"]["t_obs"])) <= 8.0:
                    lb = st["last_bandit"]
                    dt_e = now_s - float(lb["t_obs"])
                    c_la = max(math.cos(lb["lat"]), 1e-6)
                    ela = lb["lat"] + (lb["vel"][0] * dt_e) / _EARTH_MEAN_R
                    elo = lb["lon"] + (lb["vel"][1] * dt_e) / (_EARTH_MEAN_R * c_la)
                    ealt = lb["alt"] - lb["vel"][2] * dt_e
                    dn, de = _ne_offset_m(float(own.latitude_rad), float(own.longitude_rad), ela, elo)
                    dd = alt - ealt
                    tgt = {
                        "kind": "mem",
                        "range_m": math.sqrt(dn * dn + de * de + dd * dd),
                        "lat": ela,
                        "lon": elo,
                        "alt": ealt,
                        "vel": lb["vel"],
                    }
                if not st.get("merged") and now_s >= float(params.get("merge_fallback_s", 9.5)):
                    st["merged"] = True
                    st["merge_t"] = now_s

                # Reactive flares: incoming missile, RWR lock/seeker, or defensive 6-o'clock bandit
                threatened = incoming_missile
                for e_idx in st.get("esm_payloads", ()):
                    for c in agent.contacts(e_idx):
                        assert getattr(c, "truth", 0) == 0, "Agent ESM contact leaked referee truth!"
                        if c.warning or c.mode in (EmitterMode.LOCK, EmitterMode.SEEKER, EmitterMode.ILLUMINATION):
                            threatened = True
                if tgt is not None and st.get("merged") and tgt["range_m"] < 3200.0:
                    dn_t, de_t = _ne_offset_m(float(own.latitude_rad), float(own.longitude_rad), tgt["lat"], tgt["lon"])
                    if abs(_wrap_angle_rad(math.atan2(de_t, dn_t) - psi)) > math.radians(110.0):
                        threatened = True
                if threatened and (now_s - float(st.get("last_cm_s", -99.0))) >= 1.4:
                    if self._safe_dispense(agent, "flare", allow_fallback=False) is not None:
                        st["last_cm_s"] = now_s
                        st["cm_dispensed"] = int(st.get("cm_dispensed", 0)) + 1

                # Flight control: Pre-merge tactical offset setup vs Post-merge corner-speed 3-D BFM pursuit
                if not st.get("merged"):
                    if tgt is not None:
                        dn, de = _ne_offset_m(float(own.latitude_rad), float(own.longitude_rad), tgt["lat"], tgt["lon"])
                        brg = math.atan2(de, dn)
                        lat_off = math.atan2(220.0 * turn_sign, max(tgt["range_m"], 450.0))
                        agent.submit_hsa(
                            heading_rad=_wrap_angle_rad(brg + lat_off),
                            speed=235.0,
                            speed_reference=SpeedReference.TRUE_AIRSPEED,
                            altitude_m=max(2600.0, tgt["alt"] + 120.0 * turn_sign),
                            altitude_reference=AltitudeReference.MSL,
                        )
                    else:
                        agent.submit_hsa(
                            heading_rad=_wrap_angle_rad(math.radians(meta["initial_heading_deg"])),
                            speed=235.0,
                            speed_reference=SpeedReference.TRUE_AIRSPEED,
                            altitude_m=float(params.get("combat_altitude_m", meta["initial_altitude_m"])),
                            altitude_reference=AltitudeReference.MSL,
                        )
                else:
                    if alt < 2000.0 or (alt < 2900.0 and theta < math.radians(-20.0)):
                        p_cmd = max(-3.0, min(3.0, -2.8 * phi))
                        nz_cmd = 6.2 if abs(phi) < math.radians(38.0) else 2.2
                        agent.submit(Level.ACCELERATION, load_factor_g=nz_cmd, roll_rate_rad_s=p_cmd, throttle=1.0)
                    elif tgt is not None:
                        st["last_tgt_seen_s"] = now_s
                        # Lead pursuit inside WEZ (< 2200 m), pure/lag high-low yo-yo outside to manage corner energy
                        lead_t = min(1.35, tgt["range_m"] / 520.0) if tgt["range_m"] < 2600.0 else min(1.8, tgt["range_m"] / 420.0)
                        c_la = max(math.cos(tgt["lat"]), 1e-6)
                        t_la = tgt["lat"] + (tgt["vel"][0] * lead_t) / _EARTH_MEAN_R
                        t_lo = tgt["lon"] + (tgt["vel"][1] * lead_t) / (_EARTH_MEAN_R * c_la)
                        t_alt = tgt["alt"] - tgt["vel"][2] * lead_t

                        # Energy-conscious Yo-Yo only when off-boresight is large (never pull nose off an in-plane WEZ shot!)
                        dn0, de0 = _ne_offset_m(float(own.latitude_rad), float(own.longitude_rad), t_la, t_lo)
                        dd0 = alt - t_alt
                        dmag0 = max(1.0, math.sqrt(dn0 * dn0 + de0 * de0 + dd0 * dd0))
                        bx0, _, _ = _ned_to_body(phi, theta, psi, dn0 / dmag0, de0 / dmag0, dd0 / dmag0)
                        ang_raw = math.acos(max(-1.0, min(1.0, bx0)))
                        if ang_raw > math.radians(38.0):
                            if tas > 238.0 and alt < 6000.0:
                                t_alt += 360.0
                            elif tas < 180.0 and alt > 2600.0:
                                t_alt -= 420.0
                        t_alt = max(2300.0, min(6800.0, t_alt))

                        dn, de = _ne_offset_m(float(own.latitude_rad), float(own.longitude_rad), t_la, t_lo)
                        dd = alt - t_alt
                        dmag = max(1.0, math.sqrt(dn * dn + de * de + dd * dd))
                        bx, by, bz = _ned_to_body(phi, theta, psi, dn / dmag, de / dmag, dd / dmag)
                        ang_off = math.acos(max(-1.0, min(1.0, bx)))

                        if ang_off > math.radians(7.0):
                            _, gy, gz = _ned_to_body(phi, theta, psi, 0.0, 0.0, -0.18)
                            roll_err = math.atan2(by + gy, -(bz + gz))
                        else:
                            roll_err = max(-0.8, min(0.8, 1.8 * by - 0.7 * phi))
                        p_cmd = max(-3.4, min(3.4, 3.2 * roll_err))

                        # Corner-speed sustained G envelope (F-16C/Su-27S rate fighters & F/A-18C/MiG-29A nose-authority)
                        if tas >= 215.0:
                            max_g = 7.6
                        elif tas >= 190.0:
                            max_g = 5.8
                        elif tas >= 165.0:
                            max_g = 3.6
                        else:
                            max_g = 1.9

                        if abs(roll_err) < math.radians(50.0):
                            nz_cmd = max(1.1, min(max_g, 1.0 + 7.2 * ang_off))
                        elif abs(roll_err) < math.radians(95.0):
                            nz_cmd = max(1.0, min(min(max_g, 3.8), 1.0 + 2.6 * ang_off))
                        else:
                            nz_cmd = 1.0
                        thr = 1.0 if tas < 260.0 else 0.72
                        agent.submit(Level.ACCELERATION, load_factor_g=nz_cmd, roll_rate_rad_s=p_cmd, throttle=thr)
                    else:
                        t_no_tgt = now_s - float(st.get("last_tgt_seen_s", st.get("merge_t", now_s)))
                        if t_no_tgt >= 6.0:
                            # Area clear / victory CAP orbit at safe combat altitude and cruise energy
                            cap_hdg = _wrap_angle_rad(psi + turn_sign * math.radians(18.0))
                            agent.submit_hsa(
                                heading_rad=cap_hdg,
                                speed=235.0,
                                speed_reference=SpeedReference.TRUE_AIRSPEED,
                                altitude_m=float(params.get("combat_altitude_m", meta["initial_altitude_m"])),
                                altitude_reference=AltitudeReference.MSL,
                            )
                        else:
                            des_bank = turn_sign * math.radians(52.0)
                            p_cmd = max(-2.6, min(2.6, 2.2 * _wrap_angle_rad(des_bank - phi)))
                            nz_cmd = 2.6 if tas > 205.0 else 1.2
                            agent.submit(Level.ACCELERATION, load_factor_g=nz_cmd, roll_rate_rad_s=p_cmd, throttle=1.0)

                # WEZ-Validated Fox-2 Launch Gate (AIM-9X / R-73 / PL-10) & 20/30mm Internal Gun Tracking Bursts
                weapon_store = str(params.get("wvr_weapon_store") or params.get("weapon_store") or "")
                wvr_shots_key = "wvr_shots" if st.get("wvr_engaged") else "shots"
                max_shots = int(params.get("wvr_max_shots", 2)) if st.get("wvr_engaged") else int(params.get("max_shots", 4))
                engage_range = min(6500.0, float(params.get("wvr_engage_range_m", 5600.0 if st.get("wvr_engaged") else params.get("engage_range_m", 5200.0))))
                if tgt is not None:
                    dn, de = _ne_offset_m(float(own.latitude_rad), float(own.longitude_rad), tgt["lat"], tgt["lon"])
                    dd = alt - tgt["alt"]
                    dmag = max(1.0, math.sqrt(dn * dn + de * de + dd * dd))
                    bx, _, _ = _ned_to_body(phi, theta, psi, dn / dmag, de / dmag, dd / dmag)
                    off_bore = math.acos(max(-1.0, min(1.0, bx)))
                    # Compute target aspect (dot of LOS with target velocity: +1 = chasing target tail, -1 = pure head-on)
                    tvx, tvy, tvz = tgt["vel"]
                    tv_mag = max(1.0, math.sqrt(tvx * tvx + tvy * tvy + tvz * tvz))
                    tail_aspect = (dn * tvx + de * tvy + dd * tvz) / (dmag * tv_mag)

                    # 20 mm / 30 mm internal gun burst inside 900 m & 7.5 deg lead cone
                    gun_name = st.get("gun_payload")
                    if (
                        gun_name is not None
                        and st.get("merged")
                        and 160.0 <= tgt["range_m"] <= 920.0
                        and off_bore <= math.radians(7.5)
                        and (now_s - float(st.get("last_gun_s", -99.0))) >= 2.2
                    ):
                        try:
                            agent.fire_gun(gun_name, rounds=45)
                            st["last_gun_s"] = now_s
                            self.log(f"{callsign} Guns ({gun_name}) burst at {tgt['range_m']:.0f}m (off={math.degrees(off_bore):.1f}deg)")
                        except Exception:
                            pass

                    # Fox-2 High-Pk WEZ gate: NEVER waste missiles on impossible <1100 m pure head-on crossing passes!
                    good_aspect = (tail_aspect > -0.25) or (tgt["range_m"] >= 1650.0)
                    min_fox2_rng = 850.0 if tail_aspect > 0.25 else 1350.0
                    if (
                        weapon_store
                        and tgt["kind"] in ("radar", "link")
                        and int(st.get(wvr_shots_key, 0)) < max_shots
                        and (now_s - float(st.get("last_shot_s", -99.0))) >= 4.5
                        and min_fox2_rng <= tgt["range_m"] <= engage_range
                        and good_aspect
                        and off_bore <= math.radians(46.0)
                    ):
                        st_idx = st.get("stores_payload")
                        if st_idx is not None and agent.payloads[st_idx].state == PayloadState.OPERATE:
                            tid = (
                                agent.designate(r_idx, tgt["trk"].id)
                                if tgt["kind"] == "radar" and r_idx is not None
                                else agent.designate_link(tgt["lt"].source, tgt["lt"].payload, tgt["lt"].track)
                            )
                            if tid:
                                try:
                                    agent.strike(store=weapon_store, quantity=1, target=tid, consent=False)
                                    st[wvr_shots_key] = int(st.get(wvr_shots_key, 0)) + 1
                                    st["last_shot_s"] = now_s
                                    self.log(
                                        f"{callsign} Fox-2 ({weapon_store}) via {tgt['kind']} at {tgt['range_m']:.0f}m (off={math.degrees(off_bore):.0f}deg)"
                                    )
                                except Exception:
                                    pass
            except Exception:
                pass
            return

        # 6. BVR Tactical AI (target sorting -> supersonic lofted Fox-3 -> 48 deg F-pole crank -> bounded MAR notch -> recommit -> WVR)
        if beh == "bvr_patrol":
            try:
                own = agent.ownship()
                psi = float(own.euler_rad[2])
                alt = float(own.altitude_msl_m)
                r_idx = st.get("radar_payload")
                is_ew = bool(params.get("jamming_support", False))

                friendlies = _build_friendly_positions(agent, own, now_s, max_age_s=6.0)
                bandits = []
                incoming_missiles = []
                if r_idx is not None and st.get("radar_ready"):
                    for trk in agent.amti_tracks(r_idx):
                        assert getattr(trk, "truth", 0) == 0, "Agent track leaked referee truth!"
                        vx, vy, vz = float(trk.velocity_ned_ms[0]), float(trk.velocity_ned_ms[1]), float(trk.velocity_ned_ms[2])
                        t_spd = math.sqrt(vx * vx + vy * vy + vz * vz)
                        dn, de = _ne_offset_m(float(own.latitude_rad), float(own.longitude_rad), float(trk.latitude_rad), float(trk.longitude_rad))
                        rng_m = float(trk.range_m)
                        brg = math.atan2(de, dn)
                        if t_spd > 460.0:
                            # Separate in-flight supersonic missiles from fighter bandits!
                            closing = -(dn * vx + de * vy) / max(math.hypot(dn, de), 1.0)
                            if closing > 200.0 and rng_m < 22000.0:
                                incoming_missiles.append({"range_m": rng_m, "brg": brg})
                            continue
                        if t_spd < 65.0:
                            # Ignore slow chaff/clutter returns
                            continue
                        if _is_near_friendly(float(trk.latitude_rad), float(trk.longitude_rad), float(trk.height_m), friendlies, 3000.0):
                            continue
                        bandits.append({
                            "kind": "radar",
                            "trk": trk,
                            "range_m": rng_m,
                            "brg": brg,
                            "ata": _wrap_angle_rad(brg - psi),
                            "alt_m": float(trk.height_m),
                            "lat": float(trk.latitude_rad),
                            "lon": float(trk.longitude_rad),
                            "vel": (vx, vy, vz),
                        })
                for lt in agent.link_tracks():
                    assert getattr(lt, "truth", 0) == 0, "Agent link track leaked referee truth!"
                    if now_s - float(lt.received_s) > 8.0 or now_s - float(lt.time_s) > 6.5:
                        continue
                    vx, vy, vz = float(lt.velocity_ned_ms[0]), float(lt.velocity_ned_ms[1]), float(lt.velocity_ned_ms[2])
                    l_spd = math.sqrt(vx * vx + vy * vy + vz * vz)
                    if l_spd > 460.0 or l_spd < 65.0:
                        continue
                    dt_l = max(0.0, min(5.0, now_s - float(lt.time_s)))
                    c_la = max(math.cos(float(lt.latitude_rad)), 1e-6)
                    lla = float(lt.latitude_rad) + (vx * dt_l) / _EARTH_MEAN_R
                    llo = float(lt.longitude_rad) + (vy * dt_l) / (_EARTH_MEAN_R * c_la)
                    lalt = float(lt.height_m) - vz * dt_l
                    if _is_near_friendly(lla, llo, lalt, friendlies, 3000.0):
                        continue
                    if any(math.hypot(*_ne_offset_m(b["lat"], b["lon"], lla, llo)) < 2500.0 for b in bandits):
                        continue
                    dn, de = _ne_offset_m(float(own.latitude_rad), float(own.longitude_rad), lla, llo)
                    rng_m = math.sqrt(dn * dn + de * de + (lalt - alt) ** 2)
                    brg = math.atan2(de, dn)
                    bandits.append({
                        "kind": "link",
                        "lt": lt,
                        "range_m": rng_m,
                        "brg": brg,
                        "ata": _wrap_angle_rad(brg - psi),
                        "alt_m": lalt,
                        "lat": lla,
                        "lon": llo,
                        "vel": (vx, vy, vz),
                    })

                rwr_spike = False
                rwr_seeker = False
                threat_brg: float | None = None
                for e_idx in st.get("esm_payloads", ()):
                    for c in agent.contacts(e_idx):
                        assert getattr(c, "truth", 0) == 0, "Agent ESM contact leaked referee truth!"
                        if c.mode == EmitterMode.SEEKER:
                            rwr_seeker = True
                            rwr_spike = True
                            threat_brg = _wrap_angle_rad(psi + float(c.azimuth_rad))
                        elif c.warning or c.mode in (EmitterMode.LOCK, EmitterMode.ILLUMINATION):
                            rwr_spike = True
                            if threat_brg is None:
                                threat_brg = _wrap_angle_rad(psi + float(c.azimuth_rad))

                if is_ew:
                    # Real Stand-Off Jamming (SOJ) North-South racetrack orbit ~48 km behind the front line
                    anchor_lat = math.radians(float(params.get("orbit_lat_deg", meta["initial_latitude_deg"])))
                    anchor_lon = math.radians(float(params.get("orbit_lon_deg", meta["initial_longitude_deg"])))
                    dn_a, de_a = _ne_offset_m(anchor_lat, anchor_lon, float(own.latitude_rad), float(own.longitude_rad))
                    leg_dir = float(st.get("ew_leg_dir", 1.0))
                    if dn_a > 9000.0:
                        leg_dir = -1.0
                    elif dn_a < -9000.0:
                        leg_dir = 1.0
                    st["ew_leg_dir"] = leg_dir
                    # Gentle east/west corridor correction to hold anchor_lon while orbiting N-S
                    tgt_n = leg_dir * 12000.0 - dn_a
                    tgt_e = -de_a
                    orb_hdg = math.atan2(tgt_e, tgt_n)
                    agent.submit_hsa(
                        heading_rad=_wrap_angle_rad(orb_hdg),
                        speed=float(params.get("patrol_speed_ms", 255.0)),
                        speed_reference=SpeedReference.TRUE_AIRSPEED,
                        altitude_m=float(params.get("patrol_altitude_m", 9800.0)),
                        altitude_reference=AltitudeReference.MSL,
                    )
                    if (rwr_seeker or incoming_missiles) and (now_s - float(st.get("last_cm_s", -99.0))) >= 1.8:
                        if self._safe_dispense(agent, "chaff", allow_fallback=True) is not None:
                            st["last_cm_s"] = now_s
                            st["cm_dispensed"] = int(st.get("cm_dispensed", 0)) + 1
                    return

                bandits.sort(key=lambda b: b["range_m"])
                nearest = bandits[0] if bandits else None

                # Transition cleanly into 3-D WVR dogfight if any fresh fighter bandit closes inside 10.5 km!
                if nearest is not None and nearest["range_m"] < 10500.0 and (
                    nearest["kind"] == "radar" or nearest["range_m"] < 8000.0
                ):
                    st["wvr_engaged"] = True
                    st["merged"] = nearest["range_m"] < 2500.0
                    st["acm_radar_set"] = False
                    self.log(f"{callsign} transitioning BVR -> WVR ACM at {nearest['range_m']/1000.0:.1f}km")
                    return

                # Target sorting across flight pairs: Lead (-1) takes Northern/nearest, Wingman (-2) takes Southern/2nd
                sorted_lat = sorted(bandits, key=lambda b: b["lat"], reverse=True)
                if len(sorted_lat) >= 2 and callsign.endswith("-2"):
                    assigned = sorted_lat[-1]
                elif sorted_lat:
                    assigned = sorted_lat[0]
                else:
                    assigned = None

                mar_m = float(params.get("mar_range_m", 24000.0))
                crank_mag_rad = math.radians(max(38.0, min(56.0, abs(float(params.get("crank_deg", 48.0))))))
                crank_sign = float(st.get("crank_sign", 1.0))

                # Bounded tactical state machine: commit -> crank (post-launch) -> smart defensive notch -> recommit!
                phase = str(st.get("bvr_phase", "commit"))
                notch_cd_until = float(st.get("notch_cooldown_until", 0.0))
                missile_threat = rwr_seeker or bool(incoming_missiles)
                if missile_threat and now_s >= notch_cd_until:
                    if phase != "notch":
                        st["bvr_phase"] = "notch"
                        st["bvr_phase_until"] = now_s + 9.5
                        st["notch_cooldown_until"] = now_s + 22.0
                        st["notch_count"] = int(st.get("notch_count", 0)) + 1
                        phase = "notch"
                        self.log(f"{callsign} defensive notch + chaff against incoming Fox-3")
                elif phase == "crank" and nearest is not None and nearest["range_m"] < mar_m and now_s >= notch_cd_until and st["shots"] >= 2:
                    st["bvr_phase"] = "notch"
                    st["bvr_phase_until"] = now_s + 8.5
                    st["notch_cooldown_until"] = now_s + 22.0
                    phase = "notch"
                elif phase in ("crank", "notch") and now_s >= float(st.get("bvr_phase_until", 0.0)):
                    st["bvr_phase"] = "commit"
                    phase = "commit"

                if phase == "notch":
                    base_brg = (
                        incoming_missiles[0]["brg"] if incoming_missiles
                        else (threat_brg if threat_brg is not None else (
                            nearest["brg"] if nearest is not None
                            else math.radians(float(params.get("patrol_heading_deg", meta["initial_heading_deg"])))
                        ))
                    )
                    notch_hdg = _wrap_angle_rad(base_brg + crank_sign * math.radians(98.0))
                    notch_alt = max(6800.0, alt - 1400.0)
                    agent.submit_hsa(
                        heading_rad=notch_hdg,
                        speed=350.0,
                        speed_reference=SpeedReference.TRUE_AIRSPEED,
                        altitude_m=notch_alt,
                        altitude_reference=AltitudeReference.MSL,
                    )
                    if (now_s - float(st.get("last_cm_s", -99.0))) >= 2.2:
                        if self._safe_dispense(agent, "chaff", allow_fallback=True) is not None:
                            st["last_cm_s"] = now_s
                            st["cm_dispensed"] = int(st.get("cm_dispensed", 0)) + 1
                elif phase == "crank" and assigned is not None:
                    crank_hdg = _wrap_angle_rad(assigned["brg"] + crank_sign * crank_mag_rad)
                    crank_alt = max(10200.0, min(13200.0, assigned["alt_m"] + 500.0))
                    agent.submit_hsa(
                        heading_rad=crank_hdg,
                        speed=345.0,
                        speed_reference=SpeedReference.TRUE_AIRSPEED,
                        altitude_m=crank_alt,
                        altitude_reference=AltitudeReference.MSL,
                    )
                    des_az = max(-math.radians(50.0), min(math.radians(50.0), assigned["ata"]))
                    if r_idx is not None and st.get("radar_ready") and abs(des_az - float(st.get("last_radar_az", 0.0))) > math.radians(10.0):
                        agent.amti_search(
                            r_idx,
                            AmtiMode.TRACK_WHILE_SCAN,
                            azimuth_centre_rad=des_az,
                            azimuth_half_width_rad=math.radians(38.0),
                            bars=4,
                            range_scale_m=150000.0,
                        )
                        st["last_radar_az"] = des_az
                elif assigned is not None:
                    # Commit hot supersonic with altitude advantage (and brief climb loft just prior to Fox-3 launch)
                    des_alt = max(10800.0, min(13600.0, assigned["alt_m"] + 750.0))
                    agent.submit_hsa(
                        heading_rad=_wrap_angle_rad(assigned["brg"]),
                        speed=355.0,
                        speed_reference=SpeedReference.TRUE_AIRSPEED,
                        altitude_m=des_alt,
                        altitude_reference=AltitudeReference.MSL,
                    )
                    if r_idx is not None and st.get("radar_ready") and abs(float(st.get("last_radar_az", 0.0))) > math.radians(10.0):
                        agent.amti_search(
                            r_idx,
                            AmtiMode.TRACK_WHILE_SCAN,
                            azimuth_centre_rad=0.0,
                            azimuth_half_width_rad=math.radians(42.0),
                            bars=4,
                            range_scale_m=150000.0,
                        )
                        st["last_radar_az"] = 0.0

                # Realistic Fox-3 R_pi & NEZ launch discipline (opening shot <= 48 km, follow-up NEZ <= 34 km!)
                engage_range = float(params.get("engage_range_m", 48000.0))
                weapon_store = str(params.get("weapon_store", "") or "")
                max_shots = int(params.get("max_shots", 4))
                shot_interval_s = float(params.get("shot_interval_s", 14.0))
                eff_max_range = engage_range if st["shots"] == 0 else min(engage_range, 36000.0)
                if (
                    engage_range > 0.0
                    and weapon_store
                    and assigned is not None
                    and phase != "notch"
                    and st["shots"] < max_shots
                    and (now_s - float(st.get("last_shot_s", -99.0))) >= shot_interval_s
                ):
                    if 9000.0 < assigned["range_m"] <= eff_max_range and abs(assigned["ata"]) <= math.radians(42.0):
                        st_idx = st.get("stores_payload")
                        if st_idx is not None and agent.payloads[st_idx].state == PayloadState.OPERATE:
                            tid = (
                                agent.designate(r_idx, assigned["trk"].id)
                                if assigned["kind"] == "radar" and r_idx is not None
                                else agent.designate_link(assigned["lt"].source, assigned["lt"].payload, assigned["lt"].track)
                            )
                            if tid:
                                agent.strike(store=weapon_store, quantity=1, target=tid, consent=False)
                                st["shots"] += 1
                                st["last_shot_s"] = now_s
                                st["bvr_phase"] = "crank"
                                st["bvr_phase_until"] = now_s + 11.0
                                st["crank_sign"] = -crank_sign
                                st["crank_count"] = int(st.get("crank_count", 0)) + 1
                                self.log(
                                    f"{callsign} Fox-3 ({weapon_store}) via {assigned['kind']} at {assigned['range_m']/1000.0:.1f}km"
                                )
            except Exception:
                pass

    # ------------------------------------------------------------------
    # Stepping, live carrier export, and interactive commands
    # ------------------------------------------------------------------
    def step(self, steps: int = 1) -> dict[str, Any]:
        """Advance native physics by `steps` world ticks, invoking behaviors & `on_step(sim, t, dt)`."""
        if not self._started or self._world is None:
            raise RuntimeError("LiveSimulation is not started")

        remaining = max(1, int(steps))
        while remaining > 0 and not self._stop_requested:
            now_s = float(self._world.time)
            live_ids = set(self._referee.vehicles()) if self._referee is not None else None
            for cat in self._pending_catapults:
                if not cat["fired"] and now_s >= cat["fire_delay_s"]:
                    if live_ids is None or cat["vehicle_id"] in live_ids:
                        try:
                            self._world.fire_carrier_catapult(cat["vehicle_id"])
                        except Exception:
                            pass
                    cat["fired"] = True

            high_rate = False
            for cs, ag in self._agents.items():
                if live_ids is not None and self._vehicle_ids.get(cs) not in live_ids:
                    continue
                beh_name = self._agent_meta[cs]["behavior"]
                st_cur = self._behavior_state.get(cs) or {}
                if (
                    beh_name in ("runway_landing", "runway_takeoff")
                    or st_cur.get("cat_hold_mode")
                    or st_cur.get("stobar_actuator_mode")
                ):
                    high_rate = True
                self._step_behavior(cs, ag, now_s)

            sub_max = 2 if high_rate else 4
            batch = min(sub_max, remaining)
            t_before = now_s
            self._world.step(batch)
            t_after = float(self._world.time)
            dt_step = max(0.0, t_after - t_before)

            if self._on_step_hook is not None:
                self._on_step_hook(self, t_after, dt_step)

            self._record_carrier_snapshot(force=False)
            remaining -= batch

        return self.status()

    def handle_command(self, cmd: Mapping[str, Any]) -> dict[str, Any]:
        """Execute a live runtime interaction command and forward custom actions to `on_command(sim, cmd)`."""
        if not isinstance(cmd, Mapping):
            return {"ok": False, "error": "command must be a JSON object"}
        action = str(cmd.get("command") or cmd.get("cmd") or "").strip().lower()
        entity = str(cmd.get("entity") or cmd.get("callsign") or "").strip()
        params = dict(cmd.get("params") or {}) if isinstance(cmd.get("params"), Mapping) else {}

        result: dict[str, Any] = {"ok": True, "command": action, "entity": entity, "sim_time": self.time}
        handled_builtin = False

        if action == "set_environment":
            self.set_environment(**params)
            handled_builtin = True
        elif action == "set_wind":
            self.set_wind(
                float(params.get("direction_deg", self._env_cache.get("wind_direction_deg", 0.0))),
                float(params.get("speed_ms", self._env_cache.get("wind_speed_ms", 0.0))),
                float(params.get("gust_ms", 0.0)),
                float(params.get("turbulence", 0.0)),
            )
            handled_builtin = True
        elif action == "focus" and entity:
            self.focus_camera(entity)
            handled_builtin = True
        elif action in ("fire_catapult", "launch_catapult") and entity:
            result["fired"] = self.fire_catapult(entity)
            handled_builtin = True
        elif action == "release_arrestment" and entity:
            result["released"] = self.release_arrestment(entity)
            handled_builtin = True
        elif action == "set_hook" and entity:
            result["hook_set"] = self.set_carrier_hook(
                entity,
                deploy=bool(params.get("deploy", True)),
                immediate=bool(params.get("immediate", False)),
            )
            handled_builtin = True
        elif action == "dispense" and entity and entity in self._agents:
            self.dispense(entity, str(params.get("kind", "chaff")))
            handled_builtin = True
        elif action == "hsa" and entity and entity in self._agents:
            self.command_hsa(
                entity,
                heading_deg=params.get("heading_deg"),
                speed_ms=params.get("speed_ms"),
                altitude_m=params.get("altitude_m"),
            )
            handled_builtin = True
        elif action == "submit_behavior" and entity and entity in self._agent_meta:
            beh = str(params.pop("behavior", "hsa"))
            self.submit_behavior(entity, beh, **params)
            handled_builtin = True
        elif action == "breakaway" and entity and entity in self._behavior_state:
            self._behavior_state[entity]["refuel_phase"] = "disconnect"
            self._behavior_state[entity]["int_along"] = 0.0
            self.log(f"breakaway commanded for {entity}")
            handled_builtin = True
        elif action == "stop":
            self.stop("stopped_by_command")
            handled_builtin = True

        # Always let scenario's own on_command hook respond to scenario-specific commands
        if self._on_command_hook is not None:
            hook_cmd = {
                "command": action,
                "cmd": action,
                "entity": entity,
                "params": params,
                "raw": dict(cmd),
            }
            hook_out = self._on_command_hook(self, hook_cmd)
            if hook_out is not None:
                result["hook_result"] = hook_out
                handled_builtin = True

        if not handled_builtin:
            result["ok"] = False
            result["error"] = f"unhandled live command: {action!r}"
        return result

    def _build_carrier_frame(self) -> dict[str, Any] | None:
        if self._world is None or not self._carrier_ids:
            return None
        carriers = self._world.carriers()
        if not carriers:
            return None
        c_rows = []
        o_rows = []
        for cst in carriers:
            raw_vel_ned = getattr(cst, "velocity_ned_ms", None)
            if (
                raw_vel_ned is not None
                and len(raw_vel_ned) == 3
                and all(math.isfinite(float(v)) for v in raw_vel_ned)
            ):
                vel_ned_ms = [float(raw_vel_ned[0]), float(raw_vel_ned[1]), float(raw_vel_ned[2])]
            else:
                hdg_rad = float(cst.steady_heading_rad)
                spd_ms = float(cst.steady_speed_ms)
                vel_ned_ms = [spd_ms * math.cos(hdg_rad), spd_ms * math.sin(hdg_rad), 0.0]
            hdg_rad = float(cst.steady_heading_rad)
            spd_ms = float(cst.steady_speed_ms)
            env_state = getattr(self, "_env", None)
            amb_w_spd = float(getattr(env_state, "wind_speed_ms", 0.0) or 0.0) if env_state is not None else 0.0
            amb_w_deg = float(getattr(env_state, "wind_direction_deg", 0.0) or 0.0) if env_state is not None else 0.0
            w_from_rad = math.radians(amb_w_deg)
            amb_n = -amb_w_spd * math.cos(w_from_rad)
            amb_e = -amb_w_spd * math.sin(w_from_rad)
            wod_n = amb_n - vel_ned_ms[0]
            wod_e = amb_e - vel_ned_ms[1]
            c_h, s_h = math.cos(hdg_rad), math.sin(hdg_rad)
            wod_head = -(wod_n * c_h + wod_e * s_h)
            wod_cross = -(-wod_n * s_h + wod_e * c_h)
            c_rows.append(
                {
                    "id": int(cst.id),
                    "name": str(cst.name),
                    "lat_rad": float(cst.latitude_rad),
                    "lon_rad": float(cst.longitude_rad),
                    "alt_m": float(cst.altitude_msl_m),
                    "roll_rad": float(cst.roll_rad),
                    "pitch_rad": float(cst.pitch_rad),
                    "yaw_rad": float(cst.yaw_rad),
                    "steady_heading_rad": hdg_rad,
                    "speed_ms": spd_ms,
                    "vel_ned_ms": vel_ned_ms,
                    "sea_state": int(cst.sea_state),
                    "significant_wave_height_m": float(getattr(cst, "significant_wave_height_m", 0.0)),
                    "foul_deck": bool(getattr(cst, "foul_deck", False)),
                    "wind_speed_ms": amb_w_spd,
                    "wind_from_deg": amb_w_deg,
                    "wod_head_ms": wod_head,
                    "wod_cross_ms": wod_cross,
                    "deck_height_msl_m": float(cst.deck_height_msl_m),
                    "angled_deck_deg": float(cst.angled_deck_deg),
                    "pos_ecef": [float(v) for v in cst.position_ecef],
                    "rot_ship_to_ecef": [float(v) for v in cst.rotation_ship_to_ecef],
                }
            )
            ov = self._world.carrier_overlay(cst.id)
            if ov is not None:
                o_rows.append(
                    {
                        "carrier_id": int(ov.carrier_id),
                        "meatball": float(ov.meatball_norm),
                        "wave_off": bool(ov.wave_off_lights),
                        "cut": bool(ov.cut_lights),
                        "wire_engaged": [bool(x) for x in ov.wire_engaged],
                        "wire_hook_local": [[float(c) for c in pt] for pt in ov.wire_hook_ship_local],
                        "wire_tension_n": [float(x) for x in ov.wire_tension_n],
                        "cat_firing": [bool(x) for x in ov.catapult_firing],
                        "cat_progress": [float(x) for x in ov.catapult_shuttle_progress],
                    }
                )
        hooks = []
        for cs, vid in self._vehicle_ids.items():
            tel = self._world.carrier_deck_telemetry(vid)
            if tel is not None:
                hooks.append({"slot": int(self._vehicle_slots[cs]), "deployed": float(tel.hook_deployed01)})
        return {"t": float(self._world.time), "carriers": c_rows, "overlays": o_rows, "hooks": hooks}

    def _record_carrier_snapshot(self, *, force: bool = False) -> None:
        if self._world is None or not self._carrier_ids:
            return
        if self._record_path is None and self._live_carriers_path is None:
            return
        now_s = float(self._world.time)
        need_rec = (self._record_path is not None) and (
            force or (now_s - self._last_carrier_record_s) >= max(0.02, self._record_interval_s)
        )
        need_live_write = (self._live_carriers_path is not None) and (
            force or (now_s - self._last_live_carrier_write_s) >= 0.033
        )
        need_live_sample = (self._live_carriers_path is not None) and (
            force or need_live_write or (now_s - self._last_live_carrier_sample_s) >= 0.025
        )
        if not need_rec and not need_live_sample and not need_live_write:
            return
        frame = self._build_carrier_frame()
        if frame is None:
            return
        if need_rec:
            self._carrier_frames.append(frame)
            self._last_carrier_record_s = now_s
        if need_live_sample and self._live_carriers_path is not None:
            self._last_live_carrier_sample_s = now_s
            if self._live_carrier_ring:
                last_t = float(self._live_carrier_ring[-1].get("t", 0.0))
                if now_s + 0.5 < last_t:
                    self._live_carrier_ring.clear()
                    self._live_carrier_ring.append(frame)
                elif now_s > last_t + 1e-6:
                    self._live_carrier_ring.append(frame)
                elif abs(now_s - last_t) <= 1e-6:
                    self._live_carrier_ring[-1] = frame
            else:
                self._live_carrier_ring.append(frame)
        if need_live_write and self._live_carriers_path is not None and self._live_carrier_ring:
            try:
                _atomic_write_text(
                    self._live_carriers_path,
                    json.dumps({"schema": "fsim.carriers.v1", "frames": list(self._live_carrier_ring)}),
                )
                self._last_live_carrier_write_s = now_s
            except OSError:
                pass

    def status(self) -> dict[str, Any]:
        """Structured live telemetry snapshot (referee-level summary for Viewer/MCP status)."""
        if self._world is None or self._referee is None:
            return {
                "scenario_id": self.scenario_id,
                "title": self.meta.get("title", self.scenario_id),
                "ipc_name": self.ipc_name,
                "seed": self.seed,
                "sim_time": 0.0,
                "published": False,
                "recording": False,
                "empty_globe": True,
                "entity_count": 0,
                "carrier_count": 0,
                "entities": [],
                "carriers": [],
                "events": list(self._events[-16:]),
            }
        live_ids = set(self._referee.vehicles())
        entities = []
        for cs, vid in self._vehicle_ids.items():
            alive = vid in live_ids
            entry: dict[str, Any] = {
                "callsign": cs,
                "id": vid,
                "side": self._agent_meta[cs]["side"],
                "type": self._agent_meta[cs]["type"],
                "alive": alive,
            }
            if alive:
                st = self._referee.state(vid)
                entry.update(
                    {
                        "latitude_deg": math.degrees(st.latitude_rad),
                        "longitude_deg": math.degrees(st.longitude_rad),
                        "altitude_msl_m": float(st.altitude_msl_m),
                        "airspeed_ms": float(st.airspeed_true_ms),
                        "fuel_kg": float(st.fuel_kg),
                        "on_ground": bool(st.on_ground),
                        "crashed": bool(st.crashed),
                    }
                )
            entities.append(entry)
        carriers = [
            {
                "id": int(c.id),
                "name": str(c.name),
                "latitude_deg": math.degrees(c.latitude_rad),
                "longitude_deg": math.degrees(c.longitude_rad),
                "heading_deg": math.degrees(c.yaw_rad) % 360.0,
                "speed_ms": float(c.steady_speed_ms),
                "sea_state": int(c.sea_state),
            }
            for c in self._world.carriers()
        ]
        weapons = self._referee.weapons()
        hits = sum(1 for w in weapons if getattr(w, "end_reason", "") in ("hit", "proximity_detonation", "impact"))
        empty_globe = (len(entities) == 0 and len(carriers) == 0)
        return {
            "scenario_id": self.scenario_id,
            "title": self.meta.get("title", self.scenario_id),
            "ipc_name": self.ipc_name,
            "seed": self.seed,
            "sim_time": float(self._world.time),
            "published": bool(self._world.published),
            "recording": bool(self._world.recording),
            "empty_globe": empty_globe,
            "entity_count": len(entities),
            "carrier_count": len(carriers),
            "record_path": str(self._record_path) if self._record_path else None,
            "weapons_released": len(weapons),
            "weapon_hits": hits,
            "entities": entities,
            "carriers": carriers,
            "events": list(self._events[-16:]),
        }

    def close(self) -> dict[str, Any]:
        """Finalize recording, flush `.carriers.json` + `.run.json` child metadata, and release `World`."""
        if self._closed:
            return {}
        final_status = self.status()
        duration_s = float(final_status.get("sim_time", 0.0))

        carriers_sidecar_path: Path | None = None
        if self._world is not None:
            self._record_carrier_snapshot(force=True)
            if self._record_path is not None and self._carrier_frames:
                carriers_sidecar_path = self._record_path.with_suffix(".carriers.json")
                try:
                    _atomic_write_text(
                        carriers_sidecar_path,
                        json.dumps({"schema": "fsim.carriers.v1", "frames": self._carrier_frames}),
                    )
                except OSError:
                    carriers_sidecar_path = None
        # Release Agent and Referee handles before closing the Range World so the native
        # World destructor runs deterministically, flushing .fsrec/sidecars and removing IPC.
        for ag in self._agents.values():
            ag_w = getattr(ag, "_world", None)
            if ag_w is not None and hasattr(ag_w, "close"):
                ag_w.close()
        self._agents.clear()
        self._referee = None
        self._setup_vehicles.clear()
        if self._world is not None:
            if hasattr(self._world, "_agents"):
                self._world._agents.clear()
            self._world.close()
            self._world = None
        if self._setup_world is not None:
            if hasattr(self._setup_world, "_agents"):
                self._setup_world._agents.clear()
            self._setup_world.close()
            self._setup_world = None

        # Write child run provenance metadata `<run_id>.run.json` strictly alongside `<run_id>.fsrec`
        if self._record_path is not None and self._record_path.is_file():
            run_id = self._record_path.stem
            sidecars: dict[str, str] = {}
            if carriers_sidecar_path is not None and carriers_sidecar_path.is_file():
                sidecars["carriers"] = str(carriers_sidecar_path)
            for tag, ext in (("tact", ".tact"), ("vfx", ".vfx"), ("debris", ".debris"), ("m15", ".m15")):
                cand = Path(str(self._record_path) + ext)
                if cand.is_file():
                    sidecars[tag] = str(cand)
            run_meta = {
                "schema": SCENARIO_RUN_SCHEMA,
                "scenario_id": self.scenario_id,
                "run_id": run_id,
                "created_at": self._created_at,
                "seed": self.seed,
                "duration_s": round(duration_s, 3),
                "script_sha256": self._script_sha256,
                "fsrec_path": str(self._record_path),
                "title": str(self.meta.get("title", self.scenario_id)),
                "origin_lat": float(self.meta.get("origin_lat", 37.6)),
                "origin_lon": float(self.meta.get("origin_lon", -122.4)),
                "local_solar_hour": float(self.meta.get("local_solar_hour", 14.2)),
                "weather": str(self.meta.get("weather", "few")),
                "sea_state": int(self.meta.get("sea_state", 3)),
                "default_view": str(self.meta.get("default_view", "realistic")),
                "sidecars": sidecars,
                "summary": {
                    "weapons_released": final_status.get("weapons_released", 0),
                    "weapon_hits": final_status.get("weapon_hits", 0),
                    "carrier_count": len(final_status.get("carriers", ())),
                    "entity_count": len(final_status.get("entities", ())),
                },
            }
            run_json_path = self._record_path.with_suffix(".run.json")
            _atomic_write_text(run_json_path, json.dumps(run_meta, ensure_ascii=False, indent=2))
            self._run_json_written = run_json_path
            final_status["run_json_path"] = str(run_json_path)

        self._referee = None
        self._agents.clear()
        self._setup_vehicles.clear()
        self._carrier_ids.clear()
        self._vehicle_ids.clear()
        self._vehicle_slots.clear()
        self._pending_catapults.clear()
        self._carrier_frames.clear()
        self._live_carrier_ring.clear()
        self._closed = True
        return final_status

    def __enter__(self) -> LiveSimulation:
        if not self._started:
            self.start()
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()


__all__ = [
    "ChildRunRecord",
    "DEFAULT_SCENARIO_META",
    "ENTRY_SCRIPT_CANDIDATES",
    "LiveScenarioDetail",
    "LiveScenarioRecord",
    "LiveSimulation",
    "SCENARIO_RUN_SCHEMA",
    "ScenarioStore",
    "ScenarioValidationResult",
    "VALID_SIDES",
    "VALID_VIEW_MODES",
    "VALID_WEATHER_PRESETS",
    "find_live_scenarios_dir",
    "make_blank_scenario_code",
    "parse_scenario_meta",
    "resolve_entry_script",
    "validate_scenario_code",
]
