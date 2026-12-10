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

# Douglas sea-state / Beaufort surface wind scale (0 = dead calm glassy sea, 0.0 m/s wind).
_SEA_STATE_WIND_TABLE: tuple[tuple[float, float, float], ...] = (
    (0.0, 0.0, 0.0),    # 0: calm / zero wind
    (2.5, 0.4, 0.02),   # 1: light air
    (5.5, 1.0, 0.05),   # 2: light breeze
    (8.5, 1.8, 0.08),   # 3: gentle-moderate breeze
    (12.5, 2.8, 0.13),  # 4: moderate-fresh breeze
    (17.5, 4.0, 0.18),  # 5: strong breeze
    (23.5, 5.5, 0.25),  # 6: near gale
)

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


class LiveSimulation:
    """Real-time executable Python scenario runtime over native `fsim.World` + strict `fsim.Agent` handles.

    Passed as `sim` into `setup(sim)`, optional `on_start(sim)`, `on_step(sim, t, dt)`, and `on_command(sim, cmd)`.
    Contains only generic scenario-agnostic SDK infrastructure; all mission tactics, carrier launch/recovery
    orchestration, refueling directors, and flight controllers live inside each `scenarios/<id>/` package.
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
            "wind_gust_ms": 0.0,
            "turbulence": 0.0,
            "sea_state": float(self.meta.get("sea_state", 3)),
        }
        self._manual_wind_override: bool = False
        self._events: list[dict[str, Any]] = []
        self._last_engagement_serial: int = 0
        self._damaged_weapon_ids: set[int] = set()
        self._on_start_hook: Callable[..., Any] | None = None
        self._on_step_hook: Callable[..., Any] | None = None
        self._on_command_hook: Callable[..., Any] | None = None
        self.control_substeps: int = 2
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
    def wind_speed_ms(self) -> float:
        return float(self._env_cache.get("wind_speed_ms", 0.0))

    @property
    def sea_state(self) -> int:
        return int(round(self._env_cache.get("sea_state", 0.0)))

    @property
    def manual_wind_override(self) -> bool:
        return bool(self._manual_wind_override)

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
        workers: int = 0,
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
            workers=workers,
        )
        sim._setup_hook = getattr(module, "setup")
        sim._on_start_hook = getattr(module, "on_start", None)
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

        eff_terrain_offline = (
            False if os.environ.get("FSIM_TERRAIN_ONLINE") == "1" else self._terrain_offline
        )
        world_kwargs: dict[str, Any] = {
            "name": self.ipc_name,
            "dt": self._dt,
            "frame_skip": self._frame_skip,
            "seed": self.seed,
            "capacity": self._capacity,
            "publish": self._publish,
            "publish_interval_s": self._publish_interval_s,
            "terrain": self._terrain,
            "terrain_offline": eff_terrain_offline,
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

        # Initialize generic SDK behaviors (`none`, `hsa`, `orbit`, `actuator`, or native C++ behavior pass-through)
        for cs, agent in self._agents.items():
            self._init_behavior(cs, agent)

        if self._on_start_hook is not None:
            self._on_start_hook(self)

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
        if sea_state is not None:
            ss = max(0, min(6, int(round(float(sea_state)))))
            self._env_cache["sea_state"] = float(ss)
            if "wind_speed_ms" not in changes and (self._started or ss == 0):
                w_spd, w_gust, w_turb = _SEA_STATE_WIND_TABLE[ss]
                payload["wind_speed_ms"] = w_spd
                payload["wind_gust_ms"] = w_gust
                payload["turbulence"] = w_turb
        for k, v in changes.items():
            if v is not None:
                if k == "wind_from_deg":
                    payload["wind_direction_deg"] = float(v) % 360.0
                elif k == "local_solar_hour":
                    self._env_cache["local_solar_hour"] = float(v)
                else:
                    payload[k] = float(v)
        if "wind_speed_ms" in payload and payload["wind_speed_ms"] <= 1e-6:
            payload["wind_speed_ms"] = 0.0
            payload.setdefault("wind_gust_ms", 0.0)
            payload.setdefault("turbulence", 0.0)
        if payload:
            w.set_environment(**payload)
            self._env_cache.update(payload)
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

    def add_effect(self, effect: str, **params: Any) -> None:
        """Attach a native world-level environmental effect (e.g. ``wind_shear``, ``dryden_turbulence``)."""
        w = self._active_world()
        if w is None:
            raise RuntimeError("world is not open")
        w.add_effect(str(effect), **params)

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
        beh = str(behavior) if behavior is not None else "none"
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
            if has_carrier_deck:
                world.arm_carrier_catapult(v, cat_idx, end_spd)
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
            "carrier_key": c_key,
            "carrier_native_id": cid_for_ac,
            "deck_phase": phase,
            "catapult_index": int(catapult_index),
            "stobar_spot": int(stobar_spot),
            "fire_delay_s": float(fire_delay_s),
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
        from .world import AltitudeReference, Rejected, SpeedReference

        if not self.is_alive(callsign):
            return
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
            try:
                ag.submit_hsa(**kwargs)
            except Rejected:
                return

    def command_actuator(self, callsign: str, **fields: float) -> None:
        from .world import Level, Rejected

        if not self.is_alive(callsign):
            return
        try:
            self._agents[str(callsign)].submit(Level.ACTUATOR, **fields)
        except Rejected:
            return

    def dispense(self, callsign: str, kind: str = "chaff") -> bool:
        """Dispense a chaff or flare countermeasure via the Agent handle if inventory remains."""
        from .world import Rejected

        if not self.is_alive(callsign):
            return False
        ag = self._agents[str(callsign)]
        k = str(kind).lower()
        try:
            cm = ag.countermeasures()
            avail = int(getattr(cm, "chaff", 0) if k == "chaff" else getattr(cm, "flare", 0))
            if avail <= 0:
                return False
        except Exception:
            pass
        try:
            ag.dispense(k)
            return True
        except Rejected:
            return False

    def is_alive(self, callsign: str) -> bool:
        """Return True when `callsign` exists in the live simulation world and has not crashed."""
        if self._referee is None:
            return str(callsign) in self._vehicle_ids
        vid = self._vehicle_ids.get(str(callsign))
        if vid is None:
            return False
        if vid not in set(self._referee.vehicles()):
            return False
        try:
            st = self._referee.state(vid)
            if bool(getattr(st, "crashed", False)):
                return False
        except Exception:
            return False
        return True

    def agent_meta(self, callsign: str) -> dict[str, Any]:
        """Return a shallow copy of the spawn/setup metadata for `callsign`."""
        return dict(self._agent_meta[str(callsign)])

    def carrier_native_id(self, carrier_key_or_id: str | int) -> int:
        if isinstance(carrier_key_or_id, int):
            return int(carrier_key_or_id)
        return int(self._carrier_ids.get(str(carrier_key_or_id), 0))

    def carrier_deck_telemetry(self, callsign: str) -> Any:
        """Return native carrier-deck telemetry for `callsign`, or None if unavailable."""
        cs = str(callsign)
        if self._world is None or cs not in self._vehicle_ids:
            return None
        return self._world.carrier_deck_telemetry(self._vehicle_ids[cs])

    def command_orbit(
        self,
        callsign: str,
        *,
        latitude_deg: float,
        longitude_deg: float,
        altitude_m: float,
        radius_m: float = 10000.0,
        speed_ms: float = 180.0,
        clockwise: bool = True,
    ) -> None:
        from .world import PatternKind, Rejected, SpeedReference

        if not self.is_alive(callsign):
            return
        try:
            self._agents[str(callsign)].submit_pattern(
                pattern=PatternKind.ORBIT,
                latitude_rad=math.radians(float(latitude_deg)),
                longitude_rad=math.radians(float(longitude_deg)),
                altitude_m=float(altitude_m),
                radius_m=float(radius_m),
                clockwise=bool(clockwise),
                speed=float(speed_ms),
                speed_reference=SpeedReference.TRUE_AIRSPEED,
            )
        except Rejected:
            return

    def command_behavior(self, callsign: str, behavior_name: str, **params: float) -> None:
        """Submit a native C++ flight behavior directly through `callsign`'s Agent handle."""
        from .world import Rejected

        if not self.is_alive(callsign):
            return
        num_params = {k: float(v) for k, v in params.items() if isinstance(v, (int, float, bool))}
        try:
            self._agents[str(callsign)].submit_behavior(str(behavior_name), **num_params)
        except Rejected:
            return

    def fire_catapult(self, callsign: str) -> bool:
        """Immediately release holdback and fire the armed carrier catapult/STOBAR launch for `callsign`."""
        cs = str(callsign)
        if self._world is None or cs not in self._vehicle_ids:
            return False
        meta = self._agent_meta.get(cs, {})
        if not meta.get("has_carrier_deck", True):
            return False
        ok = bool(self._world.fire_carrier_catapult(self._vehicle_ids[cs]))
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
    # Generic SDK primitive behavior initialization (zero scenario logic)
    # ------------------------------------------------------------------
    def _init_behavior(self, callsign: str, agent: Any) -> None:
        from .world import AltitudeReference, Level, PatternKind, SpeedReference

        meta = self._agent_meta[callsign]
        beh = str(meta.get("behavior") or "none").strip()
        params = meta.get("behavior_params") or {}
        self._behavior_state[callsign] = {"initialized": True, "behavior": beh}
        if not beh or beh == "none":
            return

        try:
            if beh == "hsa":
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
            elif beh == "orbit":
                own = agent.ownship()
                lat_rad = math.radians(float(params.get("orbit_lat_deg", math.degrees(own.latitude_rad))))
                lon_rad = math.radians(float(params.get("orbit_lon_deg", math.degrees(own.longitude_rad))))
                agent.submit_pattern(
                    pattern=PatternKind.ORBIT,
                    latitude_rad=lat_rad,
                    longitude_rad=lon_rad,
                    altitude_m=float(params.get("orbit_altitude_m", meta["initial_altitude_m"])),
                    radius_m=float(params.get("orbit_radius_m", 12000.0)),
                    clockwise=bool(params.get("clockwise", True)),
                    speed=float(params.get("orbit_speed_ms", meta["initial_speed_ms"])),
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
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
            else:
                # Direct pass-through to native C++ Behavior (e.g. launch, recovery, transit, intercept)
                num_params = {k: float(v) for k, v in params.items() if isinstance(v, (int, float, bool))}
                agent.submit_behavior(beh, **num_params)
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Stepping, live carrier export, and interactive commands
    # ------------------------------------------------------------------
    def step(self, steps: int = 1, *, return_status: bool = True) -> dict[str, Any]:
        """Advance native physics by `steps` world ticks, invoking scenario `on_step(sim, t, dt)`."""
        if not self._started or self._world is None:
            raise RuntimeError("LiveSimulation is not started")

        sub_max = max(1, int(self.control_substeps))
        remaining = max(1, int(steps))
        while remaining > 0 and not self._stop_requested:
            t_before = float(self._world.time)
            batch = min(sub_max, remaining)
            self._world.step(batch)
            t_after = float(self._world.time)
            dt_step = max(0.0, t_after - t_before)

            if self._on_step_hook is not None:
                self._on_step_hook(self, t_after, dt_step)

            self._record_carrier_snapshot(force=False)
            remaining -= batch

        return self.status() if return_status else {}

    def handle_command(self, cmd: Mapping[str, Any]) -> dict[str, Any]:
        """Execute a live runtime interaction command and forward custom actions to `on_command(sim, cmd)`."""
        if not isinstance(cmd, Mapping):
            return {"ok": False, "error": "command must be a JSON object"}
        action = str(cmd.get("command") or cmd.get("cmd") or "").strip().lower()
        entity = str(cmd.get("entity") or cmd.get("callsign") or "").strip()
        params: dict[str, Any] = {}
        _META_KEYS = {"cmd", "command", "entity", "callsign", "params", "seq", "action", "sub_command", "target_cmd"}
        for k, v in cmd.items():
            if k not in _META_KEYS:
                params[k] = v
        if isinstance(cmd.get("params"), Mapping):
            params.update(cmd["params"])

        result: dict[str, Any] = {"ok": True, "command": action, "entity": entity, "sim_time": self.time}
        handled_builtin = False

        if action == "set_environment":
            if any(k in params for k in ("sea_state", "wind_speed_ms", "wind_direction_deg", "wind_from_deg", "wind_gust_ms", "turbulence")):
                self._manual_wind_override = True
                self._user_state["manual_wind_override"] = True
            self.set_environment(**params)
            result["wind_speed_ms"] = self.wind_speed_ms
            result["sea_state"] = self.sea_state
            handled_builtin = True
        elif action == "set_wind":
            self._manual_wind_override = True
            self._user_state["manual_wind_override"] = True
            self.set_wind(
                float(params.get("direction_deg", self._env_cache.get("wind_direction_deg", 0.0))),
                float(params.get("speed_ms", self._env_cache.get("wind_speed_ms", 0.0))),
                float(params.get("gust_ms", 0.0)),
                float(params.get("turbulence", 0.0)),
            )
            result["wind_speed_ms"] = self.wind_speed_ms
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
                "side_summary": {},
                "weapons_by_type": {},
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
        for ev in self._world.engagement_events(self._last_engagement_serial):
            serial = int(getattr(ev, "serial", 0))
            if serial > self._last_engagement_serial:
                self._last_engagement_serial = serial
            if getattr(ev, "kind", "") == "damage":
                ent_id = int(getattr(ev, "entity", 0))
                if ent_id > 0:
                    self._damaged_weapon_ids.add(ent_id)
        damaged_weapons = self._damaged_weapon_ids
        hits = 0
        weapons_by_type: dict[str, dict[str, int]] = {}
        for w in weapons:
            w_type = str(getattr(w, "store", "") or getattr(w, "type", "") or "unknown")
            bucket = weapons_by_type.setdefault(w_type, {"released": 0, "hits": 0, "in_flight": 0})
            bucket["released"] += 1
            end_state = str(getattr(w, "end", "") or getattr(w, "end_reason", "")).lower()
            if end_state == "in_flight":
                bucket["in_flight"] += 1
            is_hit = False
            holding_id = int(getattr(w, "holding", 0))
            miss_m = float(getattr(w, "miss_m", float("nan")))
            if int(getattr(w, "id", 0)) in damaged_weapons:
                is_hit = True
            elif (
                end_state in ("detonated", "hit", "proximity_detonation")
                and 0 < holding_id < 0x70000000
                and math.isfinite(miss_m)
                and miss_m <= 50.0
            ):
                is_hit = True
            if is_hit:
                hits += 1
                bucket["hits"] += 1
        side_summary: dict[str, dict[str, int]] = {}
        for ent in entities:
            side_key = str(ent.get("side") or "neutral").lower()
            s_row = side_summary.setdefault(side_key, {"total": 0, "alive": 0, "losses": 0})
            s_row["total"] += 1
            if ent.get("alive"):
                s_row["alive"] += 1
            else:
                s_row["losses"] += 1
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
            "side_summary": side_summary,
            "weapons_by_type": weapons_by_type,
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
