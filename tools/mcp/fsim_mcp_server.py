#!/usr/bin/env python3
"""Zero-dependency Model Context Protocol (MCP) JSON-RPC 2.0 server & live Viewer bridge
for Super-DDCCSS-WWorld.

Product architecture:
  - Live Python Scenario projects (`scenarios/<scenario_id>/main.py` preferred,
    falling back cleanly to legacy `scenario.py`, plus arbitrary helper modules
    such as `carriers/fleet.py`, `agents/airwing.py`, `weather.py`, `params.json`)
    are the single first-class product entry shared synchronously between humans
    (built-in / external Python editor) and AI agents (built-in Viewer MCP server
    at `http://127.0.0.1:19540/mcp` and this stdio MCP bridge).
  - Real-time calculation is the only first-class entity; replays are strictly
    child derivatives nested under `scenarios/<scenario_id>/runs/*.fsrec`.
    Standalone orphan replays without a parent Live Scenario are never exposed
    or accepted.
  - When `flightsim-viewer.exe` is open on `127.0.0.1:19540` (configurable via
    `FSIM_MCP_PORT` / `FSIM_MCP_URL`), this stdio server transparently proxies
    live scenario CRUD and live simulation/Viewer controls to the Viewer's
    built-in Streamable HTTP `/mcp` server so the Viewer UI updates immediately.
  - When headless (Viewer closed), this server operates directly on the exact
    same `scenarios/<scenario_id>/` filesystem store and runs bounded
    headless verification ticks when `scenario_run_live` is called.

Tools exposed (16):
  1.  scenario_list
  2.  scenario_get
  3.  scenario_create
  4.  scenario_update
  5.  scenario_delete
  6.  scenario_run_live
  7.  live_sim_control
  8.  scenario_replay_child_run
  9.  scenario_delete_child_run
  10. catalog_platforms
  11. catalog_carriers
  12. get_python_api_guide
  13. scenario_list_files
  14. scenario_read_file
  15. scenario_write_file
  16. scenario_delete_file

Transport:
  - Default: Standard MCP stdio JSON-RPC 2.0 (NDJSON + Content-Length framing).
  - Optional: `--http` Streamable HTTP (`POST /mcp`, `GET /api/status`, `POST /api/command`).
  - Pure Python 3.11+ standard library; zero third-party packages required.
"""

from __future__ import annotations

import argparse
import ast
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path, PureWindowsPath
import re
import shutil
import subprocess
import sys
import traceback
from typing import Any
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET

SERVER_NAME = "fsim-mcp-server"
SERVER_VERSION = "2.0.0"
DEFAULT_MCP_PORT = 19540
DEFAULT_PROTOCOL_VERSION = "2024-11-05"
SUPPORTED_PROTOCOL_VERSIONS = (
    "2025-06-18",
    "2025-03-26",
    "2024-11-05",
)

JSONRPC_PARSE_ERROR = -32700
JSONRPC_INVALID_REQUEST = -32600
JSONRPC_METHOD_NOT_FOUND = -32601
JSONRPC_INVALID_PARAMS = -32602
JSONRPC_INTERNAL_ERROR = -32603

_SCENARIO_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")
_RUN_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,95}$")
_ENTRY_CANDIDATES = ("main.py", "scenario.py")
_INVALID_PATH_CHARS_RE = re.compile(r'[<>:"|?*\x00-\x1f]')
_RESERVED_NAMES = frozenset({
    "runs", "con", "prn", "aux", "nul",
    *(f"com{i}" for i in range(1, 10)),
    *(f"lpt{i}" for i in range(1, 10)),
})
_VALID_WEATHER = frozenset({"clear", "few", "scattered", "broken", "overcast", "rain"})
_VALID_VIEW_MODES = frozenset({"realistic", "tacview"})

# Factual 35-aircraft primary roles and receiver aerial refueling hardware,
# synchronized 1:1 with src/simulation/mission_systems/refuel/AerialRefuel.cpp.
_PLATFORM_FACTS: dict[str, tuple[str, str]] = {
    "a10c": ("attack", "boom"),
    "b52h": ("bomber", "boom"),
    "c130j": ("airlift", "none"),
    "c172": ("civil", "none"),
    "c17a": ("airlift", "boom"),
    "cf2": ("uav_rotorcraft", "none"),
    "e3g": ("awacs", "boom"),
    "e7a": ("awacs", "boom"),
    "ea18g": ("electronic_warfare", "drogue"),
    "ec130h": ("electronic_warfare", "boom"),
    "f15c": ("fighter", "boom"),
    "f16c": ("fighter", "boom"),
    "f22a": ("fighter", "boom"),
    "f35a": ("fighter", "boom"),
    "fa18c": ("fighter", "drogue"),
    "gripen": ("fighter", "drogue"),
    "h6k": ("bomber", "none"),
    "iris": ("uav_rotorcraft", "none"),
    "j10a": ("fighter", "drogue"),
    "j20a": ("fighter", "drogue"),
    "kc135r": ("tanker", "none"),
    "kc46a": ("tanker", "boom"),
    "mig29a": ("fighter", "none"),
    "mirage2000": ("fighter", "drogue"),
    "rafale": ("fighter", "drogue"),
    "rc135w": ("isr_recon", "boom"),
    "rq4b": ("uav_isr", "none"),
    "skua": ("uav", "none"),
    "su25": ("attack", "none"),
    "su27s": ("fighter", "none"),
    "su57": ("fighter", "drogue"),
    "typhoon": ("fighter", "drogue"),
    "u2s": ("isr_recon", "none"),
    "uh1h": ("rotorcraft", "none"),
    "uh60": ("rotorcraft", "none"),
}

# Authoritative 6 operational USN & PLAN carrier presets synchronized 1:1 with include/fsim/Carrier.h.
_CARRIER_CATALOG: tuple[dict[str, Any], ...] = (
    {
        "id": "CV-16",
        "name": "PLAN Liaoning (CV-16)",
        "navy": "PLAN",
        "class_name": "Type 001",
        "launch_system": "stobar_ski_jump",
        "length_m": 304.5,
        "waterline_length_m": 270.0,
        "flight_deck_width_m": 75.0,
        "deck_height_msl_m": 17.5,
        "angled_deck_deg": -7.0,
        "catapult_count": 0,
        "catapult_stroke_m": 0.0,
        "max_launch_energy_mj": 0.0,
        "stobar_spot_count": 3,
        "ski_jump_exit_angle_deg": 14.0,
        "wire_count": 4,
        "elevator_count": 2,
        "jbd_count": 3,
        "glideslope_deg": 3.5,
        "aliases": ["CV-16", "liaoning", "type001", "001"],
        "summary": "STOBAR 14.0 deg curved bow ski-jump, 3 launch spots (C1/C2 105 m, C3 195 m), 4 arresting wires, 2 starboard elevators",
    },
    {
        "id": "CV-17",
        "name": "PLAN Shandong (CV-17)",
        "navy": "PLAN",
        "class_name": "Type 002",
        "launch_system": "stobar_ski_jump",
        "length_m": 308.0,
        "waterline_length_m": 272.0,
        "flight_deck_width_m": 75.0,
        "deck_height_msl_m": 17.5,
        "angled_deck_deg": -7.0,
        "catapult_count": 0,
        "catapult_stroke_m": 0.0,
        "max_launch_energy_mj": 0.0,
        "stobar_spot_count": 3,
        "ski_jump_exit_angle_deg": 12.0,
        "wire_count": 4,
        "elevator_count": 2,
        "jbd_count": 3,
        "glideslope_deg": 3.5,
        "aliases": ["CV-17", "shandong", "type002", "002"],
        "summary": "STOBAR 12.0 deg optimized bow ski-jump, 3 launch spots (C1/C2 105 m, C3 195 m), 4 arresting wires, 2 starboard elevators",
    },
    {
        "id": "CV-18",
        "name": "PLAN Fujian (CV-18)",
        "navy": "PLAN",
        "class_name": "Type 003",
        "launch_system": "emals",
        "length_m": 316.0,
        "waterline_length_m": 300.0,
        "flight_deck_width_m": 76.5,
        "deck_height_msl_m": 19.2,
        "angled_deck_deg": -8.5,
        "catapult_count": 3,
        "catapult_stroke_m": 96.0,
        "max_launch_energy_mj": 120.0,
        "stobar_spot_count": 0,
        "ski_jump_exit_angle_deg": 0.0,
        "wire_count": 4,
        "elevator_count": 2,
        "jbd_count": 3,
        "glideslope_deg": 3.5,
        "aliases": ["CV-18", "fujian", "type003", "003"],
        "summary": "CATOBAR flat deck, 3 EMALS catapults (2 bow + 1 waist, 96.0 m stroke, 120 MJ), 4 EM arresting wires, 2 starboard elevators",
    },
    {
        "id": "CVN-68",
        "name": "USS Nimitz (CVN-68..CVN-75)",
        "navy": "USN",
        "class_name": "Nimitz-class (early/mid)",
        "launch_system": "steam_catapult",
        "length_m": 332.8,
        "waterline_length_m": 317.0,
        "flight_deck_width_m": 76.8,
        "deck_height_msl_m": 20.1,
        "angled_deck_deg": -9.15,
        "catapult_count": 4,
        "catapult_stroke_m": 94.5,
        "max_launch_energy_mj": 95.0,
        "stobar_spot_count": 0,
        "ski_jump_exit_angle_deg": 0.0,
        "wire_count": 4,
        "elevator_count": 4,
        "jbd_count": 4,
        "glideslope_deg": 3.5,
        "aliases": ["CVN-68", "nimitz", "cvn72", "cvn75"],
        "summary": "CATOBAR flat deck, 4 C-13 steam catapults (94.5 m stroke, 95 MJ), 4 Mk 7 arresting wires, 4 deck-edge elevators",
    },
    {
        "id": "CVN-76",
        "name": "USS Ronald Reagan (CVN-76/77)",
        "navy": "USN",
        "class_name": "Nimitz-class (modernized)",
        "launch_system": "steam_catapult",
        "length_m": 332.8,
        "waterline_length_m": 317.0,
        "flight_deck_width_m": 76.8,
        "deck_height_msl_m": 20.1,
        "angled_deck_deg": -9.15,
        "catapult_count": 4,
        "catapult_stroke_m": 94.5,
        "max_launch_energy_mj": 95.0,
        "stobar_spot_count": 0,
        "ski_jump_exit_angle_deg": 0.0,
        "wire_count": 3,
        "elevator_count": 4,
        "jbd_count": 4,
        "glideslope_deg": 3.5,
        "aliases": ["CVN-76", "reagan", "bush", "cvn77"],
        "summary": "CATOBAR flat deck, 4 C-13-2 steam catapults (94.5 m stroke, 95 MJ), 3 Mk 7 arresting wires, 4 deck-edge elevators",
    },
    {
        "id": "CVN-78",
        "name": "USS Gerald R. Ford (CVN-78/79)",
        "navy": "USN",
        "class_name": "Gerald R. Ford-class",
        "launch_system": "emals",
        "length_m": 337.0,
        "waterline_length_m": 317.0,
        "flight_deck_width_m": 78.0,
        "deck_height_msl_m": 20.1,
        "angled_deck_deg": -9.0,
        "catapult_count": 4,
        "catapult_stroke_m": 91.4,
        "max_launch_energy_mj": 122.0,
        "stobar_spot_count": 0,
        "ski_jump_exit_angle_deg": 0.0,
        "wire_count": 3,
        "elevator_count": 3,
        "jbd_count": 4,
        "glideslope_deg": 3.5,
        "aliases": ["CVN-78", "ford", "kennedy", "cvn79"],
        "summary": "CATOBAR flat deck, 4 EMALS catapults (91.4 m stroke, 122 MJ), 3 AAG arresting wires, 3 deck-edge elevators",
    },
)

_EXAMPLE_SCENARIO_PY = '''"""Example Live Scenario: PLAN CV-18 Fujian EMALS sortie with real-time command hooks."""

SCENARIO_META = {
    "title": "福建舰电磁弹射实时演练 (CV-18 EMALS)",
    "description": "实时 6-DOF 物理推演：CV-18 福建舰顶风航行，编队按随机海风与实时指令起降。",
    "tags": ["carrier", "plan", "cv18", "live"],
    "origin_lat": 22.0,
    "origin_lon": 115.0,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 3,
    "default_view": "realistic",
}


def setup(sim):
    """Build live carriers, aircraft, datalinks, and initial behaviors using sim.rng for seed variance."""
    wind_ms = 6.0 + sim.rng.uniform(-1.5, 2.5)
    sim.set_environment(weather=SCENARIO_META["weather"], sea_state=SCENARIO_META["sea_state"], wind_speed_ms=wind_ms)

    sim.add_carrier(
        "CV-18",
        lat=22.0,
        lon=115.0,
        heading_deg=35.0,
        speed_ms=13.0,
        sea_state=SCENARIO_META["sea_state"],
    )
    sim.add_aircraft(
        callsign="shark-1",
        aircraft_type="jsbsim:fa18c",
        side="blue",
        lat=22.001,
        lon=115.001,
        alt_m=30.0,
        heading_deg=35.0,
        airspeed_ms=72.0,
        loadout="air superiority",
    )
    sim.submit_behavior("shark-1", "carrier_case1", carrier="CV-18")


def on_step(sim, t, dt):
    """Optional closed-loop tick callback executed during live 1x simulation."""
    pass


def on_command(sim, cmd):
    """Optional live runtime command hook invoked by live_sim_control(action='send_scenario_command')."""
    if cmd.get("command") == "launch_alert":
        sim.submit_behavior(cmd.get("entity", "shark-1"), "bvr_patrol")
        return {"accepted": True, "action": "launch_alert"}
    return {"accepted": False, "reason": "unknown command"}
'''


def _repo_root(explicit_root: str | Path | None = None) -> Path:
    if explicit_root:
        return Path(explicit_root).resolve()
    env_root = os.environ.get("FSIM_REPO_ROOT")
    if env_root:
        return Path(env_root).resolve()
    return Path(__file__).resolve().parent.parent.parent


def _resolve_viewer_url(viewer_url: str | None = None, viewer_port: int | None = None) -> str:
    if viewer_url:
        return viewer_url.rstrip("/")
    env_url = os.environ.get("FSIM_MCP_URL", "").strip()
    if env_url:
        return env_url.rstrip("/")
    port = viewer_port
    if port is None:
        raw = os.environ.get("FSIM_MCP_PORT", "").strip()
        if raw.isdigit() and 1 <= int(raw) <= 65535:
            port = int(raw)
        else:
            port = DEFAULT_MCP_PORT
    return f"http://127.0.0.1:{port}"


def _assert_not_restricted(path: Path) -> Path:
    resolved = path.resolve()
    for part in resolved.parts:
        if part.lower() == ".codex":
            raise ValueError("Refusing to access restricted .codex directory")
    return resolved


def is_valid_scenario_id(scenario_id: str) -> bool:
    if not isinstance(scenario_id, str):
        return False
    return bool(_SCENARIO_ID_RE.fullmatch(scenario_id)) and scenario_id.lower() not in _RESERVED_NAMES


def is_valid_run_id(run_id: str) -> bool:
    if not isinstance(run_id, str) or ".." in run_id:
        return False
    return bool(_RUN_ID_RE.fullmatch(run_id))


def resolve_entry_script(project_dir: Path) -> Path | None:
    """Resolve a scenario project's entry script, preferring `main.py` and falling back to `scenario.py`."""
    if not project_dir.is_dir():
        return None
    for part in project_dir.parts:
        if part.lower() == ".codex":
            return None
    for name in _ENTRY_CANDIDATES:
        cand = project_dir / name
        if cand.is_file():
            return cand.resolve()
    return None


def make_blank_scenario_code(scenario_id: str, title: str = "", description: str = "") -> str:
    clean_title = title.strip() or scenario_id
    clean_desc = description.strip()
    return (
        '"""Live Scenario project entry point."""\n\n'
        "SCENARIO_META = {\n"
        f'    "title": {json.dumps(clean_title, ensure_ascii=False)},\n'
        f'    "description": {json.dumps(clean_desc, ensure_ascii=False)},\n'
        '    "tags": ["live"],\n'
        '    "origin_lat": 22.0,\n'
        '    "origin_lon": 112.0,\n'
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


def validate_project_rel_path(project_dir: Path, raw_path: str) -> tuple[str, Path]:
    if not isinstance(raw_path, str):
        raise ValueError("path must be a string")
    trimmed = raw_path.strip()
    if not trimmed:
        raise ValueError("path must not be empty")
    if len(trimmed) > 256:
        raise ValueError("path exceeds maximum length (256)")
    if "\x00" in trimmed:
        raise ValueError("path must not contain NUL bytes")
    if trimmed.startswith(("/", "\\")) or ":" in trimmed or Path(trimmed).is_absolute() or PureWindowsPath(trimmed).is_absolute():
        raise ValueError(f"Absolute or drive-qualified project file path is forbidden: {raw_path!r}")

    parts = trimmed.replace("\\", "/").split("/")
    for seg in parts:
        if not seg or seg in (".", ".."):
            raise ValueError(f"Path traversal or empty segment is forbidden: {raw_path!r}")
        low = seg.lower()
        if low == ".codex":
            raise ValueError(f"Access to restricted .codex directory is forbidden: {raw_path!r}")
        if seg.startswith("."):
            raise ValueError(f"Hidden file or directory segment is forbidden: {raw_path!r}")
        if low == "__pycache__":
            raise ValueError(f"__pycache__ path is forbidden: {raw_path!r}")
        if _INVALID_PATH_CHARS_RE.search(seg):
            raise ValueError(f"Invalid character in project file path: {raw_path!r}")
        stem = low.split(".", 1)[0]
        if stem in _RESERVED_NAMES and stem != "runs":
            raise ValueError(f"Reserved filename is forbidden: {raw_path!r}")

    if parts[0].lower() == "runs":
        raise ValueError(f"Direct project file access inside runs/ is forbidden: {raw_path!r}")

    norm_posix = "/".join(parts)
    proj_resolved = _assert_not_restricted(project_dir)
    target = _assert_not_restricted(proj_resolved / norm_posix)
    try:
        target.relative_to(proj_resolved)
    except ValueError as exc:
        raise ValueError(f"Path escapes scenario project directory: {raw_path!r}") from exc
    return norm_posix, target


def list_project_files(project_dir: Path, entry_name: str | None = None) -> list[str]:
    if not project_dir.is_dir():
        return []
    proj_resolved = _assert_not_restricted(project_dir)
    found: list[str] = []
    for root_str, dirnames, filenames in os.walk(proj_resolved):
        dirnames[:] = sorted(
            d for d in dirnames
            if d and not d.startswith(".") and d.lower() not in ("runs", "__pycache__", ".codex")
        )
        root_path = Path(root_str)
        for fname in sorted(filenames):
            if not fname or fname.startswith(".") or fname.lower() == ".codex":
                continue
            fpath = root_path / fname
            try:
                rel = fpath.resolve().relative_to(proj_resolved)
            except (OSError, ValueError):
                continue
            if not fpath.is_file():
                continue
            if any(part.startswith(".") or part.lower() in ("runs", "__pycache__", ".codex") for part in rel.parts):
                continue
            found.append(rel.as_posix())
    found.sort()
    eff_entry = entry_name
    if eff_entry is None:
        resolved = resolve_entry_script(project_dir)
        eff_entry = resolved.name if resolved is not None else None
    if eff_entry and eff_entry in found:
        found.remove(eff_entry)
        found.insert(0, eff_entry)
    return found


def validate_python_module_syntax(content: str, filename_hint: str) -> None:
    if not isinstance(content, str):
        raise ValueError("content must be a string")
    if len(content.encode("utf-8")) > 2 * 1024 * 1024:
        raise ValueError("content exceeds maximum allowed size (2 MiB)")
    if "\x00" in content:
        raise ValueError("content must not contain NUL bytes")
    try:
        ast.parse(content, filename=filename_hint)
    except SyntaxError as exc:
        raise ValueError(f"SyntaxError in {filename_hint} at line {exc.lineno}, col {exc.offset}: {exc.msg}") from exc


def validate_scenario_python_code(python_code: str) -> dict[str, Any]:
    """Validate scenario.py syntax and required hooks via Python AST without executing code."""
    if not isinstance(python_code, str) or not python_code.strip():
        raise ValueError("python_code must be a non-empty Python script string")
    if len(python_code.encode("utf-8")) > 2 * 1024 * 1024:
        raise ValueError("python_code exceeds maximum allowed size (2 MiB)")
    if "\x00" in python_code:
        raise ValueError("python_code must not contain NUL bytes")

    try:
        tree = ast.parse(python_code, filename="scenario.py")
    except SyntaxError as exc:
        raise ValueError(f"SyntaxError at line {exc.lineno}, col {exc.offset}: {exc.msg}") from exc

    has_setup = any(isinstance(node, ast.FunctionDef) and node.name == "setup" for node in tree.body)
    if not has_setup:
        raise ValueError("Missing required top-level function: def setup(sim):")

    meta_raw: dict[str, Any] = {}
    for node in tree.body:
        target_names: list[str] = []
        value_node: ast.expr | None = None
        if isinstance(node, ast.Assign):
            target_names = [t.id for t in node.targets if isinstance(t, ast.Name)]
            value_node = node.value
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
            target_names = [node.target.id]
            value_node = node.value
        if "SCENARIO_META" in target_names and value_node is not None:
            try:
                val = ast.literal_eval(value_node)
            except Exception as exc:
                raise ValueError(f"SCENARIO_META must be a static literal dict: {exc}") from exc
            if not isinstance(val, dict):
                raise ValueError("SCENARIO_META must evaluate to a dict")
            meta_raw = val
            break

    return meta_raw


def parse_scenario_meta(python_code: str, fallback_id: str) -> dict[str, Any]:
    """Safely extract SCENARIO_META from scenario.py via ast.literal_eval without importing/executing."""
    meta_raw: dict[str, Any] = {}
    try:
        tree = ast.parse(python_code, filename="scenario.py")
        for node in tree.body:
            target_names: list[str] = []
            value_node: ast.expr | None = None
            if isinstance(node, ast.Assign):
                target_names = [t.id for t in node.targets if isinstance(t, ast.Name)]
                value_node = node.value
            elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
                target_names = [node.target.id]
                value_node = node.value
            if "SCENARIO_META" in target_names and value_node is not None:
                val = ast.literal_eval(value_node)
                if isinstance(val, dict):
                    meta_raw = val
                break
    except Exception:
        meta_raw = {}

    title = str(meta_raw.get("title") or fallback_id).strip() or fallback_id
    description = str(meta_raw.get("description") or meta_raw.get("summary") or "").strip()
    raw_tags = meta_raw.get("tags")
    tags: list[str] = []
    if isinstance(raw_tags, (list, tuple)):
        tags = [str(t).strip() for t in raw_tags if str(t).strip()]

    def _num(key: str, default: float) -> float:
        val = meta_raw.get(key, default)
        try:
            f = float(val)
            return f if math.isfinite(f) else default
        except (TypeError, ValueError):
            return default

    weather = str(meta_raw.get("weather") or "few").strip().lower()
    if weather not in _VALID_WEATHER:
        weather = "few"
    default_view = str(meta_raw.get("default_view") or "realistic").strip().lower()
    if default_view not in _VALID_VIEW_MODES:
        default_view = "realistic"
    sea_state = max(0, min(6, int(round(_num("sea_state", 3.0)))))

    return {
        "id": fallback_id,
        "title": title,
        "description": description,
        "tags": tags,
        "origin_lat": _num("origin_lat", 37.6),
        "origin_lon": _num("origin_lon", -122.4),
        "local_solar_hour": _num("local_solar_hour", 14.2),
        "weather": weather,
        "sea_state": sea_state,
        "default_view": default_view,
    }


def _file_mtime_iso_utc(path: Path) -> str:
    try:
        ts = path.stat().st_mtime
    except OSError:
        ts = datetime.now(timezone.utc).timestamp()
    return datetime.fromtimestamp(ts, tz=timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _scan_child_runs(scenario_dir: Path, scenario_id: str) -> list[dict[str, Any]]:
    """Strictly scan derived child replays under scenarios/<id>/runs/*.fsrec."""
    runs_dir = scenario_dir / "runs"
    if not runs_dir.is_dir():
        return []

    rows: list[dict[str, Any]] = []
    for fsrec in sorted(runs_dir.iterdir()):
        if not fsrec.is_file() or fsrec.suffix.lower() != ".fsrec":
            continue
        stem = fsrec.stem
        if not is_valid_run_id(stem):
            continue

        run_info: dict[str, Any] = {
            "run_id": stem,
            "scenario_id": scenario_id,
            "created_at": _file_mtime_iso_utc(fsrec),
            "seed": 0,
            "duration_s": 0.0,
            "fsrec_path": fsrec.resolve().as_posix(),
        }

        meta_candidates = (runs_dir / f"{stem}.run.json", Path(str(fsrec) + ".run.json"))
        for meta_path in meta_candidates:
            if meta_path.is_file():
                try:
                    mj = json.loads(meta_path.read_text(encoding="utf-8"))
                    if isinstance(mj, dict):
                        declared = mj.get("run_id")
                        if isinstance(declared, str) and is_valid_run_id(declared):
                            run_info["run_id"] = declared
                        if isinstance(mj.get("created_at"), str) and mj["created_at"]:
                            run_info["created_at"] = mj["created_at"]
                        if isinstance(mj.get("seed"), (int, float)):
                            run_info["seed"] = int(mj["seed"])
                        if isinstance(mj.get("duration_s"), (int, float)):
                            run_info["duration_s"] = max(0.0, float(mj["duration_s"]))
                        if isinstance(mj.get("script_sha256"), str) and mj["script_sha256"]:
                            run_info["script_sha256"] = mj["script_sha256"]
                except (OSError, ValueError):
                    pass
                break
        rows.append(run_info)

    rows.sort(key=lambda r: (str(r.get("created_at", "")), str(r.get("run_id", ""))), reverse=True)
    return rows


def _scan_live_scenarios(scenarios_dir: Path, active_scenario_id: str = "") -> list[dict[str, Any]]:
    """Scan scenarios/<id>/ projects (`main.py` preferred, `scenario.py` fallback) and strictly nested child runs."""
    if not scenarios_dir.is_dir():
        return []
    out: list[dict[str, Any]] = []
    for child in sorted(scenarios_dir.iterdir()):
        if not child.is_dir():
            continue
        sid = child.name
        if not is_valid_scenario_id(sid):
            continue
        script_path = resolve_entry_script(child)
        if script_path is None or not script_path.is_file():
            # Enforce rule: directory without an entry script is NEVER exposed even if it has orphan runs/.
            continue
        try:
            code = script_path.read_text(encoding="utf-8")
        except OSError:
            continue
        meta = parse_scenario_meta(code, sid)
        derived_runs = _scan_child_runs(child, sid)
        meta["entry_file"] = script_path.name
        meta["files"] = list_project_files(child, script_path.name)
        meta["script_path"] = script_path.resolve().as_posix()
        meta["derived_run_count"] = len(derived_runs)
        meta["is_currently_running"] = bool(active_scenario_id and sid == active_scenario_id)
        meta["_derived_runs"] = derived_runs
        out.append(meta)
    return out


# ----------------------------------------------------------------------
# Dynamic aircraft platform catalog
# ----------------------------------------------------------------------

def _load_payload_cards(repo_root: Path) -> dict[str, dict[str, Any]]:
    cards: dict[str, dict[str, Any]] = {}
    payload_dir = repo_root / "assets" / "payloads"
    if not payload_dir.is_dir():
        return cards
    for path in sorted(payload_dir.glob("*.json")):
        try:
            cards[path.stem] = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
    return cards


def _parse_aircraft_carrier_metadata(xml_path: Path) -> tuple[int, str, str]:
    code = 1
    note = ""
    description = ""
    if not xml_path.is_file():
        return code, "land", note
    try:
        tree = ET.parse(xml_path)
        root = tree.getroot()
        hdr = root.find("fileheader")
        if hdr is not None:
            desc_el = hdr.find("description")
            if desc_el is not None and desc_el.text:
                description = " ".join(desc_el.text.split())
            for ref in hdr.findall("reference"):
                if ref.attrib.get("refID") == "fsim/applicability/carrier":
                    note = ref.attrib.get("title", "").strip()
                    break
        for prop in root.iter("property"):
            if (prop.text or "").strip() == "fsim/applicability/carrier":
                raw_val = prop.attrib.get("value", "1").strip()
                try:
                    code = int(float(raw_val))
                except ValueError:
                    code = 1
                break
    except (ET.ParseError, OSError):
        pass
    carrier_class = {1: "land", 2: "catobar", 3: "vtol_deck"}.get(code, "land")
    return code, carrier_class, note or description


def _load_platform_catalog(repo_root: Path) -> list[dict[str, Any]]:
    aircraft_dir = repo_root / "aircraft"
    if not aircraft_dir.is_dir():
        return []
    payload_cards = _load_payload_cards(repo_root)
    entries: list[dict[str, Any]] = []

    for ac_dir in sorted(aircraft_dir.iterdir()):
        if not ac_dir.is_dir():
            continue
        fit_path = ac_dir / "payloads.json"
        if not fit_path.is_file():
            continue
        ac_id = ac_dir.name
        try:
            fit = json.loads(fit_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue

        code, carrier_class, carrier_note = _parse_aircraft_carrier_metadata(ac_dir / f"{ac_id}.xml")
        carrier_capable = code in (2, 3)

        payload_rows: list[dict[str, Any]] = []
        families: set[str] = set()
        tanker_methods: list[str] = []
        for p in fit.get("payloads", []) or []:
            card_id = str(p.get("card", ""))
            card = payload_cards.get(card_id, {})
            family = str(card.get("family", ""))
            if family:
                families.add(family)
            if family == "refuel":
                params = card.get("parameters", {})
                if isinstance(params, dict):
                    has_boom = (
                        "boom_max_rate_kg_s" in params
                        or "boom_min_length_m" in params
                        or "boom" in card_id.lower()
                        or bool(params.get("boom_capable", {}).get("value"))
                    )
                    has_drogue = (
                        "drogue_max_rate_kg_s" in params
                        or "drogue_hose_length_m" in params
                        or "drogue" in card_id.lower()
                        or bool(params.get("drogue_capable", {}).get("value"))
                    )
                    if has_boom and "boom" not in tanker_methods:
                        tanker_methods.append("boom")
                    if has_drogue and "drogue" not in tanker_methods:
                        tanker_methods.append("drogue")
            row = {
                "name": str(p.get("name", "")),
                "card": card_id,
                "family": family or "unknown",
                "designation": str(card.get("designation", card_id)),
            }
            if "count" in p:
                row["count"] = int(p["count"])
            payload_rows.append(row)

        all_stores: set[str] = set()
        loadouts = []
        for lo in (fit.get("loadouts", []) or []):
            lo_stores = sorted({str(s.get("store", "")) for s in (lo.get("stations", []) or []) if s.get("store")})
            all_stores.update(lo_stores)
            loadouts.append({
                "name": str(lo.get("name", "")),
                "station_count": len(lo.get("stations", []) or []),
                "stores": lo_stores,
            })

        primary_role, refuel_hw = _PLATFORM_FACTS.get(ac_id, ("aircraft", "none"))
        roles: list[str] = [primary_role]
        if code == 2:
            roles.append("carrier_catobar")
        elif code == 3:
            roles.append("carrier_vtol_deck")
        if "refuel" in families and "tanker" not in roles:
            roles.append("tanker")
        if "comm_relay" in families:
            roles.append("awacs_relay")
        if "cargo_delivery" in families:
            roles.append("airdrop")
        if "electronic_attack" in families and "electronic_warfare" not in roles:
            roles.append("electronic_warfare")

        entries.append({
            "id": ac_id,
            "type": f"jsbsim:{ac_id}",
            "primary_role": primary_role,
            "roles": roles,
            "carrier_capable": carrier_capable,
            "carrier_class": carrier_class,
            "carrier_applicability_code": code,
            "carrier_note": carrier_note,
            "refuel_hardware": refuel_hw,
            "tanker_capable": "refuel" in families,
            "tanker_methods": tanker_methods,
            "awacs_relay": "comm_relay" in families,
            "airdrop_capable": "cargo_delivery" in families,
            "ew_capable": "electronic_attack" in families,
            "payload_families": sorted(families),
            "stores": sorted(all_stores),
            "payloads": payload_rows,
            "loadouts": loadouts,
            "has_3d_model": (ac_dir / f"{ac_id}.glb").is_file(),
            "note": str(fit.get("note", "")),
        })

    return entries


def _build_python_api_guide(topic: str = "all") -> dict[str, Any]:
    t = (topic or "all").strip().lower()
    all_sections = t in ("", "all")
    guide: dict[str, Any] = {
        "sdk_module": "fsim.live_scenario",
        "layout_contract": (
            "Multi-file project directory scenarios/<scenario_id>/ with entry script main.py (preferred) or "
            "scenario.py (legacy fallback), arbitrary Python submodules/data files (e.g. carriers/fleet.py, "
            "agents/airwing.py, weather.py, params.json), and strictly derived child runs under runs/<run_id>.fsrec"
        ),
        "rules": [
            "Every live scenario is a multi-file project directory scenarios/<scenario_id>/ with entry script main.py (preferred) or scenario.py (legacy fallback).",
            "Submodules inside scenarios/<scenario_id>/ (e.g. carriers/fleet.py, agents/airwing.py, weather.py) are directly importable via standard Python imports.",
            "Creating a scenario without python_code initializes a blank empty-Earth main.py (0 entities -> full 3-D WGS-84 Earth view).",
            "Use scenario_list_files / scenario_read_file / scenario_write_file / scenario_delete_file for multi-file project editing (runs/ and .codex are strictly protected).",
            "Replays exist ONLY as child runs under scenarios/<scenario_id>/runs/*.fsrec; never create or reference standalone orphan replays.",
            "Top-level SCENARIO_META must be a static Python dict literal (parseable via ast.literal_eval without importing/executing the script).",
            "Top-level def setup(sim): is required; def on_step(sim, t, dt): and def on_command(sim, cmd): are optional.",
            "Use sim.rng (seeded from sim.seed) for physical wind/tactical variance so live runs are genuinely dynamic while recorded seeds are reproducible.",
            "Factual refueling pairing: USAF Flying Boom receivers (f15c, f16c, f22a, f35a, a10c, b52h, c17a, e3g, e7a, ec130h, kc46a, rc135w) pair with KC-135R/KC-46A boom; Probe-and-Drogue receivers (fa18c, ea18g, j10a, j20a, su57, rafale, typhoon, gripen, mirage2000) pair with KC-46A drogue; others have no refueling hardware.",
        ],
    }
    if all_sections or t == "lifecycle":
        guide["scenario_meta_fields"] = {
            "title": "str — Human-readable scenario title (zh-CN or English)",
            "description": "str — Concise operational summary",
            "tags": "list[str] — Discovery tags (e.g. ['carrier', 'bvr', 'refuel'])",
            "origin_lat": "float — Geographic origin latitude (deg)",
            "origin_lon": "float — Geographic origin longitude (deg)",
            "local_solar_hour": "float — Local solar time 0..24 (default 14.2)",
            "weather": "str — 'clear' | 'few' | 'scattered' | 'broken' | 'overcast' | 'rain'",
            "sea_state": "int — NATO/Douglas sea state 0..6",
            "default_view": "str — 'realistic' | 'tacview'",
        }
        guide["hooks"] = {
            "setup(sim)": "Required. Spawns carriers, aircraft, datalinks, C2 roles, and initial behaviors.",
            "on_step(sim, t, dt)": "Optional. Runs closed-loop logic at simulation time t (seconds) with step dt.",
            "on_command(sim, cmd)": "Optional. Handles interactive commands forwarded from MCP live_sim_control or UI.",
        }
    if all_sections or t in ("carriers", "aircraft", "behaviors", "commands"):
        guide["sim_api"] = {
            "sim.seed": "int — Active run seed (reproducible when specified, fresh random when omitted).",
            "sim.rng": "random.Random — Seeded per-run RNG for gusts, tactics, and spawn jitter.",
            "sim.set_environment(weather, sea_state, wind_speed_ms, wind_from_deg)": "Configure atmospheric and sea-surface state.",
            "sim.add_carrier(preset, lat, lon, heading_deg, speed_ms, sea_state)": "Spawn dynamic 6-DOF carrier: CV-16, CV-17, CV-18, CVN-68, CVN-76, CVN-78.",
            "sim.add_aircraft(callsign, aircraft_type, side, lat, lon, alt_m, heading_deg, airspeed_ms, fuel_fraction=0.8, loadout=None, behavior=None)": "Spawn any of the 35 JSBSim aircraft (call catalog_platforms first).",
            "sim.submit_behavior(callsign, behavior, **kwargs)": "Assign closed-loop behavior: bvr_patrol, awacs_orbit, tanker_orbit, carrier_case1, dogfight, none.",
            "sim.add_datalink(name, members, ...)": "Bind Link-16 / tactical datalink network across platforms.",
            "sim.bind_c2_role(callsign, role, strike_policy=...)": "Configure Agent/C2 role (ADMIN, QB, AVC, LRE, OBSERVER).",
        }
    if all_sections or t == "example":
        guide["example_scenario_py"] = _EXAMPLE_SCENARIO_PY
    return guide


# ----------------------------------------------------------------------
# Live Viewer HTTP Proxy Client
# ----------------------------------------------------------------------

class _ViewerProxyClient:
    """Lightweight stdlib HTTP client talking to flightsim-viewer.exe's embedded MCP server."""

    def __init__(self, base_url: str, timeout_s: float = 15.0) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout_s = timeout_s
        self._req_seq = 1

    def probe_status(self, timeout_s: float = 0.25) -> dict[str, Any] | None:
        req = urllib.request.Request(f"{self.base_url}/api/status", method="GET")
        try:
            with urllib.request.urlopen(req, timeout=timeout_s) as resp:
                if resp.status != 200:
                    return None
                data = json.loads(resp.read().decode("utf-8"))
                return data if isinstance(data, dict) and data.get("online") else None
        except (urllib.error.URLError, TimeoutError, OSError, ValueError):
            return None

    def call_tool(self, tool_name: str, arguments: dict[str, Any]) -> dict[str, Any]:
        req_id = self._req_seq
        self._req_seq += 1
        payload = json.dumps(
            {
                "jsonrpc": "2.0",
                "id": req_id,
                "method": "tools/call",
                "params": {"name": tool_name, "arguments": arguments},
            },
            ensure_ascii=False,
        ).encode("utf-8")
        req = urllib.request.Request(
            f"{self.base_url}/mcp",
            data=payload,
            method="POST",
            headers={
                "Content-Type": "application/json; charset=utf-8",
                "Accept": "application/json",
            },
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                raw = json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            body = exc.read().decode("utf-8", "replace")
            raise RuntimeError(f"Viewer MCP HTTP {exc.code}: {body}") from exc
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            raise ConnectionError(f"Viewer MCP server unreachable at {self.base_url}: {exc}") from exc

        if "error" in raw and isinstance(raw["error"], dict):
            raise RuntimeError(str(raw["error"].get("message") or raw["error"]))
        result = raw.get("result")
        if not isinstance(result, dict):
            raise RuntimeError("Malformed MCP response from Viewer")
        structured = result.get("structuredContent")
        if result.get("isError"):
            err_msg = (
                structured.get("error")
                if isinstance(structured, dict) and structured.get("error")
                else json.dumps(structured or result, ensure_ascii=False)
            )
            raise RuntimeError(str(err_msg))
        if isinstance(structured, dict):
            return structured
        # Fallback: parse first text content block
        content = result.get("content")
        if isinstance(content, list) and content and isinstance(content[0], dict):
            text = content[0].get("text", "")
            try:
                parsed = json.loads(text)
                if isinstance(parsed, dict):
                    return parsed
            except ValueError:
                return {"text": text}
        return {"ok": True}


# ----------------------------------------------------------------------
# FsimMcpServer (12-tool Live Scenario + Live Viewer Control MCP Server)
# ----------------------------------------------------------------------

class FsimMcpServer:
    """In-process, stdio, and HTTP JSON-RPC 2.0 MCP server for Super-DDCCSS-WWorld."""

    def __init__(
        self,
        repo_root: str | Path | None = None,
        scenarios_dir: str | Path | None = None,
        viewer_url: str | None = None,
        viewer_port: int | None = None,
        headless_only: bool = False,
    ) -> None:
        self.repo_root = _assert_not_restricted(_repo_root(repo_root))
        self._explicit_scenarios_dir = scenarios_dir is not None
        self.scenarios_dir = _assert_not_restricted(
            Path(scenarios_dir) if scenarios_dir else (self.repo_root / "scenarios")
        )
        self.headless_only = headless_only or os.environ.get("FSIM_MCP_HEADLESS", "").strip() in ("1", "true", "yes")
        self.viewer_url = _resolve_viewer_url(viewer_url=viewer_url, viewer_port=viewer_port)
        self._proxy = _ViewerProxyClient(self.viewer_url)
        self._platform_cache: list[dict[str, Any]] | None = None

    def _platforms(self) -> list[dict[str, Any]]:
        if self._platform_cache is None:
            self._platform_cache = _load_platform_catalog(self.repo_root)
        return self._platform_cache

    def _viewer_status_if_matching(self, require_same_scenarios_dir: bool = True) -> dict[str, Any] | None:
        if self.headless_only:
            return None
        status = self._proxy.probe_status()
        if status is None:
            return None
        if require_same_scenarios_dir:
            remote_dir = status.get("scenarios_dir")
            if isinstance(remote_dir, str) and remote_dir:
                try:
                    if Path(remote_dir).resolve() != self.scenarios_dir.resolve():
                        return None
                except OSError:
                    pass
        return status

    def tool_definitions(self) -> list[dict[str, Any]]:
        return [
            {
                "name": "scenario_list",
                "description": (
                    "List all executable Python Live Scenarios (scenarios/<id>/scenario.py) with metadata, "
                    "derived child replay count, and live running flag. Never exposes standalone orphan replays."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "tag": {"type": "string", "description": "Optional tag filter (case-insensitive)."},
                        "search": {
                            "type": "string",
                            "description": "Optional substring filter matching scenario id, title, description, or tags.",
                        },
                    },
                    "additionalProperties": False,
                },
            },
            {
                "name": "scenario_get",
                "description": (
                    "Get full metadata, complete Python source code of scenarios/<scenario_id>/scenario.py, "
                    "and its strictly nested child derived_runs list."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "scenario_id": {
                            "type": "string",
                            "description": "Live Scenario identifier (directory slug under scenarios/).",
                        },
                    },
                    "required": ["scenario_id"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "scenario_create",
                "description": (
                    "Create a Live Scenario project directory scenarios/<id>/ (defaulting to main.py; "
                    "omitting python_code creates a blank empty-Earth project; optional files dict writes "
                    "multi-file projects atomically), notify the open Viewer, and optionally start 1x real-time calculation."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "id": {
                            "type": "string",
                            "description": "Unique Live Scenario slug ([A-Za-z0-9][A-Za-z0-9_-]{0,63}).",
                        },
                        "python_code": {
                            "type": "string",
                            "description": "Optional Python source code for scenarios/<id>/main.py (omit to create a blank empty-Earth project with def setup(sim): pass).",
                        },
                        "code": {
                            "type": "string",
                            "description": "Optional alias for python_code.",
                        },
                        "title": {
                            "type": "string",
                            "description": "Optional human-readable title used when creating a blank empty-Earth scenario without python_code.",
                        },
                        "description": {
                            "type": "string",
                            "description": "Optional description used when creating a blank empty-Earth scenario without python_code.",
                        },
                        "files": {
                            "type": "object",
                            "description": "Optional map of relative POSIX file paths (e.g. {'carriers/fleet.py': '...', 'params.json': '...'}) to UTF-8 content written atomically.",
                        },
                        "overwrite": {
                            "type": "boolean",
                            "default": False,
                            "description": "Allow overwriting an existing scenario_id (default: false).",
                        },
                        "run_immediately": {
                            "type": "boolean",
                            "default": False,
                            "description": "Immediately start 1x real-time calculation after creation (default: false).",
                        },
                        "seed": {
                            "type": "integer",
                            "description": "Optional deterministic seed when run_immediately is true.",
                        },
                        "record_derived_replay": {
                            "type": "boolean",
                            "default": False,
                            "description": "Record a child derived replay under scenarios/<id>/runs/ when run_immediately is true.",
                        },
                        "view_mode": {
                            "type": "string",
                            "enum": ["realistic", "tacview"],
                            "description": "Optional Viewer observation mode when run_immediately is true.",
                        },
                    },
                    "required": ["id"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "scenario_update",
                "description": (
                    "Syntax-validate and update scenarios/<scenario_id>/scenario.py, notify the open Viewer to "
                    "reload the editor buffer and list, and optionally restart real-time calculation."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "scenario_id": {"type": "string", "description": "Existing Live Scenario identifier."},
                        "python_code": {
                            "type": "string",
                            "description": "Updated Python source code for scenarios/<scenario_id>/scenario.py.",
                        },
                        "restart_live": {
                            "type": "boolean",
                            "default": False,
                            "description": "Immediately restart live 1x calculation after saving (default: false).",
                        },
                        "seed": {
                            "type": "integer",
                            "description": "Optional deterministic seed when restart_live is true.",
                        },
                        "record_derived_replay": {
                            "type": "boolean",
                            "default": False,
                            "description": "Record a derived child replay when restart_live is true.",
                        },
                        "view_mode": {
                            "type": "string",
                            "enum": ["realistic", "tacview"],
                            "description": "Optional Viewer observation mode when restart_live is true.",
                        },
                    },
                    "required": ["scenario_id", "python_code"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "scenario_delete",
                "description": (
                    "Delete scenarios/<scenario_id>/ completely (including all derived child runs/ so zero "
                    "orphan replays remain) and notify the open Viewer."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "scenario_id": {
                            "type": "string",
                            "description": "Live Scenario identifier to delete along with all derived child runs/.",
                        },
                    },
                    "required": ["scenario_id"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "scenario_run_live",
                "description": (
                    "Command the open Viewer to immediately start 1x real-time calculation of scenario_id "
                    "(with optional seed and derived child replay recording). When the Viewer is not open, "
                    "executes bounded headless verification ticks and reports structured status."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "scenario_id": {"type": "string", "description": "Live Scenario identifier to execute."},
                        "seed": {
                            "type": "integer",
                            "description": "Optional integer seed; omit for fresh random seed variance.",
                        },
                        "record_derived_replay": {
                            "type": "boolean",
                            "default": False,
                            "description": "Record a derived child replay strictly inside scenarios/<scenario_id>/runs/.",
                        },
                        "view_mode": {
                            "type": "string",
                            "enum": ["realistic", "tacview"],
                            "description": "Observation mode ('realistic' default or 'tacview').",
                        },
                        "headless_steps": {
                            "type": "integer",
                            "minimum": 1,
                            "description": "Bounded ticks used only when Viewer is closed (headless verification).",
                        },
                        "headless_duration_s": {
                            "type": "number",
                            "minimum": 0.05,
                            "description": "Bounded simulated seconds used only when Viewer is closed.",
                        },
                    },
                    "required": ["scenario_id"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "live_sim_control",
                "description": (
                    "Inspect status or control the currently running real-time simulation and open Viewer "
                    "(status/pause/resume/step/stop/restart_new_seed/follow_entity/set_view_mode/set_environment/send_scenario_command)."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "action": {
                            "type": "string",
                            "enum": [
                                "status",
                                "pause",
                                "resume",
                                "step",
                                "stop",
                                "restart_new_seed",
                                "follow_entity",
                                "set_view_mode",
                                "set_environment",
                                "send_scenario_command",
                            ],
                            "description": "Live simulation or Viewer control action.",
                        },
                        "params": {
                            "type": "object",
                            "description": "Optional action parameters.",
                        },
                    },
                    "required": ["action"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "scenario_replay_child_run",
                "description": (
                    "Play back a specific derived child replay run_id strictly belonging to scenario_id in the open Viewer."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "scenario_id": {"type": "string", "description": "Parent Live Scenario identifier."},
                        "run_id": {
                            "type": "string",
                            "description": "Derived child replay run_id under scenarios/<scenario_id>/runs/.",
                        },
                        "view_mode": {
                            "type": "string",
                            "enum": ["realistic", "tacview"],
                            "description": "Optional Viewer observation mode.",
                        },
                    },
                    "required": ["scenario_id", "run_id"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "scenario_delete_child_run",
                "description": (
                    "Delete a specific derived child replay run_id (and its companion sidecars) belonging to "
                    "scenario_id and notify the open Viewer."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "scenario_id": {"type": "string", "description": "Parent Live Scenario identifier."},
                        "run_id": {
                            "type": "string",
                            "description": "Derived child replay run_id to delete from scenarios/<scenario_id>/runs/.",
                        },
                    },
                    "required": ["scenario_id", "run_id"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "catalog_platforms",
                "description": (
                    "Dynamically inspect aircraft/* for all 35+ aircraft IDs, roles, carrier applicability, "
                    "factual refueling hardware (boom/drogue/none), tanker delivery methods, payloads, and loadouts."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "role": {
                            "type": "string",
                            "description": "Optional role filter (e.g. fighter, tanker, awacs, carrier_catobar, bomber, airlift, electronic_warfare, isr_recon, rotorcraft, uav).",
                        },
                        "carrier_capable": {"type": "boolean", "description": "Filter by carrier capability."},
                        "tanker_capable": {"type": "boolean", "description": "Filter by aerial refueling tankers."},
                        "refuel_hardware": {
                            "type": "string",
                            "enum": ["boom", "drogue", "none"],
                            "description": "Filter by factual receiver aerial refueling hardware.",
                        },
                        "include_details": {
                            "type": "boolean",
                            "default": True,
                            "description": "Include per-payload card details and loadouts (default: true).",
                        },
                    },
                    "additionalProperties": False,
                },
            },
            {
                "name": "catalog_carriers",
                "description": (
                    "Inspect all 6 operational USN & PLAN aircraft carrier presets (CV-16, CV-17, CV-18, "
                    "CVN-68, CVN-76, CVN-78) with exact deck geometry, launch systems, and arresting wires."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "navy": {"type": "string", "enum": ["USN", "PLAN"], "description": "Optional navy filter."},
                        "launch_system": {
                            "type": "string",
                            "enum": ["steam_catapult", "emals", "stobar_ski_jump"],
                            "description": "Optional launch system filter.",
                        },
                    },
                    "additionalProperties": False,
                },
            },
            {
                "name": "get_python_api_guide",
                "description": (
                    "Return the complete fsim.live_scenario Python API cheatsheet, factual refueling/carrier "
                    "rules, and runnable scenario template so AI agents write valid live scenarios on the first try."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "topic": {
                            "type": "string",
                            "enum": ["all", "lifecycle", "carriers", "aircraft", "behaviors", "commands", "example"],
                            "default": "all",
                            "description": "Section of the fsim.live_scenario Python authoring reference to return.",
                        },
                    },
                    "additionalProperties": False,
                },
            },
            {
                "name": "scenario_list_files",
                "description": (
                    "List all project files inside scenarios/<scenario_id>/ (sorted relative POSIX paths, "
                    "entry script first; excludes runs/, __pycache__, dotfiles, and .codex)."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "scenario_id": {
                            "type": "string",
                            "description": "Live Scenario identifier (directory slug under scenarios/).",
                        },
                    },
                    "required": ["scenario_id"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "scenario_read_file",
                "description": (
                    "Read UTF-8 source/data content of a file inside scenarios/<scenario_id>/ "
                    "(rejects path traversal, runs/, and .codex)."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "scenario_id": {"type": "string", "description": "Live Scenario identifier."},
                        "path": {
                            "type": "string",
                            "description": "Relative POSIX path inside scenarios/<scenario_id>/ (e.g. 'main.py', 'carriers/fleet.py').",
                        },
                    },
                    "required": ["scenario_id", "path"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "scenario_write_file",
                "description": (
                    "Create or update a file inside a multi-file scenario project scenarios/<scenario_id>/ "
                    "with path safety and Python AST validation, and refresh the open Viewer."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "scenario_id": {"type": "string", "description": "Existing Live Scenario identifier."},
                        "path": {
                            "type": "string",
                            "description": "Safe relative POSIX path inside scenarios/<scenario_id>/ (e.g. 'carriers/fleet.py', 'params.json').",
                        },
                        "content": {
                            "type": "string",
                            "description": "UTF-8 file content to write atomically (Python files are AST syntax-validated; entry script also validates SCENARIO_META and def setup).",
                        },
                        "restart_live": {
                            "type": "boolean",
                            "default": False,
                            "description": "Immediately restart live 1x calculation after saving (default: false).",
                        },
                        "seed": {
                            "type": "integer",
                            "description": "Optional deterministic seed when restart_live is true.",
                        },
                        "record_derived_replay": {
                            "type": "boolean",
                            "default": False,
                            "description": "Record a derived child replay when restart_live is true.",
                        },
                        "view_mode": {
                            "type": "string",
                            "enum": ["realistic", "tacview"],
                            "description": "Optional Viewer observation mode when restart_live is true.",
                        },
                    },
                    "required": ["scenario_id", "path", "content"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "scenario_delete_file",
                "description": (
                    "Delete a non-entry file inside scenarios/<scenario_id>/ (refuses deleting the entry script "
                    "or anything inside runs/) and refresh the open Viewer."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "scenario_id": {"type": "string", "description": "Existing Live Scenario identifier."},
                        "path": {
                            "type": "string",
                            "description": "Relative POSIX path of the non-entry file to delete inside scenarios/<scenario_id>/.",
                        },
                    },
                    "required": ["scenario_id", "path"],
                    "additionalProperties": False,
                },
            },
        ]

    # ------------------------------------------------------------------
    # Tool implementations (Viewer-proxy first, headless fallback)
    # ------------------------------------------------------------------

    def tool_scenario_list(self, args: dict[str, Any]) -> dict[str, Any]:
        if self._viewer_status_if_matching(require_same_scenarios_dir=True) is not None:
            return self._proxy.call_tool("scenario_list", args)

        tag_filter = str(args.get("tag") or "").strip().lower()
        search_filter = str(args.get("search") or "").strip().lower()
        rows: list[dict[str, Any]] = []
        for item in _scan_live_scenarios(self.scenarios_dir):
            if tag_filter and not any(t.lower() == tag_filter for t in item["tags"]):
                continue
            if search_filter:
                hay = " ".join([item["id"], item["title"], item["description"], *item["tags"]]).lower()
                if search_filter not in hay:
                    continue
            public_item = {k: v for k, v in item.items() if not k.startswith("_")}
            rows.append(public_item)

        return {
            "count": len(rows),
            "scenarios_dir": self.scenarios_dir.resolve().as_posix(),
            "viewer_online": False,
            "active_scenario_id": "",
            "scenarios": rows,
        }

    def tool_scenario_get(self, args: dict[str, Any]) -> dict[str, Any]:
        if self._viewer_status_if_matching(require_same_scenarios_dir=True) is not None:
            return self._proxy.call_tool("scenario_get", args)

        sid = str(args.get("scenario_id") or args.get("id") or "").strip()
        if not is_valid_scenario_id(sid):
            raise ValueError(f"Invalid scenario_id: {sid!r}")
        sc_dir = _assert_not_restricted(self.scenarios_dir / sid)
        script_path = resolve_entry_script(sc_dir)
        if script_path is None or not script_path.is_file():
            raise ValueError(f"Live Scenario not found: {sid!r}")

        code = script_path.read_text(encoding="utf-8")
        meta = parse_scenario_meta(code, sid)
        derived_runs = _scan_child_runs(sc_dir, sid)
        files = list_project_files(sc_dir, script_path.name)
        meta["entry_file"] = script_path.name
        meta["files"] = files
        meta["script_path"] = script_path.resolve().as_posix()
        meta["derived_run_count"] = len(derived_runs)
        meta["is_currently_running"] = False

        return {
            "scenario_id": sid,
            "entry_file": script_path.name,
            "files": files,
            "script_path": script_path.resolve().as_posix(),
            "is_currently_running": False,
            "metadata": meta,
            "python_code": code,
            "derived_run_count": len(derived_runs),
            "derived_runs": derived_runs,
        }

    def tool_scenario_create(self, args: dict[str, Any]) -> dict[str, Any]:
        if self._viewer_status_if_matching(require_same_scenarios_dir=True) is not None:
            return self._proxy.call_tool("scenario_create", args)

        sid = str(args.get("id") or args.get("scenario_id") or "").strip()
        if not is_valid_scenario_id(sid):
            raise ValueError(f"Invalid scenario id (must match [A-Za-z0-9][A-Za-z0-9_-]{{0,63}}): {sid!r}")

        code_was_explicit = ("python_code" in args and args["python_code"] is not None) or (
            "code" in args and args["code"] is not None
        )
        raw_code = args.get("python_code") if ("python_code" in args and args["python_code"] is not None) else args.get("code")
        if code_was_explicit and not isinstance(raw_code, str):
            raise ValueError("python_code must be a string")
        python_code: str = str(raw_code) if code_was_explicit else ""
        title = str(args.get("title") or "")
        description = str(args.get("description") or "")
        overwrite = bool(args.get("overwrite", False))
        run_immediately = bool(args.get("run_immediately", False))

        sc_dir = _assert_not_restricted(self.scenarios_dir / sid)
        existing_entry = resolve_entry_script(sc_dir)
        if not overwrite and existing_entry is not None:
            raise ValueError(f"Live Scenario {sid!r} already exists (use scenario_update or overwrite=true)")

        chosen_entry = "main.py"
        entry_from_files: str | None = None
        validated_extras: list[tuple[str, Path, str]] = []
        raw_files = args.get("files")
        if raw_files is not None:
            if not isinstance(raw_files, dict):
                raise ValueError("files must be an object mapping relative path -> UTF-8 string content")
            for raw_rel, content in raw_files.items():
                if not isinstance(content, str):
                    raise ValueError(f"files[{raw_rel!r}] content must be a string")
                norm_rel, target = validate_project_rel_path(sc_dir, raw_rel)
                if len(content.encode("utf-8")) > 2 * 1024 * 1024:
                    raise ValueError(f"File {norm_rel!r} exceeds maximum allowed size (2 MiB)")
                if "\x00" in content:
                    raise ValueError(f"File {norm_rel!r} must not contain NUL bytes")
                if norm_rel == "main.py":
                    chosen_entry = "main.py"
                    entry_from_files = content
                    continue
                if norm_rel == "scenario.py" and not code_was_explicit and entry_from_files is None:
                    chosen_entry = "scenario.py"
                    entry_from_files = content
                    continue
                if norm_rel.lower().endswith(".py"):
                    validate_python_module_syntax(content, norm_rel)
                validated_extras.append((norm_rel, target, content))

        if not code_was_explicit:
            if entry_from_files is not None:
                python_code = entry_from_files
            else:
                python_code = make_blank_scenario_code(sid, title=title, description=description)

        validate_scenario_python_code(python_code)

        sc_dir.mkdir(parents=True, exist_ok=True)
        (sc_dir / "runs").mkdir(parents=True, exist_ok=True)
        script_path = sc_dir / chosen_entry
        tmp_path = sc_dir / f".{chosen_entry}.tmp.{os.getpid()}"
        tmp_path.write_text(python_code, encoding="utf-8")
        os.replace(tmp_path, script_path)
        if overwrite and existing_entry is not None and existing_entry.name != chosen_entry and existing_entry.is_file():
            try:
                existing_entry.unlink()
            except OSError:
                pass
        for _norm_rel, target, content in validated_extras:
            target.parent.mkdir(parents=True, exist_ok=True)
            etmp = target.with_name(f".{target.name}.tmp.{os.getpid()}")
            etmp.write_text(content, encoding="utf-8")
            os.replace(etmp, target)

        files = list_project_files(sc_dir, chosen_entry)
        meta = parse_scenario_meta(python_code, sid)
        meta["entry_file"] = chosen_entry
        meta["files"] = files
        meta["script_path"] = script_path.resolve().as_posix()
        meta["derived_run_count"] = len(_scan_child_runs(sc_dir, sid))
        meta["is_currently_running"] = False

        result: dict[str, Any] = {
            "created": True,
            "scenario_id": sid,
            "entry_file": chosen_entry,
            "files": files,
            "script_path": script_path.resolve().as_posix(),
            "syntax_validator": "python_ast",
            "metadata": meta,
            "viewer_notified": False,
        }
        if run_immediately:
            run_args: dict[str, Any] = {"scenario_id": sid}
            for k in ("seed", "record_derived_replay", "view_mode"):
                if k in args and args[k] is not None:
                    run_args[k] = args[k]
            result["run_result"] = self.tool_scenario_run_live(run_args)
        return result

    def tool_scenario_update(self, args: dict[str, Any]) -> dict[str, Any]:
        if self._viewer_status_if_matching(require_same_scenarios_dir=True) is not None:
            return self._proxy.call_tool("scenario_update", args)

        sid = str(args.get("scenario_id") or args.get("id") or "").strip()
        if not is_valid_scenario_id(sid):
            raise ValueError(f"Invalid scenario_id: {sid!r}")
        sc_dir = _assert_not_restricted(self.scenarios_dir / sid)
        script_path = resolve_entry_script(sc_dir)
        if script_path is None or not script_path.is_file():
            raise ValueError(f"Live Scenario not found: {sid!r}")

        python_code = args.get("python_code")
        if not isinstance(python_code, str):
            raise ValueError("python_code must be a string")
        validate_scenario_python_code(python_code)

        tmp_path = sc_dir / f".{script_path.name}.tmp.{os.getpid()}"
        tmp_path.write_text(python_code, encoding="utf-8")
        os.replace(tmp_path, script_path)

        files = list_project_files(sc_dir, script_path.name)
        meta = parse_scenario_meta(python_code, sid)
        meta["entry_file"] = script_path.name
        meta["files"] = files
        meta["script_path"] = script_path.resolve().as_posix()
        meta["derived_run_count"] = len(_scan_child_runs(sc_dir, sid))
        meta["is_currently_running"] = False

        result: dict[str, Any] = {
            "updated": True,
            "scenario_id": sid,
            "entry_file": script_path.name,
            "script_path": script_path.resolve().as_posix(),
            "syntax_validator": "python_ast",
            "metadata": meta,
            "viewer_notified": False,
        }
        if bool(args.get("restart_live", False)):
            run_args: dict[str, Any] = {"scenario_id": sid}
            for k in ("seed", "record_derived_replay", "view_mode"):
                if k in args and args[k] is not None:
                    run_args[k] = args[k]
            result["run_result"] = self.tool_scenario_run_live(run_args)
        return result

    def tool_scenario_delete(self, args: dict[str, Any]) -> dict[str, Any]:
        if self._viewer_status_if_matching(require_same_scenarios_dir=True) is not None:
            return self._proxy.call_tool("scenario_delete", args)

        sid = str(args.get("scenario_id") or args.get("id") or "").strip()
        if not is_valid_scenario_id(sid):
            raise ValueError(f"Invalid scenario_id: {sid!r}")
        sc_dir = _assert_not_restricted(self.scenarios_dir / sid)
        script_path = resolve_entry_script(sc_dir)
        if script_path is None or not script_path.is_file():
            raise ValueError(f"Live Scenario not found: {sid!r}")

        deleted_runs = len(_scan_child_runs(sc_dir, sid))
        shutil.rmtree(sc_dir)
        return {
            "deleted": True,
            "scenario_id": sid,
            "deleted_child_runs": deleted_runs,
            "viewer_notified": False,
        }

    def tool_scenario_list_files(self, args: dict[str, Any]) -> dict[str, Any]:
        if self._viewer_status_if_matching(require_same_scenarios_dir=True) is not None:
            return self._proxy.call_tool("scenario_list_files", args)

        sid = str(args.get("scenario_id") or args.get("id") or "").strip()
        if not is_valid_scenario_id(sid):
            raise ValueError(f"Invalid scenario_id: {sid!r}")
        sc_dir = _assert_not_restricted(self.scenarios_dir / sid)
        entry_path = resolve_entry_script(sc_dir)
        if entry_path is None:
            raise ValueError(f"Live Scenario not found: {sid!r}")
        files = list_project_files(sc_dir, entry_path.name)
        return {
            "scenario_id": sid,
            "entry_file": entry_path.name,
            "count": len(files),
            "files": files,
        }

    def tool_scenario_read_file(self, args: dict[str, Any]) -> dict[str, Any]:
        if self._viewer_status_if_matching(require_same_scenarios_dir=True) is not None:
            return self._proxy.call_tool("scenario_read_file", args)

        sid = str(args.get("scenario_id") or args.get("id") or "").strip()
        if not is_valid_scenario_id(sid):
            raise ValueError(f"Invalid scenario_id: {sid!r}")
        sc_dir = _assert_not_restricted(self.scenarios_dir / sid)
        entry_path = resolve_entry_script(sc_dir)
        if entry_path is None:
            raise ValueError(f"Live Scenario not found: {sid!r}")
        norm_rel, target = validate_project_rel_path(sc_dir, str(args.get("path") or ""))
        if not target.is_file():
            raise ValueError(f"Project file {norm_rel!r} not found in scenario {sid!r}")
        content = target.read_text(encoding="utf-8")
        return {
            "scenario_id": sid,
            "path": norm_rel,
            "file_path": target.resolve().as_posix(),
            "is_entry": norm_rel == entry_path.name,
            "content": content,
            "size_bytes": len(content.encode("utf-8")),
        }

    def tool_scenario_write_file(self, args: dict[str, Any]) -> dict[str, Any]:
        if self._viewer_status_if_matching(require_same_scenarios_dir=True) is not None:
            return self._proxy.call_tool("scenario_write_file", args)

        sid = str(args.get("scenario_id") or args.get("id") or "").strip()
        if not is_valid_scenario_id(sid):
            raise ValueError(f"Invalid scenario_id: {sid!r}")
        sc_dir = _assert_not_restricted(self.scenarios_dir / sid)
        entry_path = resolve_entry_script(sc_dir)
        if entry_path is None:
            raise ValueError(f"Live Scenario not found: {sid!r}")
        norm_rel, target = validate_project_rel_path(sc_dir, str(args.get("path") or ""))
        content = args.get("content")
        if not isinstance(content, str):
            raise ValueError("content must be a UTF-8 string")
        encoded = content.encode("utf-8")
        if len(encoded) > 2 * 1024 * 1024:
            raise ValueError("File content exceeds maximum allowed size (2 MiB)")
        if "\x00" in content:
            raise ValueError("File content must not contain NUL bytes")

        is_entry = (norm_rel == entry_path.name)
        validator = "none"
        if norm_rel.lower().endswith(".py"):
            if is_entry:
                validate_scenario_python_code(content)
            else:
                validate_python_module_syntax(content, norm_rel)
            validator = "python_ast"

        target.parent.mkdir(parents=True, exist_ok=True)
        tmp_path = target.with_name(f".{target.name}.tmp.{os.getpid()}")
        tmp_path.write_text(content, encoding="utf-8")
        os.replace(tmp_path, target)

        files = list_project_files(sc_dir, entry_path.name)
        result: dict[str, Any] = {
            "written": True,
            "scenario_id": sid,
            "path": norm_rel,
            "file_path": target.resolve().as_posix(),
            "is_entry": is_entry,
            "size_bytes": len(encoded),
            "syntax_validator": validator,
            "files": files,
            "viewer_notified": False,
        }
        if bool(args.get("restart_live", False)):
            run_args: dict[str, Any] = {"scenario_id": sid}
            for k in ("seed", "record_derived_replay", "view_mode"):
                if k in args and args[k] is not None:
                    run_args[k] = args[k]
            result["run_result"] = self.tool_scenario_run_live(run_args)
        return result

    def tool_scenario_delete_file(self, args: dict[str, Any]) -> dict[str, Any]:
        if self._viewer_status_if_matching(require_same_scenarios_dir=True) is not None:
            return self._proxy.call_tool("scenario_delete_file", args)

        sid = str(args.get("scenario_id") or args.get("id") or "").strip()
        if not is_valid_scenario_id(sid):
            raise ValueError(f"Invalid scenario_id: {sid!r}")
        sc_dir = _assert_not_restricted(self.scenarios_dir / sid)
        entry_path = resolve_entry_script(sc_dir)
        if entry_path is None:
            raise ValueError(f"Live Scenario not found: {sid!r}")
        norm_rel, target = validate_project_rel_path(sc_dir, str(args.get("path") or ""))
        if norm_rel == entry_path.name:
            raise ValueError(f"Refusing to delete scenario entry script: {norm_rel!r}")
        if not target.is_file():
            raise ValueError(f"Project file {norm_rel!r} not found in scenario {sid!r}")
        target.unlink()
        parent = target.parent
        while parent != sc_dir and parent.is_dir():
            try:
                parent.rmdir()
            except OSError:
                break
            parent = parent.parent

        files = list_project_files(sc_dir, entry_path.name)
        return {
            "deleted": True,
            "scenario_id": sid,
            "path": norm_rel,
            "files": files,
            "viewer_notified": False,
        }

    def _run_headless_verification(
        self,
        sid: str,
        script_path: Path,
        args: dict[str, Any],
    ) -> dict[str, Any]:
        """Run bounded headless verification ticks when flightsim-viewer.exe is offline."""
        runner = self.repo_root / "tools" / "arena" / "scenario_runner.py"
        sdk_candidates = [
            Path(os.environ["FSIM_PYTHON_DIR"]).resolve()
            for _ in (0,)
            if os.environ.get("FSIM_PYTHON_DIR")
        ] + [
            self.repo_root / "build" / "ucrt64-release" / "python",
            self.repo_root / "build" / "ucrt64-headless" / "python",
        ]
        staged_sdk = next(
            (c for c in sdk_candidates if (c / "fsim" / "_native.pyd").is_file() or (c / "fsim" / "_native.so").is_file()),
            None,
        )

        seed_arg = args.get("seed")
        record_replay = bool(args.get("record_derived_replay", False))
        steps = int(args.get("headless_steps", 30)) if args.get("headless_steps") is not None else None
        duration_s = float(args.get("headless_duration_s", 1.0)) if args.get("headless_duration_s") is not None else 1.0

        if runner.is_file() and staged_sdk is not None:
            cmd = [
                sys.executable,
                "-B",
                str(runner),
                str(script_path),
                "--scenarios-dir",
                str(self.scenarios_dir),
                "--fast",
                "--no-publish",
            ]
            if seed_arg is not None:
                cmd.extend(["--seed", str(int(seed_arg))])
            if steps is not None:
                cmd.extend(["--max-steps", str(max(1, steps))])
            else:
                cmd.extend(["--duration", f"{max(0.05, duration_s):g}"])

            recorded_fsrec: Path | None = None
            if record_replay:
                runs_dir = script_path.parent / "runs"
                runs_dir.mkdir(parents=True, exist_ok=True)
                stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
                seed_tag = f"seed{int(seed_arg)}" if seed_arg is not None else "rand"
                run_id = f"run_{stamp}_{seed_tag}"
                recorded_fsrec = runs_dir / f"{run_id}.fsrec"
                cmd.extend(["--record-run", str(recorded_fsrec)])

            env = os.environ.copy()
            env["PYTHONDONTWRITEBYTECODE"] = "1"
            py_paths = [str(staged_sdk), str(self.repo_root / "python")]
            if env.get("PYTHONPATH"):
                py_paths.append(env["PYTHONPATH"])
            env["PYTHONPATH"] = os.pathsep.join(py_paths)
            env.setdefault("FSIM_PYTHON_DIR", str(staged_sdk))

            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=14, env=env, check=False)
            if proc.returncode != 0:
                raise RuntimeError(
                    f"Headless scenario_runner.py failed (exit {proc.returncode}): "
                    f"{(proc.stderr or proc.stdout).strip()[:800]}"
                )
            return {
                "started": True,
                "mode": "headless_verification",
                "viewer_online": False,
                "executed_physics": True,
                "scenario_id": sid,
                "script_path": script_path.resolve().as_posix(),
                "record_derived_replay": record_replay,
                "recorded_fsrec": recorded_fsrec.resolve().as_posix() if recorded_fsrec and recorded_fsrec.is_file() else None,
                "stdout": proc.stdout.strip()[:2000],
            }

        return {
            "started": False,
            "mode": "headless_validated_only",
            "viewer_online": False,
            "executed_physics": False,
            "syntax_valid": True,
            "scenario_id": sid,
            "script_path": script_path.resolve().as_posix(),
            "expected_viewer_endpoint": f"{self.viewer_url}/mcp",
            "note": (
                "Viewer is offline and native headless runner (tools/arena/scenario_runner.py + staged fsim._native) "
                "is not available in this environment. Open flightsim-viewer.exe for live 1x calculation or "
                "build python_package for headless physics ticks."
            ),
        }

    def tool_scenario_run_live(self, args: dict[str, Any]) -> dict[str, Any]:
        if self._viewer_status_if_matching(require_same_scenarios_dir=True) is not None:
            proxy_args = {
                k: v for k, v in args.items()
                if k in ("scenario_id", "seed", "record_derived_replay", "view_mode") and v is not None
            }
            return self._proxy.call_tool("scenario_run_live", proxy_args)

        sid = str(args.get("scenario_id") or args.get("id") or "").strip()
        if not is_valid_scenario_id(sid):
            raise ValueError(f"Invalid scenario_id: {sid!r}")
        sc_dir = _assert_not_restricted(self.scenarios_dir / sid)
        script_path = resolve_entry_script(sc_dir)
        if script_path is None or not script_path.is_file():
            raise ValueError(f"Live Scenario not found: {sid!r}")
        if args.get("view_mode") is not None and str(args["view_mode"]).lower() not in _VALID_VIEW_MODES:
            raise ValueError(f"view_mode must be 'realistic' or 'tacview', got {args['view_mode']!r}")

        code = script_path.read_text(encoding="utf-8")
        validate_scenario_python_code(code)
        return self._run_headless_verification(sid, script_path, args)

    def tool_live_sim_control(self, args: dict[str, Any]) -> dict[str, Any]:
        action = str(args.get("action") or "").strip().lower()
        if not action:
            raise ValueError("action is required")

        if self._viewer_status_if_matching(require_same_scenarios_dir=False) is not None:
            return self._proxy.call_tool("live_sim_control", args)

        if action == "status":
            return {
                "viewer_online": False,
                "mcp_endpoint": f"{self.viewer_url}/mcp",
                "scenarios_dir": self.scenarios_dir.resolve().as_posix(),
                "live_status": {
                    "mode": "offline",
                    "active_scenario_id": "",
                    "paused": False,
                    "sim_time_s": 0.0,
                },
            }

        raise RuntimeError(
            f"Cannot execute live_sim_control({action!r}): flightsim-viewer.exe is not running at {self.viewer_url}"
        )

    def tool_scenario_replay_child_run(self, args: dict[str, Any]) -> dict[str, Any]:
        sid = str(args.get("scenario_id") or "").strip()
        run_id = str(args.get("run_id") or "").strip()
        if not is_valid_scenario_id(sid):
            raise ValueError(f"Invalid scenario_id: {sid!r}")
        if not is_valid_run_id(run_id):
            raise ValueError(f"Invalid run_id: {run_id!r}")

        if self._viewer_status_if_matching(require_same_scenarios_dir=True) is not None:
            return self._proxy.call_tool("scenario_replay_child_run", args)

        sc_dir = _assert_not_restricted(self.scenarios_dir / sid)
        script_path = resolve_entry_script(sc_dir)
        fsrec_path = sc_dir / "runs" / f"{run_id}.fsrec"
        if script_path is None or not script_path.is_file():
            raise ValueError(f"Parent Live Scenario not found (orphan replays are forbidden): {sid!r}")
        if not fsrec_path.is_file():
            raise ValueError(f"Derived child run {run_id!r} not found under scenario {sid!r}")

        raise RuntimeError(
            f"Derived child run {sid}/{run_id} verified at {fsrec_path.resolve().as_posix()}, "
            f"but flightsim-viewer.exe is not running at {self.viewer_url} to play it back."
        )

    def tool_scenario_delete_child_run(self, args: dict[str, Any]) -> dict[str, Any]:
        if self._viewer_status_if_matching(require_same_scenarios_dir=True) is not None:
            return self._proxy.call_tool("scenario_delete_child_run", args)

        sid = str(args.get("scenario_id") or "").strip()
        run_id = str(args.get("run_id") or "").strip()
        if not is_valid_scenario_id(sid):
            raise ValueError(f"Invalid scenario_id: {sid!r}")
        if not is_valid_run_id(run_id):
            raise ValueError(f"Invalid run_id: {run_id!r}")

        sc_dir = _assert_not_restricted(self.scenarios_dir / sid)
        script_path = resolve_entry_script(sc_dir)
        runs_dir = sc_dir / "runs"
        fsrec_path = runs_dir / f"{run_id}.fsrec"
        if script_path is None or not script_path.is_file():
            raise ValueError(f"Parent Live Scenario not found: {sid!r}")
        if not fsrec_path.is_file():
            raise ValueError(f"Derived child run {run_id!r} not found under scenario {sid!r}")

        candidates = (
            fsrec_path,
            runs_dir / f"{run_id}.run.json",
            Path(str(fsrec_path) + ".run.json"),
            runs_dir / f"{run_id}.carriers.json",
            Path(str(fsrec_path) + ".carriers.json"),
            runs_dir / f"{run_id}.tact",
            Path(str(fsrec_path) + ".tact"),
            runs_dir / f"{run_id}.vfx",
            Path(str(fsrec_path) + ".vfx"),
            runs_dir / f"{run_id}.debris",
            Path(str(fsrec_path) + ".debris"),
            runs_dir / f"{run_id}.debrief.json",
            Path(str(fsrec_path) + ".debrief.json"),
            runs_dir / f"{run_id}.wdiag",
            Path(str(fsrec_path) + ".wdiag"),
        )
        removed = 0
        for p in candidates:
            if p.is_file():
                p.unlink()
                removed += 1

        return {
            "deleted": True,
            "scenario_id": sid,
            "run_id": run_id,
            "removed_files": removed,
            "viewer_notified": False,
        }

    def tool_catalog_platforms(self, args: dict[str, Any]) -> dict[str, Any]:
        catalog = self._platforms()
        role_filter = str(args.get("role") or "").strip().lower()
        carrier_filter = args.get("carrier_capable")
        tanker_filter = args.get("tanker_capable")
        refuel_filter = str(args.get("refuel_hardware") or "").strip().lower()
        include_details = bool(args.get("include_details", True))

        matched: list[dict[str, Any]] = []
        for entry in catalog:
            if role_filter:
                haystack = " ".join([entry["primary_role"], *entry["roles"], *entry["payload_families"]]).lower()
                if role_filter not in haystack:
                    continue
            if carrier_filter is not None and bool(entry["carrier_capable"]) != bool(carrier_filter):
                continue
            if tanker_filter is not None and bool(entry["tanker_capable"]) != bool(tanker_filter):
                continue
            if refuel_filter and entry["refuel_hardware"] != refuel_filter:
                continue
            if include_details:
                matched.append(dict(entry))
            else:
                compact = dict(entry)
                compact.pop("payloads", None)
                compact.pop("loadouts", None)
                matched.append(compact)

        return {
            "count": len(matched),
            "total_catalog": len(catalog),
            "platforms": matched,
        }

    def tool_catalog_carriers(self, args: dict[str, Any]) -> dict[str, Any]:
        navy_filter = str(args.get("navy") or "").strip().lower()
        launch_filter = str(args.get("launch_system") or "").strip().lower()
        rows = [
            dict(c)
            for c in _CARRIER_CATALOG
            if (not navy_filter or c["navy"].lower() == navy_filter)
            and (not launch_filter or c["launch_system"].lower() == launch_filter)
        ]
        return {
            "count": len(rows),
            "total_presets": len(_CARRIER_CATALOG),
            "carriers": rows,
        }

    def tool_get_python_api_guide(self, args: dict[str, Any]) -> dict[str, Any]:
        return _build_python_api_guide(str(args.get("topic") or "all"))

    # ------------------------------------------------------------------
    # JSON-RPC 2.0 dispatcher
    # ------------------------------------------------------------------

    def handle_message(self, msg: Any) -> dict[str, Any] | None:
        if not isinstance(msg, dict) or msg.get("jsonrpc") != "2.0":
            return {
                "jsonrpc": "2.0",
                "id": msg.get("id") if isinstance(msg, dict) else None,
                "error": {"code": JSONRPC_INVALID_REQUEST, "message": "Invalid JSON-RPC 2.0 request"},
            }

        method = msg.get("method")
        has_id = "id" in msg
        req_id = msg.get("id")
        params = msg.get("params") if isinstance(msg.get("params"), dict) else {}

        if not isinstance(method, str) or not method:
            if not has_id:
                return None
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "error": {"code": JSONRPC_INVALID_REQUEST, "message": "Missing JSON-RPC method"},
            }

        if method.startswith("notifications/"):
            return None

        if method == "initialize":
            req_proto = str(params.get("protocolVersion") or DEFAULT_PROTOCOL_VERSION)
            proto = req_proto if req_proto in SUPPORTED_PROTOCOL_VERSIONS else DEFAULT_PROTOCOL_VERSION
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "result": {
                    "protocolVersion": proto,
                    "capabilities": {"tools": {"listChanged": True}},
                    "serverInfo": {"name": SERVER_NAME, "version": SERVER_VERSION},
                    "instructions": (
                        "Super-DDCCSS-WWorld Live Scenario MCP server & Viewer bridge. "
                        "Multi-file Live Python Scenario projects (scenarios/<id>/main.py preferred, scenario.py fallback) "
                        "are the single product entry; replays exist ONLY as derived child runs under "
                        "scenarios/<id>/runs/*.fsrec. Call catalog_platforms, catalog_carriers, and "
                        "get_python_api_guide before authoring scenarios."
                    ),
                },
            }

        if method == "ping":
            return {"jsonrpc": "2.0", "id": req_id, "result": {}}

        if method == "tools/list":
            return {"jsonrpc": "2.0", "id": req_id, "result": {"tools": self.tool_definitions()}}

        if method == "tools/call":
            tool_name = params.get("name")
            tool_args = params.get("arguments")
            if tool_args is None:
                tool_args = {}
            if not isinstance(tool_name, str) or not isinstance(tool_args, dict):
                return {
                    "jsonrpc": "2.0",
                    "id": req_id,
                    "error": {
                        "code": JSONRPC_INVALID_PARAMS,
                        "message": "tools/call requires string 'name' and object 'arguments'",
                    },
                }

            dispatch = {
                "scenario_list": self.tool_scenario_list,
                "scenario_get": self.tool_scenario_get,
                "scenario_create": self.tool_scenario_create,
                "scenario_update": self.tool_scenario_update,
                "scenario_delete": self.tool_scenario_delete,
                "scenario_list_files": self.tool_scenario_list_files,
                "scenario_read_file": self.tool_scenario_read_file,
                "scenario_write_file": self.tool_scenario_write_file,
                "scenario_delete_file": self.tool_scenario_delete_file,
                "scenario_run_live": self.tool_scenario_run_live,
                "live_sim_control": self.tool_live_sim_control,
                "scenario_replay_child_run": self.tool_scenario_replay_child_run,
                "scenario_delete_child_run": self.tool_scenario_delete_child_run,
                "catalog_platforms": self.tool_catalog_platforms,
                "catalog_carriers": self.tool_catalog_carriers,
                "get_python_api_guide": self.tool_get_python_api_guide,
            }
            fn = dispatch.get(tool_name)
            if fn is None:
                return {
                    "jsonrpc": "2.0",
                    "id": req_id,
                    "error": {"code": JSONRPC_METHOD_NOT_FOUND, "message": f"Unknown tool: {tool_name}"},
                }
            try:
                payload = fn(tool_args)
                return {
                    "jsonrpc": "2.0",
                    "id": req_id,
                    "result": {
                        "content": [{"type": "text", "text": json.dumps(payload, ensure_ascii=False, indent=2)}],
                        "structuredContent": payload,
                        "isError": False,
                    },
                }
            except Exception as exc:
                err_payload = {"error": str(exc), "tool": tool_name}
                return {
                    "jsonrpc": "2.0",
                    "id": req_id,
                    "result": {
                        "content": [{"type": "text", "text": json.dumps(err_payload, ensure_ascii=False, indent=2)}],
                        "structuredContent": err_payload,
                        "isError": True,
                    },
                }

        if not has_id:
            return None
        return {
            "jsonrpc": "2.0",
            "id": req_id,
            "error": {"code": JSONRPC_METHOD_NOT_FOUND, "message": f"Method not found: {method}"},
        }


# ----------------------------------------------------------------------
# Dual-framing stdio transport (NDJSON + Content-Length)
# ----------------------------------------------------------------------

def _read_stdio_message(stdin_buf) -> tuple[bytes | None, str]:
    while True:
        line = stdin_buf.readline()
        if not line:
            return None, "ndjson"
        stripped = line.strip()
        if not stripped:
            continue
        if stripped.lower().startswith(b"content-length:"):
            try:
                length = int(stripped.split(b":", 1)[1].strip())
            except ValueError:
                return b"", "content-length"
            while True:
                hdr = stdin_buf.readline()
                if not hdr or hdr in (b"\r\n", b"\n"):
                    break
            body = stdin_buf.read(length)
            return body, "content-length"
        return stripped, "ndjson"


def _write_stdio_message(stdout_buf, response: dict[str, Any], framing: str) -> None:
    raw = json.dumps(response, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    if framing == "content-length":
        stdout_buf.write(f"Content-Length: {len(raw)}\r\n\r\n".encode("ascii"))
        stdout_buf.write(raw)
    else:
        stdout_buf.write(raw + b"\n")
    stdout_buf.flush()


def serve_stdio(server: FsimMcpServer) -> int:
    stdin_buf = sys.stdin.buffer
    stdout_buf = sys.stdout.buffer
    while True:
        payload, framing = _read_stdio_message(stdin_buf)
        if payload is None:
            return 0
        try:
            msg = json.loads(payload.decode("utf-8"))
        except Exception:
            _write_stdio_message(
                stdout_buf,
                {
                    "jsonrpc": "2.0",
                    "id": None,
                    "error": {"code": JSONRPC_PARSE_ERROR, "message": "Invalid JSON payload"},
                },
                framing,
            )
            continue

        try:
            reply = server.handle_message(msg)
        except Exception:
            reply = {
                "jsonrpc": "2.0",
                "id": msg.get("id") if isinstance(msg, dict) else None,
                "error": {"code": JSONRPC_INTERNAL_ERROR, "message": traceback.format_exc(limit=3)},
            }
        if reply is not None:
            _write_stdio_message(stdout_buf, reply, framing)


def serve_http(server: FsimMcpServer, host: str = "127.0.0.1", port: int = DEFAULT_MCP_PORT) -> int:
    """Optional standalone Streamable HTTP mode mirroring flightsim-viewer.exe's /mcp endpoint."""

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *args: Any) -> None:  # noqa: ARG002
            return

        def _send_json(self, code: int, payload: Any) -> None:
            raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(raw)

        def do_OPTIONS(self) -> None:  # noqa: N802
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, DELETE, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type, Accept, Mcp-Session-Id")
            self.end_headers()

        def do_GET(self) -> None:  # noqa: N802
            if self.path in ("/api/status", "/health"):
                self._send_json(200, {
                    "online": True,
                    "server": SERVER_NAME,
                    "version": SERVER_VERSION,
                    "scenarios_dir": server.scenarios_dir.resolve().as_posix(),
                    "mcp_endpoint": f"http://{host}:{httpd.server_port}/mcp",
                })
                return
            if self.path == "/mcp":
                self._send_json(200, {
                    "online": True,
                    "server": SERVER_NAME,
                    "version": SERVER_VERSION,
                    "transport": "streamable-http",
                    "mcp_endpoint": f"http://{host}:{httpd.server_port}/mcp",
                })
                return
            self._send_json(404, {"error": f"Not found: {self.path}"})

        def do_POST(self) -> None:  # noqa: N802
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b""
            try:
                body = json.loads(raw.decode("utf-8"))
            except Exception:
                self._send_json(400, {
                    "jsonrpc": "2.0",
                    "id": None,
                    "error": {"code": JSONRPC_PARSE_ERROR, "message": "Invalid JSON payload"},
                })
                return
            if self.path == "/mcp":
                if isinstance(body, list):
                    replies = [r for item in body if (r := server.handle_message(item)) is not None]
                    if not replies:
                        self.send_response(202)
                        self.send_header("Content-Length", "0")
                        self.end_headers()
                        return
                    self._send_json(200, replies)
                    return
                reply = server.handle_message(body)
                if reply is None:
                    self.send_response(202)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                self._send_json(200, reply)
                return
            self._send_json(404, {"error": f"Not found: {self.path}"})

    httpd = ThreadingHTTPServer((host, port), Handler)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Super-DDCCSS-WWorld Live Scenario MCP server & Viewer bridge")
    parser.add_argument("--repo-root", default=None, help="Explicit repository root path")
    parser.add_argument("--scenarios-dir", default=None, help="Explicit scenarios/ directory path")
    parser.add_argument("--viewer-url", default=None, help="Live Viewer MCP base URL (default: http://127.0.0.1:19540)")
    parser.add_argument("--viewer-port", type=int, default=None, help="Live Viewer MCP port (default: FSIM_MCP_PORT or 19540)")
    parser.add_argument("--headless-only", action="store_true", help="Do not probe/proxy to a running flightsim-viewer.exe")
    parser.add_argument("--http", action="store_true", help="Serve Streamable HTTP instead of stdio")
    parser.add_argument("--host", default="127.0.0.1", help="HTTP bind address for --http mode")
    parser.add_argument("--port", type=int, default=DEFAULT_MCP_PORT, help="HTTP bind port for --http mode")
    parser.add_argument("--describe", action="store_true", help="Print server metadata and tool definitions as JSON and exit")
    args = parser.parse_args(argv)

    server = FsimMcpServer(
        repo_root=args.repo_root,
        scenarios_dir=args.scenarios_dir,
        viewer_url=args.viewer_url,
        viewer_port=args.viewer_port,
        headless_only=args.headless_only,
    )
    if args.describe:
        print(json.dumps({
            "server": {"name": SERVER_NAME, "version": SERVER_VERSION},
            "viewer_url": server.viewer_url,
            "tools": server.tool_definitions(),
        }, ensure_ascii=False, indent=2))
        return 0
    if args.http:
        return serve_http(server, host=args.host, port=args.port)
    return serve_stdio(server)


if __name__ == "__main__":
    raise SystemExit(main())
