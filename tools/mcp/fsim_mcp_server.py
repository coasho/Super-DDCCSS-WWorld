#!/usr/bin/env python3
"""Zero-dependency Model Context Protocol (MCP) JSON-RPC 2.0 stdio server for Super-DDCCSS-WWorld.

Exposes five structured tools for AI agents:
  - fsim_list_aircraft      : Query all 35 aircraft with factual roles, payloads, loadouts, and carrier/tanker flags.
  - fsim_list_scenarios     : List declarative fsim.scenario.v1 scenarios with zh-CN and English metadata.
  - fsim_author_scenario    : Build, validate, and optionally save a declarative fsim.scenario.v1 scenario JSON.
  - fsim_run_scenario       : Execute a scenario headlessly via fsim.arena, optionally record .fsrec, and return
                              structured tactical telemetry (kills, hits, fuel transferred, carrier traps, detections,
                              C2/Peer events).
  - fsim_viewer_launch_args : Return exact flightsim-viewer CLI arguments for Realistic or Tacview playback/hub mode.

Transport:
  - Standard MCP stdio JSON-RPC 2.0 (supports both newline-delimited JSON and Content-Length framed messages).
  - Pure Python 3.11+ standard library; zero third-party packages required.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import re
import sys
import tempfile
import traceback
from typing import Any
import xml.etree.ElementTree as ET

SERVER_NAME = "fsim-mcp-server"
SERVER_VERSION = "1.0.0"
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

# Authoritative English titles/roles supplement for flagship scenarios when title_en/summary_en are absent.
_SCENARIO_EN_FALLBACKS: dict[str, tuple[str, str]] = {
    "bvr_1v1_fox3": (
        "1v1 BVR AIM-120C vs R-77M Engagement",
        "High-altitude head-on BVR duel between F-16C and Su-27S under Link/radar fire control.",
    ),
    "bvr_4v4_awacs_ew": (
        "4v4 BVR Joint Package with AWACS & EA-18G EW",
        "Large-force BVR engagement with E-3G AWACS relay, EA-18G stand-off jamming, and fighter flights.",
    ),
    "carrier_case1_ops": (
        "CVN-78 Gerald R. Ford Case I Launch & Recovery",
        "Dynamic sea-surface carrier operations with F/A-18C catapult launch, Case I arrested trap, and EA-18G overhead CAP.",
    ),
    "tanker_refuel_wing": (
        "KC-135R Flying Boom & KC-46A Hose/Drogue Aerial Refueling",
        "Live aerial refueling track with KC-135R Flying Boom (F-15C) and KC-46A Hose & Drogue (F-35A) over Link 16 PPLI.",
    ),
    "dogfight_wvr_2v2": (
        "2v2 WVR Within-Visual-Range Dogfight",
        "Close-range high-G merging dogfight with heat-seeking missiles and internal guns.",
    ),
    "rcs_engineering_proving_ground": (
        "RCS & Stealth Engineering Proving Ground",
        "Controlled radar cross-section comparison range featuring stealth and conventional airframes.",
    ),
    "plan_carrier_strike_group": (
        "PLAN Triple Carrier Strike Group (CV-16 Liaoning / CV-17 Shandong / CV-18 Fujian)",
        "Three-carrier PLAN task group featuring CV-16 14 deg STOBAR ski-jump, CV-17 12 deg STOBAR ski-jump, and CV-18 3-EMALS CATOBAR operations.",
    ),
}

# Factual airframe class tags derived alongside payload families and JSBSim XML carrier metadata.
_AIRFRAME_PRIMARY_ROLE: dict[str, str] = {
    "a10c": "attack",
    "b52h": "bomber",
    "c130j": "airlift",
    "c172": "civil",
    "c17a": "airlift",
    "cf2": "uav_rotorcraft",
    "e3g": "awacs",
    "e7a": "awacs",
    "ea18g": "electronic_warfare",
    "ec130h": "electronic_warfare",
    "f15c": "fighter",
    "f16c": "fighter",
    "f22a": "fighter",
    "f35a": "fighter",
    "fa18c": "fighter",
    "gripen": "fighter",
    "h6k": "bomber",
    "iris": "uav_rotorcraft",
    "j10a": "fighter",
    "j20a": "fighter",
    "kc135r": "tanker",
    "kc46a": "tanker",
    "mig29a": "fighter",
    "mirage2000": "fighter",
    "rafale": "fighter",
    "rc135w": "isr_recon",
    "rq4b": "uav_isr",
    "skua": "uav",
    "su25": "attack",
    "su27s": "fighter",
    "su57": "fighter",
    "typhoon": "fighter",
    "u2s": "isr_recon",
    "uh1h": "rotorcraft",
    "uh60": "rotorcraft",
}


def _repo_root(explicit_root: str | Path | None = None) -> Path:
    if explicit_root:
        return Path(explicit_root).resolve()
    env_root = os.environ.get("FSIM_REPO_ROOT")
    if env_root:
        return Path(env_root).resolve()
    return Path(__file__).resolve().parent.parent.parent


def _import_arena_validator(repo_root: Path):
    arena_tools = repo_root / "tools" / "arena"
    if str(arena_tools) not in sys.path:
        sys.path.insert(0, str(arena_tools))
    import fsim_arena_cli  # type: ignore[import-not-found]
    return fsim_arena_cli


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
    """Read authoritative fsim/applicability/carrier code and fact-sheet note from JSBSim XML."""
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


def _load_aircraft_catalog(repo_root: Path) -> list[dict[str, Any]]:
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
        refuel_methods: list[str] = []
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
                    if has_boom and "boom" not in refuel_methods:
                        refuel_methods.append("boom")
                    if has_drogue and "drogue" not in refuel_methods:
                        refuel_methods.append("drogue")
            row = {
                "name": str(p.get("name", "")),
                "card": card_id,
                "family": family or "unknown",
                "designation": str(card.get("designation", card_id)),
            }
            if "count" in p:
                row["count"] = int(p["count"])
            payload_rows.append(row)

        loadouts = [
            {
                "name": str(lo.get("name", "")),
                "station_count": len(lo.get("stations", []) or []),
                "stores": sorted({str(s.get("store", "")) for s in (lo.get("stations", []) or []) if s.get("store")}),
            }
            for lo in (fit.get("loadouts", []) or [])
        ]

        primary_role = _AIRFRAME_PRIMARY_ROLE.get(ac_id, "aircraft")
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
            "tanker_capable": "refuel" in families,
            "refuel_methods": refuel_methods,
            "awacs_relay": "comm_relay" in families,
            "airdrop_capable": "cargo_delivery" in families,
            "ew_capable": "electronic_attack" in families,
            "payload_families": sorted(families),
            "payloads": payload_rows,
            "loadouts": loadouts,
            "has_3d_model": (ac_dir / f"{ac_id}.glb").is_file(),
            "note": str(fit.get("note", "")),
        })

    return entries


def _try_import_native_arena(repo_root: Path, python_path: str | None = None):
    candidates: list[Path] = []
    if python_path:
        candidates.append(Path(python_path).resolve())
    env_py = os.environ.get("FSIM_PYTHON_DIR")
    if env_py:
        candidates.append(Path(env_py).resolve())
    candidates.extend([
        repo_root / "build" / "ucrt64-release" / "python",
        repo_root / "build" / "ucrt64-headless" / "python",
    ])

    selected_sdk_dir: Path | None = None
    for cand in candidates:
        if (cand / "fsim" / "_native.pyd").is_file() or (cand / "fsim" / "_native.so").is_file():
            selected_sdk_dir = cand
            break

    if selected_sdk_dir is not None:
        if str(selected_sdk_dir) not in sys.path:
            sys.path.insert(0, str(selected_sdk_dir))
        for bin_cand in (selected_sdk_dir / "fsim" / "bin", selected_sdk_dir.parent / "bin"):
            if bin_cand.is_dir() and (bin_cand / "libfsim.dll").is_file() and not os.environ.get("FSIM_DLL_DIR"):
                os.environ["FSIM_DLL_DIR"] = str(bin_cand)
                break

    repo_py = repo_root / "python"
    if repo_py.is_dir() and str(repo_py) not in sys.path:
        sys.path.append(str(repo_py))

    import fsim  # noqa: E402
    repo_fsim = repo_root / "python" / "fsim"
    if repo_fsim.is_dir():
        pkg_path = getattr(fsim, "__path__", None)
        if isinstance(pkg_path, list) and str(repo_fsim) not in pkg_path:
            pkg_path.insert(0, str(repo_fsim))
    from fsim import arena  # noqa: E402
    return arena


def _detect_viewer_executable(repo_root: Path, preset: str | None = None) -> tuple[str, bool]:
    presets = [preset] if preset else ["ucrt64-release", "ucrt64-headless"]
    for p in presets:
        exe = repo_root / "build" / p / "bin" / "flightsim-viewer.exe"
        if exe.is_file():
            return str(exe), True
        unix_exe = repo_root / "build" / p / "bin" / "flightsim-viewer"
        if unix_exe.is_file():
            return str(unix_exe), True
    default_preset = preset or "ucrt64-release"
    default_name = "flightsim-viewer.exe" if os.name == "nt" else "flightsim-viewer"
    return str(repo_root / "build" / default_preset / "bin" / default_name), False


def _shell_quote_posix(args: list[str]) -> str:
    out: list[str] = []
    for a in args:
        if re.fullmatch(r"[A-Za-z0-9_./:=+-]+", a):
            out.append(a)
        else:
            out.append("'" + a.replace("'", "'\"'\"'") + "'")
    return " ".join(out)


def _shell_quote_powershell(args: list[str]) -> str:
    if not args:
        return ""
    quoted = []
    for a in args:
        if re.fullmatch(r"[A-Za-z0-9_./:=+\\-]+", a):
            quoted.append(a)
        else:
            quoted.append("'" + a.replace("'", "''") + "'")
    return "& " + " ".join(quoted)


def _safe_save_path(path_str: str, repo_root: Path) -> Path:
    path = Path(path_str)
    if not path.is_absolute():
        path = (repo_root / path).resolve()
    else:
        path = path.resolve()
    for part in path.parts:
        if part.lower() == ".codex":
            raise ValueError("Refusing to write inside restricted .codex directory")
    return path


class FsimMcpServer:
    """In-process and stdio JSON-RPC 2.0 MCP server for Super-DDCCSS-WWorld."""

    def __init__(self, repo_root: str | Path | None = None) -> None:
        self.repo_root = _repo_root(repo_root)
        self._aircraft_cache: list[dict[str, Any]] | None = None

    def _catalog(self) -> list[dict[str, Any]]:
        if self._aircraft_cache is None:
            self._aircraft_cache = _load_aircraft_catalog(self.repo_root)
        return self._aircraft_cache

    def tool_definitions(self) -> list[dict[str, Any]]:
        return [
            {
                "name": "fsim_list_aircraft",
                "description": (
                    "List all 35 aircraft in Super-DDCCSS-WWorld with factual roles, payload fits, "
                    "loadouts, carrier CATOBAR/VTOL applicability, aerial refueling, AWACS relay, EW, and airdrop capabilities."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "role": {
                            "type": "string",
                            "description": "Optional role filter (e.g. fighter, tanker, awacs, carrier_catobar, bomber, airlift, electronic_warfare, rotorcraft, uav).",
                        },
                        "carrier_capable": {
                            "type": "boolean",
                            "description": "Optional filter for carrier-capable aircraft (CATOBAR or ship-deck VTOL).",
                        },
                        "tanker_capable": {
                            "type": "boolean",
                            "description": "Optional filter for aerial refueling tankers (KC-135R, KC-46A).",
                        },
                        "include_payload_details": {
                            "type": "boolean",
                            "description": "Include per-payload card details and loadouts (default: true).",
                            "default": True,
                        },
                    },
                    "additionalProperties": False,
                },
            },
            {
                "name": "fsim_list_scenarios",
                "description": (
                    "List all declarative fsim.scenario.v1 mission scenarios in scenarios/ with zh-CN and English "
                    "titles, summaries, recommended view mode (realistic or tacview), aircraft counts, and carrier counts."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "scenarios_dir": {
                            "type": "string",
                            "description": "Optional path to a scenarios directory (defaults to repo scenarios/).",
                        },
                        "view_mode": {
                            "type": "string",
                            "enum": ["realistic", "tacview"],
                            "description": "Optional filter by recommended_view_mode.",
                        },
                    },
                    "additionalProperties": False,
                },
            },
            {
                "name": "fsim_author_scenario",
                "description": (
                    "Construct, validate, and optionally save a declarative fsim.scenario.v1 JSON scenario from "
                    "structured AI-agent parameters or a raw spec dictionary. Checks schema rules and verifies "
                    "aircraft types against the 35-aircraft catalog."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "spec": {
                            "type": "object",
                            "description": "Optional complete fsim.scenario.v1 object to validate and optionally save.",
                        },
                        "id": {"type": "string", "description": "Scenario identifier slug (e.g. custom_bvr_2v2)."},
                        "title_zh": {"type": "string", "description": "Simplified Chinese display title for Viewer Scenario Hub."},
                        "title_en": {"type": "string", "description": "English scenario title."},
                        "summary_zh": {"type": "string", "description": "Simplified Chinese summary for Viewer Scenario Hub."},
                        "summary_en": {"type": "string", "description": "English scenario summary."},
                        "category_zh": {"type": "string", "description": "Optional zh-CN category label."},
                        "recommended_view_mode": {
                            "type": "string",
                            "enum": ["realistic", "tacview"],
                            "default": "realistic",
                        },
                        "duration_s": {"type": "number", "default": 120.0},
                        "seed": {"type": "integer", "default": 42},
                        "weather_preset": {
                            "type": "string",
                            "enum": ["clear", "few", "scattered", "broken", "overcast", "rain"],
                            "default": "scattered",
                        },
                        "sea_state": {"type": "number", "default": 2},
                        "wind_speed_ms": {"type": "number", "default": 4.0},
                        "wind_from_deg": {"type": "number", "default": 270.0},
                        "aircraft": {
                            "type": "array",
                            "items": {"type": "object"},
                            "description": "List of aircraft entries (callsign, type, side, latitude_deg, longitude_deg, altitude_msl_m, airspeed_ms, ...).",
                        },
                        "carriers": {
                            "type": "array",
                            "items": {"type": "object"},
                            "description": "Optional list of CVN carrier specs.",
                        },
                        "datalinks": {
                            "type": "array",
                            "items": {"type": "object"},
                            "description": "Optional list of tactical datalink networks.",
                        },
                        "c2_roles": {
                            "type": "array",
                            "items": {"type": "object"},
                            "description": "Optional list of C2 role bindings.",
                        },
                        "save_path": {
                            "type": "string",
                            "description": "Optional filesystem path where the validated JSON scenario will be written.",
                        },
                    },
                    "additionalProperties": True,
                },
            },
            {
                "name": "fsim_run_scenario",
                "description": (
                    "Run a fsim.scenario.v1 scenario headlessly via fsim.arena (strict Agent isolation, no GUI), "
                    "optionally record an .fsrec flight recording (plus .tact and .carriers.json sidecars), and "
                    "return structured tactical telemetry (kills, hits, fuel transferred, carrier traps, catapult "
                    "launches, detections, C2/Peer events)."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "scenario": {
                            "description": "Scenario ID (e.g. bvr_1v1_fox3, carrier_case1_ops, tanker_refuel_wing), path to .json, or inline fsim.scenario.v1 object.",
                        },
                        "steps": {
                            "type": "integer",
                            "minimum": 1,
                            "description": "Number of simulation steps to run (takes precedence over duration_s).",
                        },
                        "duration_s": {
                            "type": "number",
                            "minimum": 0.01,
                            "description": "Simulated duration in seconds (default 5.0 if steps is omitted).",
                        },
                        "record_path": {
                            "type": "string",
                            "description": "Optional output path for .fsrec recording (also writes .tact and .carriers.json when applicable).",
                        },
                        "weather_override": {
                            "type": "string",
                            "enum": ["clear", "few", "scattered", "broken", "overcast", "rain"],
                        },
                        "loadout_override": {"type": "string"},
                        "seed_override": {"type": "integer"},
                        "scenarios_dir": {"type": "string"},
                        "python_path": {
                            "type": "string",
                            "description": "Optional path to staged build/<preset>/python directory.",
                        },
                    },
                    "required": ["scenario"],
                    "additionalProperties": False,
                },
            },
            {
                "name": "fsim_viewer_launch_args",
                "description": (
                    "Generate exact CLI arguments and shell commands to open flightsim-viewer in Realistic or "
                    "Tacview mode on a recorded .fsrec file, a declarative scenario, or the interactive Scenario Hub. "
                    "Does not launch a GUI process."
                ),
                "inputSchema": {
                    "type": "object",
                    "properties": {
                        "target": {
                            "type": "string",
                            "description": "Path to .fsrec replay, scenario .json, or scenario ID. Omit to launch --hub.",
                        },
                        "view_mode": {
                            "type": "string",
                            "enum": ["realistic", "tacview"],
                            "default": "realistic",
                        },
                        "overlays": {
                            "type": "string",
                            "description": "Optional tactical overlays flag (e.g. all, none, radar,weapon,link,missile).",
                        },
                        "speed": {
                            "type": "number",
                            "default": 1.0,
                            "description": "Replay speed multiplier (default 1.0 real-time).",
                        },
                        "camera": {
                            "type": "string",
                            "enum": ["chase", "orbit", "overview", "free"],
                        },
                        "fullscreen": {
                            "type": "boolean",
                            "default": True,
                        },
                        "window": {
                            "type": "string",
                            "description": "Optional WxH window size when fullscreen is false (e.g. 1920x1080).",
                        },
                        "preset": {
                            "type": "string",
                            "description": "Optional CMake preset name (default auto-detects ucrt64-release).",
                        },
                    },
                    "additionalProperties": False,
                },
            },
        ]

    # ------------------------------------------------------------------
    # Tool implementations
    # ------------------------------------------------------------------

    def tool_list_aircraft(self, args: dict[str, Any]) -> dict[str, Any]:
        catalog = self._catalog()
        role_filter = str(args.get("role") or "").strip().lower()
        carrier_filter = args.get("carrier_capable")
        tanker_filter = args.get("tanker_capable")
        include_details = bool(args.get("include_payload_details", True))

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
            "aircraft": matched,
        }

    def tool_list_scenarios(self, args: dict[str, Any]) -> dict[str, Any]:
        validator = _import_arena_validator(self.repo_root)
        raw_dir = args.get("scenarios_dir")
        sdir = Path(raw_dir).resolve() if raw_dir else (self.repo_root / "scenarios").resolve()
        if not sdir.is_dir():
            raise ValueError(f"Scenarios directory not found: {sdir}")
        view_filter = str(args.get("view_mode") or "").strip().lower()

        rows: list[dict[str, Any]] = []
        for path in sorted(sdir.glob("*.json")):
            try:
                spec = json.loads(path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue
            if validator.validate_spec_standalone(spec):
                continue
            vm = str(spec.get("recommended_view_mode", "realistic"))
            if view_filter and vm.lower() != view_filter:
                continue
            sid = str(spec["id"])
            en_title_fb, en_sum_fb = _SCENARIO_EN_FALLBACKS.get(sid, (sid, ""))
            aircraft = spec.get("aircraft", []) or []
            carriers = spec.get("carriers", []) or []
            ac_types = sorted({str(a.get("type", "")) for a in aircraft})
            has_tanker = any(
                "kc135" in str(a.get("type", "")).lower() or "kc46" in str(a.get("type", "")).lower()
                for a in aircraft
            )
            has_awacs = any(
                "e3g" in str(a.get("type", "")).lower() or "e7a" in str(a.get("type", "")).lower()
                for a in aircraft
            )
            rows.append({
                "id": sid,
                "file": path.name,
                "path": str(path),
                "title_zh": str(spec.get("title_zh", sid)),
                "title_en": str(spec.get("title_en") or en_title_fb),
                "category_zh": str(spec.get("category_zh", "")),
                "summary_zh": str(spec.get("summary_zh", "")),
                "summary_en": str(spec.get("summary_en") or en_sum_fb),
                "recommended_view_mode": vm,
                "duration_s": float(spec.get("duration_s", 180.0)),
                "aircraft_count": len(aircraft),
                "carrier_count": len(carriers),
                "aircraft_types": ac_types,
                "has_tanker": has_tanker,
                "has_awacs": has_awacs,
            })

        return {
            "count": len(rows),
            "scenarios_dir": str(sdir),
            "scenarios": rows,
        }

    def tool_author_scenario(self, args: dict[str, Any]) -> dict[str, Any]:
        validator = _import_arena_validator(self.repo_root)
        known_ids = {row["id"] for row in self._catalog()}

        if isinstance(args.get("spec"), dict):
            spec = json.loads(json.dumps(args["spec"]))
        else:
            sid = str(args.get("id") or "custom_scenario").strip()
            title_en = str(args.get("title_en") or sid).strip()
            title_zh = str(args.get("title_zh") or title_en).strip()
            summary_en = str(args.get("summary_en") or "").strip()
            summary_zh = str(args.get("summary_zh") or summary_en).strip()
            spec = {
                "schema": "fsim.scenario.v1",
                "id": sid,
                "title_zh": title_zh,
                "summary_zh": summary_zh,
                "recommended_view_mode": str(args.get("recommended_view_mode") or "realistic"),
                "duration_s": float(args.get("duration_s", 120.0)),
                "seed": int(args.get("seed", 42)),
                "environment": {
                    "weather_preset": str(args.get("weather_preset") or "scattered"),
                    "sea_state": float(args.get("sea_state", 2)),
                    "wind_speed_ms": float(args.get("wind_speed_ms", 4.0)),
                    "wind_from_deg": float(args.get("wind_from_deg", 270.0)),
                },
                "aircraft": list(args.get("aircraft") or []),
            }
            if args.get("title_en"):
                spec["title_en"] = title_en
            if args.get("summary_en"):
                spec["summary_en"] = summary_en
            if args.get("category_zh"):
                spec["category_zh"] = str(args["category_zh"])
            if args.get("carriers"):
                spec["carriers"] = list(args["carriers"])
            if args.get("datalinks"):
                spec["datalinks"] = list(args["datalinks"])
            if args.get("c2_roles"):
                spec["c2_roles"] = list(args["c2_roles"])

        # Normalize bare aircraft IDs ("f16c" -> "jsbsim:f16c") for ergonomic AI authoring.
        if isinstance(spec.get("aircraft"), list):
            for ac in spec["aircraft"]:
                if isinstance(ac, dict) and isinstance(ac.get("type"), str):
                    t = ac["type"].strip()
                    if t and ":" not in t and t in known_ids:
                        ac["type"] = f"jsbsim:{t}"

        errors = list(validator.validate_spec_standalone(spec))

        # Cross-check aircraft types against the 35-aircraft catalog.
        if known_ids and isinstance(spec.get("aircraft"), list):
            for i, ac in enumerate(spec["aircraft"]):
                if not isinstance(ac, dict):
                    continue
                t = str(ac.get("type", "")).strip()
                base = t.split(":", 1)[1] if t.startswith("jsbsim:") else t
                if base and base not in known_ids:
                    errors.append(f"aircraft[{i}].type {t!r} is not in the 35-aircraft catalog")

        saved_path: str | None = None
        if not errors and args.get("save_path"):
            out = _safe_save_path(str(args["save_path"]), self.repo_root)
            out.parent.mkdir(parents=True, exist_ok=True)
            out.write_text(json.dumps(spec, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            saved_path = str(out)

        return {
            "valid": len(errors) == 0,
            "errors": errors,
            "saved_path": saved_path,
            "spec": spec,
        }

    def tool_run_scenario(self, args: dict[str, Any]) -> dict[str, Any]:
        scenario_arg = args.get("scenario")
        if scenario_arg is None or (isinstance(scenario_arg, str) and not scenario_arg.strip()):
            raise ValueError("scenario parameter is required")

        try:
            arena = _try_import_native_arena(self.repo_root, args.get("python_path"))
        except Exception as exc:
            raise RuntimeError(
                f"Native fsim Python SDK is not available ({exc}). "
                "Build python_package (e.g. fsim --preset ucrt64-release build --target python_package -- -j 3) "
                "or pass python_path pointing to build/<preset>/python."
            ) from exc

        sdir = Path(args["scenarios_dir"]).resolve() if args.get("scenarios_dir") else (self.repo_root / "scenarios").resolve()
        record_path_str = args.get("record_path")
        record_path: Path | None = None
        if record_path_str:
            record_path = _safe_save_path(str(record_path_str), self.repo_root)
            record_path.parent.mkdir(parents=True, exist_ok=True)

        steps_opt = args.get("steps")
        duration_opt = args.get("duration_s")
        if steps_opt is not None:
            steps = int(steps_opt)
            if steps < 1:
                raise ValueError("steps must be >= 1")
            target_duration: float | None = None
        else:
            dur = float(duration_opt if duration_opt is not None else 5.0)
            if not math.isfinite(dur) or dur <= 0.0:
                raise ValueError("duration_s must be positive finite")
            steps = 0
            target_duration = dur

        temp_spec_file: Path | None = None
        try:
            scenario_input: Any = scenario_arg
            if isinstance(scenario_arg, dict):
                validator = _import_arena_validator(self.repo_root)
                errs = validator.validate_spec_standalone(scenario_arg)
                if errs:
                    raise ValueError("Invalid inline scenario spec: " + "; ".join(errs))
                fd, tmp_name = tempfile.mkstemp(prefix="fsim_mcp_scen_", suffix=".json")
                os.close(fd)
                temp_spec_file = Path(tmp_name)
                temp_spec_file.write_text(json.dumps(scenario_arg, ensure_ascii=False, indent=2), encoding="utf-8")
                scenario_input = temp_spec_file

            with arena.ArenaEnv(
                scenario_input,
                world_name="mcp-arena",
                publish=False,
                record_path=record_path,
                weather_override=args.get("weather_override") or None,
                loadout_override=args.get("loadout_override") or None,
                seed_override=args.get("seed_override"),
                scenarios_dir=sdir,
            ) as env:
                dt = max(1e-4, float(env.dt))
                total_steps = steps if steps > 0 else max(1, int(math.ceil((target_duration or 5.0) / dt)))
                done = False
                steps_run = 0
                chunk = min(30, total_steps)
                while steps_run < total_steps and not done:
                    batch = min(chunk, total_steps - steps_run)
                    _obs, _debrief, done, _info = env.step(steps=batch)
                    steps_run += batch
                debrief = env.debrief()
        finally:
            if temp_spec_file is not None:
                try:
                    temp_spec_file.unlink(missing_ok=True)
                except OSError:
                    pass

        sidecars: dict[str, str] = {}
        if record_path is not None:
            sidecars_candidates = (
                ("fsrec", (record_path,)),
                ("tact", (Path(str(record_path) + ".tact"), record_path.with_suffix(".tact"))),
                ("carriers", (Path(str(record_path) + ".carriers.json"), record_path.with_suffix(".carriers.json"))),
                ("debrief", (Path(str(record_path) + ".debrief.json"), record_path.with_suffix(".debrief.json"))),
            )
            for key, cands in sidecars_candidates:
                for cand in cands:
                    if cand.is_file():
                        sidecars[key] = str(cand)
                        break

        result: dict[str, Any] = {
            "scenario_id": debrief.get("scenario_id"),
            "sim_time": debrief.get("sim_time"),
            "steps_run": steps_run,
            "done": bool(done),
            "recording": bool(record_path is not None),
            "record_path": str(record_path) if record_path is not None else None,
            "sidecars": sidecars,
            "kills": debrief.get("kills", []),
            "kills_by_side": debrief.get("kills_by_side", {}),
            "hits": debrief.get("hits", 0),
            "weapons_released": debrief.get("weapons_released", 0),
            "detections": debrief.get("detections", 0),
            "c2_peer_events": debrief.get("c2_peer_events", 0),
            "fuel_transferred_kg": debrief.get("fuel_transferred_kg", 0.0),
            "refuel_status": debrief.get("refuel_status", []),
            "carriers": debrief.get("carriers", []),
            "traps_completed": debrief.get("traps_completed", 0),
            "bolters": debrief.get("bolters", 0),
            "catapult_launches": debrief.get("catapult_launches", 0),
            "wires_caught": debrief.get("wires_caught", []),
            "aircraft": debrief.get("aircraft", {}),
        }
        if record_path is not None and record_path.is_file():
            result["viewer_launch_hint"] = self.tool_viewer_launch_args({
                "target": str(record_path),
                "view_mode": "realistic",
            })
        return result

    def tool_viewer_launch_args(self, args: dict[str, Any]) -> dict[str, Any]:
        view_mode = str(args.get("view_mode") or "realistic").strip().lower()
        if view_mode not in ("realistic", "tacview"):
            raise ValueError(f"view_mode must be 'realistic' or 'tacview', got {view_mode!r}")

        exe, exe_exists = _detect_viewer_executable(self.repo_root, args.get("preset"))
        argv: list[str] = [exe]
        target = str(args.get("target") or "").strip()
        target_kind = "hub"
        sidecars_detected: dict[str, str] = {}

        if not target:
            argv.append("--hub")
        elif target.lower().endswith(".fsrec"):
            target_kind = "replay"
            fsrec_path = Path(target)
            if not fsrec_path.is_absolute():
                fsrec_path = (self.repo_root / fsrec_path).resolve()
            argv.extend(["--replay", str(fsrec_path)])
            speed = float(args.get("speed", 1.0))
            if speed != 1.0:
                argv.extend(["--speed", f"{speed:g}"])
            for key, cands in (
                ("tact", (Path(str(fsrec_path) + ".tact"), fsrec_path.with_suffix(".tact"))),
                ("carriers", (Path(str(fsrec_path) + ".carriers.json"), fsrec_path.with_suffix(".carriers.json"))),
                ("debrief", (Path(str(fsrec_path) + ".debrief.json"), fsrec_path.with_suffix(".debrief.json"))),
            ):
                for cand in cands:
                    if cand.is_file():
                        sidecars_detected[key] = str(cand)
                        break
        else:
            target_kind = "scenario"
            scen_path = Path(target)
            if not scen_path.is_file():
                # Resolve by scenario ID in repo scenarios/
                sdir = self.repo_root / "scenarios"
                matched = None
                if sdir.is_dir():
                    for p in sorted(sdir.glob("*.json")):
                        try:
                            data = json.loads(p.read_text(encoding="utf-8"))
                        except (OSError, ValueError):
                            continue
                        if data.get("id") == target or p.stem == target:
                            matched = p.resolve()
                            break
                scen_path = matched if matched is not None else scen_path
            argv.extend(["--scenario", str(scen_path)])

        argv.extend(["--view-mode", view_mode])
        if args.get("overlays"):
            argv.extend(["--overlays", str(args["overlays"])])
        if args.get("camera"):
            argv.extend(["--camera", str(args["camera"])])
        fullscreen = bool(args.get("fullscreen", True))
        if fullscreen:
            argv.append("--fullscreen")
        elif args.get("window"):
            argv.extend(["--window", str(args["window"])])

        return {
            "executable": exe,
            "executable_exists": exe_exists,
            "target_kind": target_kind,
            "view_mode": view_mode,
            "argv": argv,
            "shell_command": _shell_quote_posix(argv),
            "powershell_command": _shell_quote_powershell(argv),
            "sidecars_detected": sidecars_detected,
        }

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

        # Notifications do not produce a response.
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
                    "capabilities": {"tools": {"listChanged": False}},
                    "serverInfo": {"name": SERVER_NAME, "version": SERVER_VERSION},
                    "instructions": (
                        "Super-DDCCSS-WWorld flight simulation MCP server. Use fsim_list_aircraft to inspect all "
                        "35 JSBSim aircraft, fsim_list_scenarios to browse flagship missions, fsim_author_scenario "
                        "to build/validate fsim.scenario.v1 specs, fsim_run_scenario to execute headlessly and collect "
                        "tactical debrief telemetry, and fsim_viewer_launch_args for Realistic/Tacview playback commands."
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
                    "error": {"code": JSONRPC_INVALID_PARAMS, "message": "tools/call requires string 'name' and object 'arguments'"},
                }
            dispatch = {
                "fsim_list_aircraft": self.tool_list_aircraft,
                "fsim_list_scenarios": self.tool_list_scenarios,
                "fsim_author_scenario": self.tool_author_scenario,
                "fsim_run_scenario": self.tool_run_scenario,
                "fsim_viewer_launch_args": self.tool_viewer_launch_args,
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
    """Read one JSON-RPC message from a binary stream. Returns (payload_bytes, framing)."""
    while True:
        line = stdin_buf.readline()
        if not line:
            return None, "ndjson"
        stripped = line.strip()
        if not stripped:
            continue
        lower = stripped.lower()
        if lower.startswith(b"content-length:"):
            try:
                length = int(stripped.split(b":", 1)[1].strip())
            except ValueError:
                return b"", "content-length"
            # Consume remaining headers until empty line.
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
        header = f"Content-Length: {len(raw)}\r\n\r\n".encode("ascii")
        stdout_buf.write(header)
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


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Super-DDCCSS-WWorld MCP JSON-RPC 2.0 stdio server")
    parser.add_argument("--repo-root", default=None, help="Explicit repository root path")
    parser.add_argument("--describe", action="store_true", help="Print server metadata and tool definitions as JSON and exit")
    args = parser.parse_args(argv)

    server = FsimMcpServer(repo_root=args.repo_root)
    if args.describe:
        print(json.dumps({
            "server": {"name": SERVER_NAME, "version": SERVER_VERSION},
            "tools": server.tool_definitions(),
        }, ensure_ascii=False, indent=2))
        return 0
    return serve_stdio(server)


if __name__ == "__main__":
    raise SystemExit(main())
