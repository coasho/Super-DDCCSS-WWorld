"""AI-era zero-friction scenario arena facade (fsim.scenario.v1).

Three-line usage::

    import fsim.arena as arena
    env = arena.load_scenario("bvr_1v1_fox3", record_path="bvr.fsrec")
    obs, debrief, done, info = env.step()

Strict isolation guarantee:
- Every aircraft is controlled exclusively through its own ``fsim.Agent`` handle.
- The underlying ``fsim.World`` is sealed immediately after scenario setup so no
  stray ``Vehicle`` handle can bypass Agent permissions.
- Actor observations returned by ``observe()`` / ``observe_all()`` / ``reset()`` /
  ``step()`` are constructed solely from Agent reports and assert ``truth == 0``
  on every radar/link track; Referee truth stays strictly separated in
  ``env.referee`` and ``env.debrief()``.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
from typing import Any, Mapping, Sequence

from .agent import Agent, Referee
from .world import (
    AmtiMode,
    DestructionModeV1,
    HOLD,
    Level,
    PatternKind,
    PayloadState,
    RefuelAction,
    RefuelMethod,
    RefuelState,
    ROLE_ADMIN,
    ROLE_AVC,
    ROLE_LRE,
    ROLE_OBSERVER,
    ROLE_QB,
    STRIKE_AUTO_APPROVE,
    STRIKE_AUTO_REJECT,
    STRIKE_REQUIRES_APPROVAL,
    SpeedReference,
    AltitudeReference,
    TaskKind,
    World,
)

SCENARIO_SCHEMA = "fsim.scenario.v1"

VALID_VIEW_MODES = frozenset({"realistic", "tacview"})
VALID_SIDES = frozenset({"blue", "red", "neutral"})
VALID_BEHAVIORS = frozenset({
    "bvr_patrol",
    "awacs_orbit",
    "tanker_orbit",
    "carrier_case1",
    "dogfight",
    "none",
})
VALID_WEATHER_PRESETS = frozenset({"clear", "few", "scattered", "broken", "overcast", "rain"})

_WEATHER_TABLE = {
    "clear": {"cloud_cover": 0.0, "cloud_base_m": 3500.0, "visibility_m": 50000.0, "precipitation": 0.0},
    "few": {"cloud_cover": 0.2, "cloud_base_m": 2400.0, "visibility_m": 45000.0, "precipitation": 0.0},
    "scattered": {"cloud_cover": 0.4, "cloud_base_m": 1800.0, "visibility_m": 38000.0, "precipitation": 0.0},
    "broken": {"cloud_cover": 0.7, "cloud_base_m": 1200.0, "visibility_m": 25000.0, "precipitation": 0.0},
    "overcast": {"cloud_cover": 0.95, "cloud_base_m": 900.0, "visibility_m": 16000.0, "precipitation": 0.1},
    "rain": {"cloud_cover": 1.0, "cloud_base_m": 600.0, "visibility_m": 8000.0, "precipitation": 0.8},
}

_ROLE_MAP = {
    "ADMIN": ROLE_ADMIN,
    "QB": ROLE_QB,
    "AVC": ROLE_AVC,
    "LRE": ROLE_LRE,
    "OBSERVER": ROLE_OBSERVER,
}

_STRIKE_POLICY_MAP = {
    "auto_approve": STRIKE_AUTO_APPROVE,
    "auto_reject": STRIKE_AUTO_REJECT,
    "requires_approval": STRIKE_REQUIRES_APPROVAL,
}

# Factual per-aircraft refueling receptacle / probe-tip coordinates in model-origin body frame (m)
# synchronized 1:1 with src/simulation/mission_systems/refuel/AerialRefuel.cpp (.glb-verified).
_REFUEL_PORT_BODY_M: dict[str, tuple[str, tuple[float, float, float]]] = {
    "a10c": ("boom", (6.35, 0.0, -0.843)),
    "b52h": ("boom", (11.50, 0.0, -1.634)),
    "c17a": ("boom", (13.50, 0.0, -2.599)),
    "e3g": ("boom", (13.50, 0.0, -1.703)),
    "e7a": ("boom", (9.00, 0.0, -1.761)),
    "ec130h": ("boom", (7.00, 0.0, -1.220)),
    "f15c": ("boom", (1.85, -1.12, -0.601)),
    "f16c": ("boom", (-0.85, 0.0, -0.658)),
    "f22a": ("boom", (-1.10, 0.0, -0.982)),
    "f35a": ("boom", (-0.95, 0.0, -1.093)),
    "kc46a": ("boom", (16.50, 0.0, -3.208)),
    "rc135w": ("boom", (12.50, 0.0, -2.427)),
    "ea18g": ("drogue", (7.60, 0.95, -0.70)),
    "fa18c": ("drogue", (6.90, 1.13, -0.68)),
    "gripen": ("drogue", (4.85, -1.15, -0.72)),
    "j10a": ("drogue", (6.80, 1.13, -0.82)),
    "j20a": ("drogue", (8.20, 1.17, -0.92)),
    "mirage2000": ("drogue", (6.10, 1.09, -0.66)),
    "rafale": ("drogue", (6.00, 1.09, -0.72)),
    "su57": ("drogue", (8.00, -1.31, -0.88)),
    "typhoon": ("drogue", (6.50, 1.11, -0.78)),
}

_TANKER_PIVOT_BODY_M: dict[str, tuple[float, float, float]] = {
    "kc135r": (-15.0, 0.0, 0.42),
    "kc46a": (-19.5, 0.0, 0.96),
}


def _aircraft_id_from_type(ac_type: str) -> str:
    s = ac_type.strip().lower()
    if ":" in s:
        s = s.split(":", 1)[1]
    return s


def _solve_hose_catenary(payout_m: float, alt_m: float, tas_ms: float) -> tuple[float, float]:
    """Return (aft_m, drop_m) matching AerialRefuel.cpp::solveHoseCatenary."""
    L = max(payout_m, 0.1)
    h_km = max(alt_m, 0.0) * 1e-3
    rho = 1.225 * math.exp(-h_km / 8.5) if h_km <= 11.0 else 0.3639 * math.exp(-(h_km - 11.0) / 6.34)
    v = max(tas_ms if math.isfinite(tas_ms) else 180.0, 35.0)
    q = 0.5 * rho * v * v
    tension = max(q * 0.28 + 0.25 * q * 0.03 * math.pi * 0.08 * L, 250.0)
    weight = 38.0 * 9.80665 + 0.5 * 11.5 * 9.80665 * L
    ang = max(math.radians(4.0), min(math.radians(55.0), math.atan2(weight, tension)))
    return (L * math.cos(ang), L * math.sin(ang))


@dataclass(frozen=True)
class ScenarioInfo:
    """Compact summary of one discovered ``fsim.scenario.v1`` file."""

    id: str
    title_zh: str
    title_en: str
    summary_zh: str
    category_zh: str
    recommended_view_mode: str
    duration_s: float
    aircraft_count: int
    teams: tuple[str, ...]
    path: Path


def find_scenarios_dir(root: str | Path | None = None) -> Path:
    """Locate the repository or installed ``scenarios/`` directory."""
    candidates: list[Path] = []
    if root is not None:
        p = Path(root)
        candidates.extend([p, p / "scenarios"])
    cwd = Path.cwd()
    here = Path(__file__).resolve()
    candidates.extend([
        cwd / "scenarios",
        here.parent.parent.parent / "scenarios",
        here.parent.parent.parent.parent / "scenarios",
    ])
    for cand in candidates:
        if cand.is_dir() and any(cand.glob("*.json")):
            return cand.resolve()
    for cand in candidates:
        if cand.is_dir():
            return cand.resolve()
    return (here.parent.parent.parent / "scenarios").resolve()


def validate_scenario(spec: Mapping[str, Any]) -> list[str]:
    """Validate a decoded ``fsim.scenario.v1`` dict. Returns a list of error strings (empty = valid)."""
    errors: list[str] = []
    if not isinstance(spec, Mapping):
        return ["scenario root must be a JSON object"]

    if spec.get("schema") != SCENARIO_SCHEMA:
        errors.append(f"schema must be {SCENARIO_SCHEMA!r}, got {spec.get('schema')!r}")
    if not isinstance(spec.get("id"), str) or not spec["id"].strip():
        errors.append("id must be a non-empty string")
    if not isinstance(spec.get("title_zh"), str) or not spec["title_zh"].strip():
        errors.append("title_zh must be a non-empty string")
    if not isinstance(spec.get("summary_zh"), str):
        errors.append("summary_zh must be a string")

    rec_vm = spec.get("recommended_view_mode", "realistic")
    if rec_vm not in VALID_VIEW_MODES:
        errors.append(f"recommended_view_mode must be one of {sorted(VALID_VIEW_MODES)}, got {rec_vm!r}")

    duration_s = spec.get("duration_s", 180.0)
    if not isinstance(duration_s, (int, float)) or not math.isfinite(duration_s) or duration_s <= 0.0:
        errors.append("duration_s must be a positive finite number")

    env = spec.get("environment")
    if env is not None:
        if not isinstance(env, Mapping):
            errors.append("environment must be an object")
        else:
            wp = env.get("weather_preset")
            if wp is not None and wp not in VALID_WEATHER_PRESETS:
                errors.append(f"environment.weather_preset must be one of {sorted(VALID_WEATHER_PRESETS)}, got {wp!r}")
            sea = env.get("sea_state")
            if sea is not None and (not isinstance(sea, (int, float)) or sea < 0 or sea > 6):
                errors.append("environment.sea_state must be within [0, 6]")

    aircraft = spec.get("aircraft")
    if not isinstance(aircraft, list) or len(aircraft) == 0:
        errors.append("aircraft must be a non-empty list")
        return errors

    callsigns: set[str] = set()
    for idx, ac in enumerate(aircraft):
        pfx = f"aircraft[{idx}]"
        if not isinstance(ac, Mapping):
            errors.append(f"{pfx} must be an object")
            continue
        cs = ac.get("callsign")
        if not isinstance(cs, str) or not cs.strip():
            errors.append(f"{pfx}.callsign must be a non-empty string")
        elif cs in callsigns:
            errors.append(f"{pfx}.callsign duplicate {cs!r}")
        else:
            callsigns.add(cs)
        ac_type = ac.get("type")
        if not isinstance(ac_type, str) or not ac_type.strip():
            errors.append(f"{pfx}.type must be a non-empty string")
        side = ac.get("side", "neutral")
        if side not in VALID_SIDES:
            errors.append(f"{pfx}.side must be one of {sorted(VALID_SIDES)}, got {side!r}")
        lat = ac.get("latitude_deg")
        lon = ac.get("longitude_deg")
        alt = ac.get("altitude_msl_m")
        spd = ac.get("airspeed_ms")
        if not isinstance(lat, (int, float)) or not (-90.0 <= lat <= 90.0):
            errors.append(f"{pfx}.latitude_deg must be in [-90, 90]")
        if not isinstance(lon, (int, float)) or not (-180.0 <= lon <= 180.0):
            errors.append(f"{pfx}.longitude_deg must be in [-180, 180]")
        if not isinstance(alt, (int, float)) or not math.isfinite(alt) or alt < -500.0 or alt > 60000.0:
            errors.append(f"{pfx}.altitude_msl_m must be in [-500, 60000]")
        if not isinstance(spd, (int, float)) or not math.isfinite(spd) or spd < 0.0 or spd > 1500.0:
            errors.append(f"{pfx}.airspeed_ms must be in [0, 1500]")
        ff = ac.get("fuel_fraction", 0.8)
        if not isinstance(ff, (int, float)) or not (0.01 <= ff <= 1.0):
            errors.append(f"{pfx}.fuel_fraction must be in [0.01, 1.0]")
        beh = ac.get("behavior", "none")
        if beh not in VALID_BEHAVIORS:
            errors.append(f"{pfx}.behavior must be one of {sorted(VALID_BEHAVIORS)}, got {beh!r}")

    datalinks = spec.get("datalinks", [])
    if not isinstance(datalinks, list):
        errors.append("datalinks must be a list")
    else:
        for idx, dl in enumerate(datalinks):
            if not isinstance(dl, Mapping):
                errors.append(f"datalinks[{idx}] must be an object")
                continue
            members = dl.get("members", [])
            if not isinstance(members, list):
                errors.append(f"datalinks[{idx}].members must be a list")
                continue
            for m in members:
                if m not in callsigns:
                    errors.append(f"datalinks[{idx}] references unknown callsign {m!r}")

    c2_roles = spec.get("c2_roles", [])
    if not isinstance(c2_roles, list):
        errors.append("c2_roles must be a list")
    else:
        for idx, role in enumerate(c2_roles):
            if not isinstance(role, Mapping):
                errors.append(f"c2_roles[{idx}] must be an object")
                continue
            cs = role.get("callsign")
            if cs not in callsigns:
                errors.append(f"c2_roles[{idx}] references unknown callsign {cs!r}")
            rname = str(role.get("role", "QB")).upper()
            if rname not in _ROLE_MAP:
                errors.append(f"c2_roles[{idx}].role unknown {rname!r}")
            for sub in role.get("subordinates", []):
                if sub not in callsigns:
                    errors.append(f"c2_roles[{idx}] references unknown subordinate {sub!r}")

    return errors


def load_scenario_spec(id_or_path: str | Path, scenarios_dir: str | Path | None = None) -> dict[str, Any]:
    """Load and strictly validate a ``fsim.scenario.v1`` scenario by id, stem, or path."""
    raw = Path(id_or_path)
    target: Path | None = None
    if raw.is_file():
        target = raw.resolve()
    else:
        sdir = find_scenarios_dir(scenarios_dir)
        direct = sdir / (str(id_or_path) if str(id_or_path).endswith(".json") else f"{id_or_path}.json")
        if direct.is_file():
            target = direct.resolve()
        else:
            for cand in sorted(sdir.glob("*.json")):
                try:
                    data = json.loads(cand.read_text(encoding="utf-8"))
                except (OSError, ValueError):
                    continue
                if data.get("id") == str(id_or_path) or cand.stem == str(id_or_path):
                    target = cand.resolve()
                    break
    if target is None:
        raise FileNotFoundError(f"scenario not found: {id_or_path!r}")

    spec = json.loads(target.read_text(encoding="utf-8"))
    errs = validate_scenario(spec)
    if errs:
        raise ValueError(f"invalid scenario {target}: " + "; ".join(errs))
    spec["_source_path"] = str(target)
    return spec


def list_scenarios(scenarios_dir: str | Path | None = None) -> list[ScenarioInfo]:
    """List every valid ``fsim.scenario.v1`` file in ``scenarios/`` sorted by filename."""
    sdir = find_scenarios_dir(scenarios_dir)
    if not sdir.is_dir():
        return []
    out: list[ScenarioInfo] = []
    for path in sorted(sdir.glob("*.json")):
        try:
            spec = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if validate_scenario(spec):
            continue
        teams = tuple(str(t.get("id", "")) for t in spec.get("teams", []) if isinstance(t, Mapping))
        out.append(ScenarioInfo(
            id=spec["id"],
            title_zh=spec.get("title_zh", spec["id"]),
            title_en=spec.get("title_en", spec["id"]),
            summary_zh=spec.get("summary_zh", ""),
            category_zh=spec.get("category_zh", ""),
            recommended_view_mode=spec.get("recommended_view_mode", "realistic"),
            duration_s=float(spec.get("duration_s", 180.0)),
            aircraft_count=len(spec.get("aircraft", ())),
            teams=teams,
            path=path.resolve(),
        ))
    return out


def _resolve_loadout_override(ac_spec: Mapping[str, Any], override: str | None) -> str:
    base = str(ac_spec.get("loadout", "") or "")
    if not override:
        return base
    ov = override.strip().lower()
    if ov in ("clean", "none"):
        return ""
    if ov == "external_tanks":
        return "external tanks"
    if ov == "air_superiority":
        return base if base else "air superiority"
    return override


def _wrap_angle_rad(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


_EARTH_MEAN_R = 6371008.8


def _resolve_carrier_class_geom(name: str) -> dict[str, Any]:
    """Exact 1:1 per-class carrier geometry mirror of include/fsim/Carrier.h::makeCarrierGeometry."""
    norm = "".join(ch.lower() for ch in str(name or "") if ch.isalnum())

    def _stobar_spots(length_m: float) -> tuple[tuple[float, float, float], ...]:
        bow_x = 0.5 * length_m
        defs = (
            (105.0, 0.0, 5.5),    # C1: Short bow starboard (105 m)
            (105.0, 2.2, -5.5),   # C2: Short bow port (105 m)
            (195.0, 3.2, -5.0),   # C3: Heavy waist port (195 m)
        )
        out = []
        for run_m, hdg_deg, end_y in defs:
            rad = math.radians(hdg_deg)
            sx = bow_x - run_m * math.cos(rad)
            sy = end_y - run_m * math.sin(rad)
            out.append((sx, sy, hdg_deg))
        return tuple(out)

    if any(t in norm for t in ("liaoning", "cv16", "type001", "kuznetsov")) or norm in ("16", "001"):
        L = 304.5
        return {
            "class": "cv16", "length_m": L, "deck_height_msl_m": 17.5,
            "angled_deck_deg": -7.0, "ramp_start_x": -152.25, "ramp_start_y": 2.0,
            "wire_center_from_ramp_m": 60.0, "wire_spacing_m": 12.0, "wire_count": 4, "target_wire_idx": 2,
            "is_stobar": True, "ski_jump_length_m": 54.0, "ski_jump_start_x": 0.5 * L - 54.0, "ski_jump_exit_deg": 14.0,
            "catapult_tracks": (), "stobar_spots": _stobar_spots(L),
        }
    if any(t in norm for t in ("shandong", "cv17", "type002")) or norm in ("17", "002"):
        L = 308.0
        return {
            "class": "cv17", "length_m": L, "deck_height_msl_m": 17.5,
            "angled_deck_deg": -7.0, "ramp_start_x": -154.0, "ramp_start_y": 2.0,
            "wire_center_from_ramp_m": 60.0, "wire_spacing_m": 12.0, "wire_count": 4, "target_wire_idx": 2,
            "is_stobar": True, "ski_jump_length_m": 54.0, "ski_jump_start_x": 0.5 * L - 54.0, "ski_jump_exit_deg": 12.0,
            "catapult_tracks": (), "stobar_spots": _stobar_spots(L),
        }
    if any(t in norm for t in ("fujian", "cv18", "type003")) or norm in ("18", "003"):
        return {
            "class": "cv18", "length_m": 316.0, "deck_height_msl_m": 19.2,
            "angled_deck_deg": -8.5, "ramp_start_x": -158.0, "ramp_start_y": 2.0,
            "wire_center_from_ramp_m": 58.0, "wire_spacing_m": 12.0, "wire_count": 4, "target_wire_idx": 2,
            "is_stobar": False, "ski_jump_length_m": 0.0, "ski_jump_start_x": 0.0, "ski_jump_exit_deg": 0.0,
            "catapult_tracks": ((52.0, 9.0, 0.0), (48.0, -7.0, -1.5), (-52.0, -17.0, -6.0)),
            "stobar_spots": (),
        }
    if any(t in norm for t in ("ford", "kennedy", "cvn78", "cvn79", "cvn80", "cvn81")) or norm in ("78", "79"):
        return {
            "class": "cvn78", "length_m": 337.0, "deck_height_msl_m": 20.1,
            "angled_deck_deg": -9.0, "ramp_start_x": -168.5, "ramp_start_y": 1.5,
            "wire_center_from_ramp_m": 55.0, "wire_spacing_m": 12.2, "wire_count": 3, "target_wire_idx": 1,
            "is_stobar": False, "ski_jump_length_m": 0.0, "ski_jump_start_x": 0.0, "ski_jump_exit_deg": 0.0,
            "catapult_tracks": ((66.0, 10.0, 0.0), (62.0, -6.5, -1.5), (-46.0, -14.0, -5.5), (-60.0, -23.5, -8.5)),
            "stobar_spots": (),
        }
    if any(t in norm for t in ("reagan", "bush", "cvn76", "cvn77")) or norm in ("76", "77"):
        return {
            "class": "cvn76", "length_m": 332.8, "deck_height_msl_m": 20.1,
            "angled_deck_deg": -9.15, "ramp_start_x": -166.4, "ramp_start_y": 1.5,
            "wire_center_from_ramp_m": 55.0, "wire_spacing_m": 12.2, "wire_count": 3, "target_wire_idx": 1,
            "is_stobar": False, "ski_jump_length_m": 0.0, "ski_jump_start_x": 0.0, "ski_jump_exit_deg": 0.0,
            "catapult_tracks": ((62.0, 9.5, 0.0), (58.0, -6.5, -1.5), (-48.0, -13.5, -5.5), (-62.0, -22.5, -8.5)),
            "stobar_spots": (),
        }
    return {
        "class": "cvn68", "length_m": 332.8, "deck_height_msl_m": 20.1,
        "angled_deck_deg": -9.15, "ramp_start_x": -166.4, "ramp_start_y": 1.5,
        "wire_center_from_ramp_m": 55.0, "wire_spacing_m": 12.2, "wire_count": 4, "target_wire_idx": 2,
        "is_stobar": False, "ski_jump_length_m": 0.0, "ski_jump_start_x": 0.0, "ski_jump_exit_deg": 0.0,
        "catapult_tracks": ((62.0, 9.5, 0.0), (58.0, -6.5, -1.5), (-48.0, -13.5, -5.5), (-62.0, -22.5, -8.5)),
        "stobar_spots": (),
    }


def _carrier_deck_height_local_m(geom: Mapping[str, Any], x: float) -> float:
    base_h = float(geom["deck_height_msl_m"])
    if not geom.get("is_stobar"):
        return base_h
    L = float(geom["ski_jump_length_m"])
    x0 = float(geom["ski_jump_start_x"])
    if L <= 1.0 or x <= x0:
        return base_h
    u = max(0.0, min(1.0, (x - x0) / L))
    tan_exit = math.tan(math.radians(float(geom["ski_jump_exit_deg"])))
    return base_h + L * tan_exit * (0.25 * u * u + (1.0 / 6.0) * u * u * u)


def _carrier_target_wire_along_m(geom: Mapping[str, Any]) -> float:
    n = int(geom["wire_count"])
    idx = int(geom["target_wire_idx"])
    return float(geom["wire_center_from_ramp_m"]) + (idx - 0.5 * (n - 1)) * float(geom["wire_spacing_m"])


def _ship_local_to_geodetic(cst: Any, local: tuple[float, float, float]) -> tuple[float, float, float]:
    """Convert ship-body (x fwd, y stbd, z down) meters into (lat_deg, lon_deg, alt_msl_m)."""
    R = cst.rotation_ship_to_ned
    lx, ly, lz = local
    dN = R[0] * lx + R[1] * ly + R[2] * lz
    dE = R[3] * lx + R[4] * ly + R[5] * lz
    dD = R[6] * lx + R[7] * ly + R[8] * lz
    c_lat = max(math.cos(cst.latitude_rad), 1e-6)
    lat_rad = cst.latitude_rad + dN / _EARTH_MEAN_R
    lon_rad = cst.longitude_rad + dE / (_EARTH_MEAN_R * c_lat)
    alt_m = cst.altitude_msl_m - dD
    return math.degrees(lat_rad), math.degrees(lon_rad), alt_m


def _angled_to_ship_xy(
    along_m: float,
    cross_m: float,
    angled_deg: float = -9.15,
    ramp_start_x: float = -166.4,
    ramp_start_y: float = 1.5,
) -> tuple[float, float]:
    a = math.radians(angled_deg)
    ca, sa = math.cos(a), math.sin(a)
    sx = ramp_start_x + along_m * ca - cross_m * sa
    sy = ramp_start_y + along_m * sa + cross_m * ca
    return sx, sy


class ArenaEnv:
    """Declarative multi-aircraft scenario environment with strict Agent isolation (truth == 0).

    - ``env.agents`` maps ``callsign -> fsim.Agent`` (strict own-platform & modeled sensor/link views).
    - ``env.referee`` exposes the read-only ``fsim.Referee`` separately for scoring & debrief.
    - ``env.step(actions=None, steps=1)`` applies optional agent-scoped actions plus autonomous baseline
      behaviors strictly via Agent handles, advances native physics, and returns
      ``(observations, debrief_status, done, info)``.
    """

    def __init__(
        self,
        spec: Mapping[str, Any] | str | Path,
        *,
        world_name: str | None = None,
        publish: bool = False,
        record_path: str | Path | None = None,
        record_interval_s: float = 0.05,
        live_carriers_path: str | Path | None = None,
        weather_override: str | None = None,
        loadout_override: str | None = None,
        seed_override: int | None = None,
        dt_override: float | None = None,
        frame_skip_override: int | None = None,
        scenarios_dir: str | Path | None = None,
        auto_reset: bool = True,
    ):
        if isinstance(spec, (str, Path)):
            self._spec = load_scenario_spec(spec, scenarios_dir=scenarios_dir)
        else:
            errs = validate_scenario(spec)
            if errs:
                raise ValueError("invalid scenario spec: " + "; ".join(errs))
            self._spec = dict(spec)

        self._world_name = world_name or f"arena-{self._spec['id']}"
        self._publish = bool(publish)
        self._record_path = str(record_path) if record_path is not None else None
        self._record_interval_s = float(record_interval_s)
        self._live_carriers_path = str(live_carriers_path) if live_carriers_path is not None else None
        self._weather_override = weather_override
        self._loadout_override = loadout_override
        self._seed_override = seed_override
        self._dt_override = dt_override
        self._frame_skip_override = frame_skip_override

        self._world: World | None = None
        self._referee: Referee | None = None
        self._agents: dict[str, Agent] = {}
        self._agent_meta: dict[str, dict[str, Any]] = {}
        self._behavior_state: dict[str, dict[str, Any]] = {}
        self._carrier_ids: dict[str, int] = {}
        self._vehicle_ids: dict[str, int] = {}
        self._vehicle_slots: dict[str, int] = {}
        self._pending_catapults: list[dict[str, Any]] = []
        self._carrier_frames: list[dict[str, Any]] = []
        self._last_carrier_record_s: float = -1e9
        self._last_live_carrier_write_s: float = -1e9
        self._closed = False

        if auto_reset:
            self.reset()

    @property
    def spec(self) -> dict[str, Any]:
        return self._spec

    @property
    def scenario_id(self) -> str:
        return str(self._spec["id"])

    @property
    def agents(self) -> dict[str, Agent]:
        """Mapping ``callsign -> fsim.Agent`` (strictly permission-scoped, truth == 0)."""
        return dict(self._agents)

    @property
    def referee(self) -> Referee:
        """Read-only ``fsim.Referee`` handle kept strictly outside actor observations."""
        if self._referee is None:
            raise RuntimeError("ArenaEnv is closed or not reset")
        return self._referee

    @property
    def sim_time(self) -> float:
        return 0.0 if self._world is None else float(self._world.time)

    @property
    def step_seconds(self) -> float:
        return 0.0 if self._world is None else float(self._world.step_seconds)

    @property
    def dt(self) -> float:
        return self.step_seconds if self.step_seconds > 0.0 else (1.0 / 60.0)

    @property
    def carriers(self) -> dict[str, int]:
        """Mapping ``spec_carrier_id -> native CarrierId`` for all spawned dynamic carriers."""
        return dict(self._carrier_ids)

    def reset(self, *, seed: int | None = None) -> dict[str, dict[str, Any]]:
        """Rebuild a fresh isolated World from the declarative spec, seal it, and return initial legal observations."""
        self.close()
        self._closed = False

        wcfg = self._spec.get("world", {}) or {}
        dt = float(self._dt_override if self._dt_override is not None else wcfg.get("dt", 1.0 / 120.0))
        frame_skip = int(self._frame_skip_override if self._frame_skip_override is not None else wcfg.get("frame_skip", 2))
        use_seed = int(seed if seed is not None else (
            self._seed_override if self._seed_override is not None else wcfg.get("seed", 1)
        ))
        destruction_mode = wcfg.get("destruction_mode", "lightweight_debris")

        world_kwargs: dict[str, Any] = {
            "name": self._world_name,
            "dt": dt,
            "frame_skip": frame_skip,
            "seed": use_seed,
            "publish": self._publish,
            "destruction_mode": destruction_mode,
        }
        if self._record_path:
            world_kwargs["record_path"] = self._record_path
            world_kwargs["record_interval_s"] = self._record_interval_s

        world = World(**world_kwargs)
        self._apply_environment(world)

        vehicles_by_cs: dict[str, Any] = {}
        self._agents = {}
        self._agent_meta = {}
        self._behavior_state = {}
        self._carrier_ids = {}
        self._vehicle_ids = {}
        self._vehicle_slots = {}
        self._pending_catapults = []
        self._carrier_frames = []
        self._last_carrier_record_s = -1e9
        self._last_live_carrier_write_s = -1e9

        env_cfg = self._spec.get("environment", {}) or {}
        env_sea_state = int(env_cfg.get("sea_state", 3))
        wind_dir_deg = float(env_cfg.get("wind_direction_deg", 0.0))
        wind_speed_ms = float(env_cfg.get("wind_speed_ms", 0.0))
        wind_from_rad = math.radians(wind_dir_deg)
        wind_to_n = -wind_speed_ms * math.cos(wind_from_rad)
        wind_to_e = -wind_speed_ms * math.sin(wind_from_rad)

        # Spawn dynamic 6-DOF sea-surface aircraft carriers BEFORE vehicles so deck contact & catapults bind cleanly
        for c_idx, c_spec in enumerate(self._spec.get("carriers", []) or []):
            c_key = str(c_spec.get("id", f"cvn-{c_idx + 1}"))
            cid = world.add_carrier(
                name=str(c_spec.get("name", c_key)),
                latitude_deg=float(c_spec.get("latitude_deg", 0.0)),
                longitude_deg=float(c_spec.get("longitude_deg", 0.0)),
                heading_deg=float(c_spec.get("heading_deg", 0.0)),
                speed_ms=float(c_spec.get("speed_ms", 12.0)),
                sea_state=int(c_spec.get("sea_state", env_sea_state)),
                wave_direction_deg=c_spec.get("wave_direction_deg"),
                seed=int(c_spec.get("seed", 0x43564E3738 + c_idx)),
            )
            self._carrier_ids[c_key] = cid

        for slot_idx, ac in enumerate(self._spec["aircraft"]):
            cs = str(ac["callsign"])
            ac_type = str(ac["type"])
            if ":" not in ac_type:
                ac_type = f"jsbsim:{ac_type}"
            beh = str(ac.get("behavior", "none"))
            bparams = dict(ac.get("behavior_params", {}) or {})
            lat_deg = float(ac["latitude_deg"])
            lon_deg = float(ac["longitude_deg"])
            alt_m = float(ac["altitude_msl_m"])
            hdg_deg = float(ac.get("heading_deg", 0.0))
            spd_ms = float(ac["airspeed_ms"])
            on_ground = bool(ac.get("on_ground", False))

            # Authoritative carrier deck / Case I glideslope spawn positioning from live CarrierState
            cid_for_ac = 0
            c_geom_for_ac: dict[str, Any] | None = None
            if beh == "carrier_case1":
                c_key = str(bparams.get("carrier_id", ""))
                cid_for_ac = self._carrier_ids.get(c_key, next(iter(self._carrier_ids.values()), 0))
                if cid_for_ac:
                    cst = world.carrier_state(cid_for_ac)
                    if cst is not None:
                        c_geom_for_ac = _resolve_carrier_class_geom(cst.name)
                    phase = str(bparams.get("phase", "")).lower()
                    if cst is not None and c_geom_for_ac is not None and phase in ("catapult", "stobar"):
                        is_stobar_launch = (phase == "stobar") or bool(c_geom_for_ac["is_stobar"])
                        if is_stobar_launch and c_geom_for_ac["stobar_spots"]:
                            spots = c_geom_for_ac["stobar_spots"]
                            spot_idx = int(bparams.get("stobar_spot", bparams.get("catapult_index", 0))) % len(spots)
                            cx, cy, c_hdg_off = spots[spot_idx]
                        else:
                            tracks = c_geom_for_ac["catapult_tracks"]
                            cat_idx = int(bparams.get("catapult_index", 0)) % max(1, len(tracks))
                            cx, cy, c_hdg_off = tracks[cat_idx]
                        local_deck_h = _carrier_deck_height_local_m(c_geom_for_ac, cx)
                        lat_deg, lon_deg, deck_alt = _ship_local_to_geodetic(cst, (cx, cy, -local_deck_h))
                        gear_off_m = 2.2 if _aircraft_id_from_type(ac_type) == "su27s" else 2.1
                        alt_m = deck_alt + gear_off_m
                        hdg_deg = (math.degrees(cst.steady_heading_rad) + c_hdg_off) % 360.0
                        spd_ms = 0.0
                        on_ground = True
                    elif cst is not None and c_geom_for_ac is not None and phase == "approach":
                        range_aft_m = float(bparams.get("range_aft_m", 1350.0))
                        gs_deg = float(bparams.get("glideslope_deg", 3.5))
                        init_tas = float(bparams.get("target_speed_ms", spd_ms or 69.0))
                        aim_along = _carrier_target_wire_along_m(c_geom_for_ac)
                        sx, sy = _angled_to_ship_xy(
                            aim_along - range_aft_m,
                            0.0,
                            cst.angled_deck_deg,
                            c_geom_for_ac["ramp_start_x"],
                            c_geom_for_ac["ramp_start_y"],
                        )
                        start_h = 2.65 + range_aft_m * math.tan(math.radians(gs_deg))
                        lat_deg, lon_deg, alt_m = _ship_local_to_geodetic(cst, (sx, sy, -(cst.deck_height_msl_m + start_h)))
                        final_course = (cst.yaw_rad + math.radians(cst.angled_deck_deg)) % (2.0 * math.pi)
                        u_n, u_e = math.cos(final_course), math.sin(final_course)
                        smw_n = cst.velocity_ned_ms[0] - wind_to_n
                        smw_e = cst.velocity_ned_ms[1] - wind_to_e
                        rel_mag = init_tas - (smw_n * u_n + smw_e * u_e)
                        hdg_deg = math.degrees(math.atan2(smw_e + rel_mag * u_e, smw_n + rel_mag * u_n)) % 360.0
                        spd_ms = init_tas
                        on_ground = False

            v = world.create_vehicle(
                name=cs,
                type=ac_type,
                latitude_deg=lat_deg,
                longitude_deg=lon_deg,
                altitude_msl_m=alt_m,
                heading_deg=hdg_deg,
                airspeed_ms=spd_ms,
                on_ground=on_ground,
                fuel_fraction=float(ac.get("fuel_fraction", 0.8)),
            )
            loadout = _resolve_loadout_override(ac, self._loadout_override)
            if loadout:
                try:
                    v.load_loadout(loadout)
                except Exception:
                    # Fallback cleanly if an override loadout label is not authored for a non-combat airframe (e.g., AWACS/tanker)
                    pass
            world.set_strike_policy(v, STRIKE_AUTO_APPROVE)

            # Configure carrier deck catapult / STOBAR wheel chocks / tailhook BEFORE sealing the World
            if beh == "carrier_case1" and cid_for_ac:
                phase = str(bparams.get("phase", "")).lower()
                if phase in ("catapult", "stobar"):
                    is_stobar_launch = (phase == "stobar") or bool(c_geom_for_ac and c_geom_for_ac["is_stobar"])
                    idx_lim = 3 if is_stobar_launch else max(1, len(c_geom_for_ac["catapult_tracks"]) if c_geom_for_ac else 4)
                    raw_idx = int(bparams.get("stobar_spot", bparams.get("catapult_index", 0))) if is_stobar_launch else int(bparams.get("catapult_index", 0))
                    cat_idx = raw_idx % idx_lim
                    end_spd = 0.0 if is_stobar_launch else float(bparams.get("target_end_airspeed_ms", 76.0))
                    if world.carrier_deck_telemetry(v) is not None and world.arm_carrier_catapult(v, cat_idx, end_spd):
                        self._pending_catapults.append({
                            "callsign": cs,
                            "vehicle_id": int(v.id),
                            "fire_delay_s": float(bparams.get("fire_delay_s", 1.0)),
                            "fired": False,
                        })
                elif phase == "approach" and bool(bparams.get("hook_down", True)):
                    world.set_carrier_hook(v, deploy=True, immediate=True)

            vehicles_by_cs[cs] = v
            self._vehicle_ids[cs] = int(v.id)
            self._vehicle_slots[cs] = slot_idx
            self._agent_meta[cs] = {
                "side": str(ac.get("side", "neutral")),
                "type": ac_type,
                "behavior": beh,
                "behavior_params": bparams,
                "carrier_native_id": cid_for_ac,
                "initial_latitude_deg": lat_deg,
                "initial_longitude_deg": lon_deg,
                "initial_heading_deg": hdg_deg,
                "initial_altitude_m": alt_m,
                "initial_speed_ms": spd_ms,
            }

        # Configure modeled RF datalink nets & Data Dissemination Plans
        for dl in self._spec.get("datalinks", []) or []:
            net_spec: dict[str, Any] = {}
            if "range_m" in dl:
                net_spec["range_m"] = float(dl["range_m"])
            net_id = world.create_net(str(dl.get("name", "link")), **net_spec)
            dissem = dl.get("dissemination", {}) or {}
            pos_p = float(dissem.get("position_period_s", 1.0))
            st_p = float(dissem.get("status_period_s", 2.0))
            trk_p = float(dissem.get("tracks_period_s", 1.0))
            for member in dl.get("members", []) or []:
                veh = vehicles_by_cs.get(member)
                if veh is not None:
                    world.join_net(veh, net_id)
                    world.set_dissemination(veh, position_period_s=pos_p, status_period_s=st_p, tracks_period_s=trk_p)

        # Create permission-scoped Agent handle per aircraft BEFORE sealing the World
        for cs, veh in vehicles_by_cs.items():
            self._agents[cs] = world.create_agent(veh, cs)

        # Apply C2 roles & strike policies through modeled DMS / World planning
        for c2 in self._spec.get("c2_roles", []) or []:
            cs = str(c2["callsign"])
            role_id = _ROLE_MAP.get(str(c2.get("role", "QB")).upper(), ROLE_QB)
            policy_id = _STRIKE_POLICY_MAP.get(str(c2.get("strike_policy", "auto_approve")).lower(), STRIKE_AUTO_APPROVE)
            c2_agent = self._agents.get(cs)
            sub_systems = []
            for sub in c2.get("subordinates", []) or []:
                sub_veh = vehicles_by_cs.get(sub)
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

        # Seal the World: from here on, zero unsealed Vehicle handles remain reachable!
        self._world = world.seal()
        self._referee = self._world.referee()
        vehicles_by_cs.clear()

        # Activate initial autonomous baseline behaviors purely via Agent handles
        for cs, agent in self._agents.items():
            self._init_behavior(cs, agent)

        self._record_carrier_snapshot(force=True)
        return self.observe_all()

    def _apply_environment(self, world: World) -> None:
        env = dict(self._spec.get("environment", {}) or {})
        preset = self._weather_override or env.get("weather_preset")
        changes: dict[str, float] = {}
        if preset in _WEATHER_TABLE:
            changes.update(_WEATHER_TABLE[preset])
        for key in (
            "cloud_cover",
            "cloud_base_m",
            "visibility_m",
            "wind_direction_deg",
            "wind_speed_ms",
            "wind_gust_ms",
            "turbulence",
            "precipitation",
            "humidity",
            "temperature_sl_k",
            "pressure_sl_pa",
        ):
            if key in env and (self._weather_override is None or key not in _WEATHER_TABLE.get(self._weather_override, {})):
                changes[key] = float(env[key])
        if changes:
            world.set_environment(**changes)

    def _init_behavior(self, callsign: str, agent: Agent) -> None:
        meta = self._agent_meta[callsign]
        beh = meta["behavior"]
        params = meta["behavior_params"]
        st: dict[str, Any] = {
            "initialized": True,
            "last_action_s": -1e9,
            "shots": 0,
            "dogfight_phase": 0,
            "refuel_payload": None,
            "refuel_deployed": False,
            "tanker_system": 0,
        }
        self._behavior_state[callsign] = st

        if beh == "none":
            return

        # Power on & configure air radar if requested and present on this airframe
        want_radar = bool(params.get("radar_search", beh in ("bvr_patrol", "awacs_orbit", "dogfight")))
        if want_radar:
            try:
                for p in agent.payloads:
                    if p.family == "air_radar":
                        agent.set_payload_state(p.index, PayloadState.OPERATE)
                        agent.amti_search(p.index, AmtiMode.RANGE_WHILE_SEARCH)
                        st["radar_payload"] = p.index
                        break
            except Exception:
                pass

        # Power on comm-relay payload when requested (e.g. E-3G / E-7A / RQ-4B AWACS/relay orbit)
        if bool(params.get("relay_enabled", False)):
            try:
                for p in agent.payloads:
                    if p.family == "comm_relay" or "relay" in p.name or "relay" in p.card:
                        agent.set_payload_state(p.index, PayloadState.OPERATE)
                        st["relay_payload"] = p.name
                        break
            except Exception:
                pass

        # Power on EA / jamming pods when requested (e.g. EA-18G escort jamming support)
        if bool(params.get("jamming_support", False)):
            try:
                for p in agent.payloads:
                    if p.family in ("ea", "jammer", "ew") or "jam" in p.name or "alq" in p.card:
                        agent.set_payload_state(p.index, PayloadState.OPERATE)
                        st["jammer_payload"] = p.name
                        break
            except Exception:
                pass

        # Power on aerial refueling payload for tanker aircraft (warm-up -> Operate -> TaskKind.REFUEL Deploy)
        if beh == "tanker_orbit" and params.get("role") != "receiver" and bool(params.get("boom_ready", True)):
            try:
                for p in agent.payloads:
                    if p.family == "refuel" or p.name == "refuel" or "boom" in p.card or "refuel" in p.card:
                        agent.set_payload_state(p.index, PayloadState.OPERATE)
                        st["refuel_payload"] = p.name
                        st["refuel_payload_idx"] = p.index
                        break
            except Exception:
                pass

        # Record modeled Link 16 SystemID of assigned tanker for legal PPLI receiver rendezvous (zero truth!)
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

        # Issue initial Agent flight guidance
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
                        approach_speed_ms=float(params.get("target_speed_ms", 69.0)),
                        glideslope_deg=float(params.get("glideslope_deg", 3.5)),
                    )
                elif phase in ("catapult", "stobar") and cid > 0:
                    idx_val = int(params.get("stobar_spot", params.get("catapult_index", 0))) if phase == "stobar" else int(params.get("catapult_index", 0))
                    try:
                        agent.submit_behavior(
                            "launch",
                            carrier_mode=1.0,
                            carrier_id=float(cid),
                            catapult=float(idx_val % 4),
                            complete_agl_m=float(params.get("complete_agl_m", 140.0)),
                        )
                    except Exception:
                        # Land-profile airframe (e.g. Su-27S stand-in on STOBAR ski-jump CV-16/CV-17):
                        # drive genuine native FGLGear brake-hold spool-up -> ski-jump rollout via Level.ACTUATOR.
                        st["stobar_actuator_mode"] = True
                        st["stobar_stage"] = "spool"
                        st["stobar_launch_hdg_rad"] = math.radians(meta["initial_heading_deg"])
                        st["stobar_fire_delay_s"] = float(params.get("fire_delay_s", 1.0))
                        agent.submit(
                            Level.ACTUATOR,
                            aileron=0.0, elevator=0.0, rudder=0.0,
                            throttle=1.0, flaps=0.5, gear_down=1.0,
                            brake_left=1.0, brake_right=1.0,
                        )
                else:
                    c_lat = float(params.get("orbit_lat_deg", meta["initial_latitude_deg"]))
                    c_lon = float(params.get("orbit_lon_deg", meta["initial_longitude_deg"]))
                    for c_spec in self._spec.get("carriers", []) or []:
                        if str(c_spec.get("id", "")) == str(params.get("carrier_id", "")):
                            c_lat = float(c_spec.get("latitude_deg", c_lat))
                            c_lon = float(c_spec.get("longitude_deg", c_lon))
                            break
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
            elif beh == "awacs_orbit":
                lat_rad = math.radians(float(params.get("orbit_lat_deg", agent.ownship().latitude_rad * 180.0 / math.pi)))
                lon_rad = math.radians(float(params.get("orbit_lon_deg", agent.ownship().longitude_rad * 180.0 / math.pi)))
                alt_m = float(params.get("orbit_altitude_m", meta["initial_altitude_m"]))
                rad_m = float(params.get("orbit_radius_m", 15000.0))
                spd_ms = float(params.get("orbit_speed_ms", meta["initial_speed_ms"]))
                agent.submit_pattern(
                    pattern=PatternKind.ORBIT,
                    latitude_rad=lat_rad,
                    longitude_rad=lon_rad,
                    altitude_m=alt_m,
                    radius_m=rad_m,
                    clockwise=True,
                    speed=spd_ms,
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                )
            elif beh == "tanker_orbit" and params.get("role") != "receiver":
                if bool(params.get("boom_ready", True)):
                    # Steady straight-and-level aerial refueling leg so receivers can couple cleanly in 3-D contact box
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
                else:
                    lat_rad = math.radians(float(params.get("orbit_lat_deg", meta["initial_latitude_deg"])))
                    lon_rad = math.radians(float(params.get("orbit_lon_deg", meta["initial_longitude_deg"])))
                    agent.submit_pattern(
                        pattern=PatternKind.ORBIT,
                        latitude_rad=lat_rad,
                        longitude_rad=lon_rad,
                        altitude_m=float(params.get("orbit_altitude_m", meta["initial_altitude_m"])),
                        radius_m=float(params.get("orbit_radius_m", 15000.0)),
                        clockwise=True,
                        speed=float(params.get("orbit_speed_ms", meta["initial_speed_ms"])),
                        speed_reference=SpeedReference.TRUE_AIRSPEED,
                    )
            else:
                hdg_deg = float(params.get("patrol_heading_deg", meta["initial_heading_deg"]))
                alt_m = float(params.get("patrol_altitude_m", params.get("pattern_altitude_m",
                              params.get("combat_altitude_m", meta["initial_altitude_m"]))))
                spd_ms = float(params.get("patrol_speed_ms", params.get("target_speed_ms",
                               params.get("combat_speed_ms", meta["initial_speed_ms"]))))
                agent.submit_hsa(
                    heading_rad=_wrap_angle_rad(math.radians(hdg_deg)),
                    speed=spd_ms,
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                    altitude_m=alt_m,
                    altitude_reference=AltitudeReference.MSL,
                )
        except Exception:
            pass

    def _step_behavior(self, callsign: str, agent: Agent, now_s: float) -> None:
        meta = self._agent_meta[callsign]
        beh = meta["behavior"]
        if beh == "none":
            return
        st = self._behavior_state[callsign]
        params = meta["behavior_params"]
        cadence_s = 0.05 if st.get("stobar_actuator_mode") else (0.12 if beh == "tanker_orbit" else 1.0)
        if now_s - st["last_action_s"] < cadence_s:
            return
        st["last_action_s"] = now_s

        # Honest native JSBSim FGLGear STOBAR ski-jump rollout for non-catapult airframes (e.g. su27s on CV-16/17)
        if st.get("stobar_actuator_mode"):
            stage = st.get("stobar_stage", "spool")
            if stage == "climb":
                return
            try:
                own = agent.ownship()
                launch_hdg = float(st.get("stobar_launch_hdg_rad", 0.0))
                phi = float(own.euler_rad[0]) if hasattr(own, "euler_rad") else 0.0
                theta = float(own.euler_rad[1]) if hasattr(own, "euler_rad") else 0.0
                psi = float(own.euler_rad[2]) if hasattr(own, "euler_rad") else launch_hdg
                hdg_err = _wrap_angle_rad(launch_hdg - psi)
                alt_msl = float(own.altitude_msl_m)
                tas = float(own.airspeed_true_ms)
                on_gnd = bool(getattr(own, "on_ground", alt_msl < 28.0))
                if stage == "spool":
                    if now_s >= float(st.get("stobar_fire_delay_s", 1.0)):
                        st["stobar_stage"] = "roll"
                        stage = "roll"
                    else:
                        agent.submit(
                            Level.ACTUATOR,
                            aileron=0.0, elevator=0.0, rudder=0.0,
                            throttle=1.0, flaps=0.5, gear_down=1.0,
                            brake_left=1.0, brake_right=1.0,
                        )
                        return
                if stage == "roll":
                    if (not on_gnd and tas > 44.0) or alt_msl > 30.0:
                        st["stobar_stage"] = "bow_clear"
                        stage = "bow_clear"
                    else:
                        rud = max(-0.28, min(0.28, -1.2 * hdg_err))
                        ail = max(-0.5, min(0.5, -1.8 * phi))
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

        # C2 auto-consent approval through Agent handle
        try:
            for req in agent.consent_requests():
                agent.answer_consent(req.system, req.request_id, True)
        except Exception:
            pass

        if beh == "tanker_orbit":
            if params.get("role") != "receiver":
                # Deploy flying boom or centerline drogue as soon as refuel payload finishes warm-up -> Operate
                r_name = st.get("refuel_payload")
                if r_name is not None:
                    try:
                        p_info = agent.payload(r_name)
                        if p_info is not None and p_info.state == PayloadState.OPERATE:
                            if not st.get("refuel_deployed"):
                                method_name = str(params.get("refuel_method", "boom")).lower()
                                chaff_method = int(RefuelMethod.PROBE_AND_DROGUE if method_name == "drogue" else RefuelMethod.FLYING_BOOM)
                                agent.submit_task(
                                    r_name,
                                    TaskKind.REFUEL,
                                    rounds=int(RefuelAction.DEPLOY),
                                    chaff=chaff_method,
                                )
                                st["refuel_deployed"] = True
                            # Tanker broadcasts ONLY own legal RF clearance status (ZERO rig/basket coordinates!).
                            rep = {kv.name: float(kv.value) for kv in agent.payload_report(r_name)}
                            st["tanker_radio_status"] = {
                                "state": int(round(rep.get("state", 0.0))),
                                "method": int(round(rep.get("method", 0.0))),
                            }
                    except Exception:
                        pass
                return

            # Receiver: genuine multi-phase Link-16 PPLI rendezvous (zero pre-spawn, zero truth!)
            #   astern / observation -> pre_contact -> cleared -> contact -> disconnect -> echelon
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
                t_st = self._behavior_state.get(tanker_cs, {})
                t_radio = t_st.get("tanker_radio_status") or {}
                t_refuel_state = int(t_radio.get("state", 0))

                ac_id = _aircraft_id_from_type(meta["type"])
                t_ac_id = _aircraft_id_from_type(self._agent_meta.get(tanker_cs, {}).get("type", "kc135r"))
                hw_kind, port_body = _REFUEL_PORT_BODY_M.get(ac_id, ("boom", (0.0, 0.0, 0.0)))
                method_name = str(params.get("refuel_method", hw_kind)).lower()
                is_drogue = (method_name == "drogue")
                pivot_body = tuple(t_radio.get("pivot_body_m", _TANKER_PIVOT_BODY_M.get(t_ac_id, (-15.0, 0.0, 0.42))))

                # Current separation from tanker CG in tanker heading frame
                fwd_n, fwd_e = math.cos(t_hdg), math.sin(t_hdg)
                rgt_n, rgt_e = -fwd_e, fwd_n
                rel_n = (float(own.latitude_rad) - t_lat) * _EARTH_MEAN_R
                rel_e = (float(own.longitude_rad) - t_lon) * _EARTH_MEAN_R * c_lat
                own_ahead = rel_n * fwd_n + rel_e * fwd_e
                own_right = rel_n * rgt_n + rel_e * rgt_e
                own_below = t_alt - float(own.altitude_msl_m)
                range_to_tanker = math.sqrt(own_ahead * own_ahead + own_right * own_right + own_below * own_below)

                # Compute coarse PPLI contact geometry + legal cockpit optical AAR cue (ZERO radio tip cheat!)
                phase = str(st.get("refuel_phase", "astern"))
                want_probe = phase in ("astern", "pre_contact", "cleared", "contact")
                if bool(st.get("probe_cmd", False)) != want_probe:
                    try:
                        agent.set_refuel_probe(want_probe)
                        st["probe_cmd"] = want_probe
                    except Exception:
                        pass
                probe_pos = 1.0
                try:
                    probe_pos = float(agent.refuel_probe_position())
                except Exception:
                    probe_pos = 1.0
                cue = None
                try:
                    cue = agent.refuel_visual_cue()
                except Exception:
                    cue = None
                if cue is not None and bool(cue.visible):
                    t_refuel_state = int(cue.rig_state)

                t_pitch = 0.035
                c_tp, s_tp = math.cos(t_pitch), math.sin(t_pitch)
                piv_ahead = pivot_body[0] * c_tp + pivot_body[2] * s_tp
                piv_below = -pivot_body[0] * s_tp + pivot_body[2] * c_tp

                if is_drogue:
                    hose_aft, hose_drop = _solve_hose_catenary(15.2, t_alt, t_tas)
                    tip_ahead = piv_ahead - hose_aft
                    tip_right = pivot_body[1]
                    tip_below = piv_below + hose_drop
                else:
                    boom_tip_b = (pivot_body[0] - 11.2 * math.cos(math.radians(30.0)),
                                  pivot_body[1],
                                  pivot_body[2] + 11.2 * math.sin(math.radians(30.0)))
                    tip_ahead = boom_tip_b[0] * c_tp + boom_tip_b[2] * s_tp
                    tip_right = boom_tip_b[1]
                    tip_below = -boom_tip_b[0] * s_tp + boom_tip_b[2] * c_tp

                # Receiver CG target placing its real .glb receptacle/probe (port_body) onto tip!
                r_pitch = float(own.euler_rad[1]) if hasattr(own, "euler_rad") else 0.04
                c_rp, s_rp = math.cos(r_pitch), math.sin(r_pitch)
                port_ahead = port_body[0] * c_rp + port_body[2] * s_rp
                port_below = -port_body[0] * s_rp + port_body[2] * c_rp
                contact_ahead = tip_ahead - port_ahead
                contact_right = tip_right - port_body[1]
                contact_below = tip_below - port_below

                # Multi-phase rendezvous state machine
                lead_cs = str(params.get("lead_receiver_callsign", "") or "")
                lead_done = True
                if lead_cs:
                    lead_phase = str(self._behavior_state.get(lead_cs, {}).get("refuel_phase", "astern"))
                    lead_done = lead_phase in ("disconnect", "echelon")

                target_transfer_kg = float(params.get("target_transfer_kg", 400.0))
                fuel_gained_kg = float(own.fuel_kg) - float(st.get("initial_fuel_kg", float(own.fuel_kg)))
                if t_refuel_state == 3 and range_to_tanker < 65.0:
                    if not st.get("contact_seen"):
                        st["contact_seen"] = True
                        st["contact_start_s"] = now_s

                if phase == "observation":
                    slot_ahead, slot_right, slot_below = -65.0, -55.0, 12.0
                    if lead_done and range_to_tanker < 220.0:
                        phase = "pre_contact"
                elif phase == "astern":
                    slot_ahead = -58.0 if is_drogue else -54.0
                    slot_right = contact_right
                    slot_below = contact_below + (2.0 if is_drogue else 5.5)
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
                        # Clean recovery if unexpected breakaway occurs: NEVER surge forward through hose!
                        phase = "disconnect" if fuel_gained_kg >= 0.85 * target_transfer_kg else "pre_contact"
                        st["int_along"] = 0.0
                        st["precontact_stable_s"] = 0.0
                elif phase == "disconnect":
                    # Strictly back off -12 m aft AND -5 m down with ZERO lateral slide first so receiver
                    # NEVER flies through the trailing hose or boom before transitioning to starboard echelon!
                    slot_ahead = contact_ahead - 17.0
                    slot_right = contact_right
                    slot_below = contact_below + 6.5
                    if own_ahead <= contact_ahead - 12.0 and own_below >= contact_below + 4.8:
                        phase = "echelon"
                else:  # echelon
                    slot_ahead, slot_right, slot_below = -55.0, 60.0, 8.0

                des_n = (t_lat - float(own.latitude_rad)) * _EARTH_MEAN_R + slot_ahead * fwd_n + slot_right * rgt_n
                des_e = (t_lon - float(own.longitude_rad)) * _EARTH_MEAN_R * c_lat + slot_ahead * fwd_e + slot_right * rgt_e
                along_err = des_n * fwd_n + des_e * fwd_e
                cross_err = des_n * rgt_n + des_e * rgt_e
                alt_err = (t_alt - slot_below) - float(own.altitude_msl_m)

                # Inside optical sight range, track the live basket / tanker belly pivot via native refuel_visual_cue()!
                use_optical_alt = False
                if cue is not None and bool(cue.visible) and phase in ("pre_contact", "cleared", "contact"):
                    use_optical_alt = True
                    er, ep, ey = float(own.euler_rad[0]), float(own.euler_rad[1]), float(own.euler_rad[2])
                    cp_, sp_ = math.cos(er), math.sin(er)
                    ct_, st_ = math.cos(ep), math.sin(ep)
                    cy_, sy_ = math.cos(ey), math.sin(ey)
                    ref_b = cue.target_rel_body_m if is_drogue else cue.tanker_pivot_rel_body_m
                    bx, by, bz = ref_b[0] - port_body[0], ref_b[1] - port_body[1], ref_b[2] - port_body[2]
                    rn = (ct_ * cy_) * bx + (sp_ * st_ * cy_ - cp_ * sy_) * by + (cp_ * st_ * cy_ + sp_ * sy_) * bz
                    re = (ct_ * sy_) * bx + (sp_ * st_ * sy_ + cp_ * cy_) * by + (cp_ * st_ * sy_ - sp_ * cy_) * bz
                    rd = (-st_) * bx + (sp_ * ct_) * by + (cp_ * ct_) * bz
                    o_along = rn * fwd_n + re * fwd_e
                    o_cross = rn * rgt_n + re * rgt_e
                    o_alt = -rd
                    if is_drogue:
                        if phase == "pre_contact":
                            along_err, cross_err, alt_err = o_along - 6.5, o_cross, o_alt
                        elif phase == "cleared":
                            along_err, cross_err, alt_err = o_along + 0.55, o_cross, o_alt
                            if o_along < -0.60 or bool(cue.rim_strike_warning):
                                phase = "pre_contact"
                                st["precontact_stable_s"] = 0.0
                                st["int_along"] = 0.0
                                along_err = o_along - 6.5
                        else:
                            along_err, cross_err, alt_err = o_along + 1.15, o_cross, o_alt
                    else:
                        if phase == "pre_contact":
                            along_err, cross_err, alt_err = o_along - 20.0, o_cross, o_alt - 6.6
                        else:
                            along_err = (o_along - 9.65) + (0.45 * float(cue.pdl_fwd_aft) if cue.pdl_visible else 0.0)
                            cross_err = o_cross
                            alt_err = (o_alt - 5.68) - (0.40 * float(cue.pdl_up_down) if cue.pdl_visible else 0.0)

                own_vn, own_ve, own_vd = float(own.velocity_ned_ms[0]), float(own.velocity_ned_ms[1]), float(own.velocity_ned_ms[2])
                rel_along_v = (own_vn - p_vn) * fwd_n + (own_ve - p_ve) * fwd_e
                rel_cross_v = (own_vn - p_vn) * rgt_n + (own_ve - p_ve) * rgt_e
                rel_alt_v = (-own_vd) - t_vs
                rel_spd = math.sqrt(rel_along_v * rel_along_v + rel_cross_v * rel_cross_v + rel_alt_v * rel_alt_v)

                dt_ctl = max(0.05, min(0.25, cadence_s))
                if phase == "pre_contact":
                    err_mag = math.sqrt(along_err * along_err + cross_err * cross_err + alt_err * alt_err)
                    alt_ready = (abs(alt_err) < 0.85 and abs(rel_alt_v) < 0.65) if is_drogue else (abs(alt_err) < 3.0)
                    if err_mag < 9.0 and alt_ready and rel_spd < 3.5 and t_refuel_state >= 2 and probe_pos >= 0.95:
                        st["precontact_stable_s"] = float(st.get("precontact_stable_s", 0.0)) + dt_ctl
                    else:
                        st["precontact_stable_s"] = 0.0
                    if st["precontact_stable_s"] >= 0.8 and t_refuel_state == 2 and probe_pos >= 0.95:
                        phase = "cleared"
                elif phase == "cleared" and t_refuel_state == 3:
                    phase = "contact"
                    st["contact_start_s"] = now_s
                st["refuel_phase"] = phase

                # Velocity-cascade longitudinal controller with wake/HSA-bias trimming:
                #   Outer loop sets physical desired closure speed v_des (strictly bounded below breakaway cap);
                #   Inner PI tracks (v_des - rel_along_v) so int_along learns exact HSA TAS bias + tanker jetwash
                #   with ZERO windup on cleared -> contact transition!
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
                    # Controlled final closure: crisp 0.90 m/s stab for drogue (<= 1.35 cap), <= 0.60 m/s for boom
                    close_cap = 0.90 if is_drogue else 0.60
                    v_cap = close_cap if abs(along_err) < 9.5 else 2.2
                    v_des = max(-v_cap, min(v_cap, 0.35 * along_err))
                    vel_err = v_des - rel_along_v
                    int_along = max(-5.0, min(5.0, int_along + 0.55 * vel_err * dt_ctl))
                    spd_corr = max(-8.0, min(8.0, v_des + int_along + 1.55 * vel_err))
                elif phase == "contact":
                    # Rock-steady coupled station-keeping: desired relative speed strictly <= 0.55 m/s!
                    v_des = max(-0.55, min(0.55, 0.35 * along_err))
                    vel_err = v_des - rel_along_v
                    int_along = max(-5.0, min(5.0, int_along + 0.45 * vel_err * dt_ctl))
                    spd_corr = max(-6.0, min(6.0, v_des + int_along + 1.65 * vel_err))
                elif phase == "disconnect":
                    # Clean aft-downward separation away from trailing hose/boom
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
                if use_optical_alt:
                    if abs(alt_err) < 7.0 and abs(rel_alt_v) < 0.90:
                        int_alt = max(-14.0, min(14.0, int_alt + 0.40 * alt_err * dt_ctl))
                    else:
                        int_alt *= 0.94
                elif abs(alt_err) < 14.0 and abs(rel_alt_v) < 2.5:
                    int_alt = max(-18.0, min(18.0, int_alt + 0.45 * alt_err * dt_ctl))
                else:
                    int_alt *= 0.90
                st["int_alt"] = int_alt

                if phase == "contact":
                    hdg_corr = max(-0.10, min(0.10, 0.011 * cross_err + int_cross - 0.032 * rel_cross_v))
                    alt_lead = max(-18.0, min(18.0, 1.2 * t_vs + 0.35 * alt_err + int_alt - 1.85 * rel_alt_v))
                elif use_optical_alt:
                    hdg_corr = max(-0.22, min(0.22, 0.014 * cross_err + int_cross - 0.030 * rel_cross_v))
                    alt_lead = max(-20.0, min(20.0, 1.2 * t_vs + 0.38 * alt_err + int_alt - 1.85 * rel_alt_v))
                else:
                    hdg_corr = max(-0.30, min(0.30, 0.014 * cross_err + int_cross - 0.028 * rel_cross_v))
                    alt_lead = max(-24.0, min(24.0, 1.5 * t_vs + 0.55 * alt_err + int_alt - 1.55 * rel_alt_v))

                cmd_tas = max(155.0, min(275.0, t_tas + spd_corr))
                cmd_hdg = _wrap_angle_rad(t_hdg + hdg_corr)
                base_alt = (float(own.altitude_msl_m) + alt_err) if use_optical_alt else (t_alt - slot_below)
                cmd_alt = max(500.0, base_alt + alt_lead)
                agent.submit_hsa(
                    heading_rad=cmd_hdg,
                    speed=cmd_tas,
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                    altitude_m=cmd_alt,
                    altitude_reference=AltitudeReference.MSL,
                )
            except Exception:
                pass
            return

        if beh == "dogfight":
            # Periodic high-energy combat turns to exercise roll-banked trajectories & load factor
            turn_sign = -1.0 if str(params.get("turn_direction", "left")).lower() == "left" else 1.0
            try:
                own = agent.ownship()
                base_hdg = own.euler_rad[2] if hasattr(own, "euler_rad") else math.radians(meta["initial_heading_deg"])
                target_hdg = _wrap_angle_rad(base_hdg + turn_sign * math.radians(55.0))
                alt_m = float(params.get("combat_altitude_m", meta["initial_altitude_m"])) + (300.0 if (st["dogfight_phase"] % 2 == 0) else -300.0)
                spd_ms = float(params.get("combat_speed_ms", meta["initial_speed_ms"]))
                agent.submit_hsa(
                    heading_rad=target_hdg,
                    speed=spd_ms,
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                    altitude_m=max(1200.0, alt_m),
                    altitude_reference=AltitudeReference.MSL,
                )
                st["dogfight_phase"] += 1
            except Exception:
                pass
            return

        if beh == "bvr_patrol":
            engage_range = float(params.get("engage_range_m", 0.0))
            weapon_store = str(params.get("weapon_store", "") or "")
            if engage_range > 0.0 and weapon_store and st["shots"] < 2:
                radar_idx = st.get("radar_payload")
                if radar_idx is not None:
                    try:
                        tracks = agent.amti_tracks(radar_idx)
                        in_range = [t for t in tracks if t.range_m > 1000.0 and t.range_m <= engage_range]
                        if in_range:
                            best = min(in_range, key=lambda t: t.range_m)
                            assert getattr(best, "truth", 0) == 0, "Agent track leaked referee truth!"
                            target_id = agent.designate(best.id, radar_idx)
                            if target_id:
                                for p in agent.payloads:
                                    if p.family == "stores":
                                        agent.set_payload_state(p.index, PayloadState.OPERATE)
                                        break
                                agent.strike(store=weapon_store, quantity=1, target=target_id, consent=True)
                                st["shots"] += 1
                    except Exception:
                        pass

    def observe(self, callsign: str) -> dict[str, Any]:
        """Build a strictly legal Agent observation dict (truth == 0 enforced on every track)."""
        agent = self._agents[callsign]
        own = agent.ownship()
        nav = agent.navigation_report()

        radar_tracks: list[dict[str, Any]] = []
        contacts: list[dict[str, Any]] = []
        for payload in agent.payloads:
            if payload.family == "air_radar":
                for trk in agent.amti_tracks(payload.index):
                    truth_val = int(getattr(trk, "truth", 0))
                    if truth_val != 0:
                        raise RuntimeError(f"strict Agent boundary violation: radar track truth={truth_val}")
                    radar_tracks.append({
                        "payload": payload.name,
                        "id": int(trk.id),
                        "range_m": float(trk.range_m),
                        "azimuth_rad": float(trk.azimuth_rad),
                        "elevation_rad": float(trk.elevation_rad),
                        "range_rate_ms": float(getattr(trk, "range_rate_ms", 0.0)),
                        "truth": 0,
                    })
            for contact in agent.contacts(payload.index):
                truth_val = int(getattr(contact, "truth", 0))
                if truth_val != 0:
                    raise RuntimeError(f"strict Agent boundary violation: contact truth={truth_val}")
                contacts.append({
                    "payload": payload.name,
                    "id": int(getattr(contact, "id", 0)),
                    "azimuth_rad": float(getattr(contact, "azimuth_rad", 0.0)),
                    "elevation_rad": float(getattr(contact, "elevation_rad", 0.0)),
                    "truth": 0,
                })

        link_tracks: list[dict[str, Any]] = []
        for lt in agent.link_tracks():
            truth_val = int(getattr(lt, "truth", 0))
            if truth_val != 0:
                raise RuntimeError(f"strict Agent boundary violation: link track truth={truth_val}")
            link_tracks.append({
                "source": int(lt.source),
                "payload": int(lt.payload),
                "track": int(lt.track),
                "truth": 0,
            })

        peers = [
            {"system": int(p.system), "tail_number": str(getattr(p, "tail_number", ""))}
            for p in agent.peers()
        ]
        stores = [
            {
                "index": int(s.index),
                "station": int(s.station),
                "store": str(s.store),
                "status": str(s.status),
                "mass_kg": float(s.mass_kg),
            }
            for s in agent.stores
        ]
        cm = agent.countermeasures()
        endurance_raw = float(getattr(nav, "endurance_s", float("nan")))
        endurance_s = endurance_raw if math.isfinite(endurance_raw) else None

        return {
            "callsign": callsign,
            "side": self._agent_meta[callsign]["side"],
            "sim_time": float(agent.time),
            "ownship": {
                "latitude_rad": float(own.latitude_rad),
                "longitude_rad": float(own.longitude_rad),
                "altitude_msl_m": float(own.altitude_msl_m),
                "altitude_agl_m": float(own.altitude_agl_m),
                "airspeed_true_ms": float(own.airspeed_true_ms),
                "mach": float(own.mach),
                "load_factor": float(own.load_factor),
                "fuel_kg": float(own.fuel_kg),
                "endurance_s": endurance_s,
            },
            "radar_tracks": radar_tracks,
            "contacts": contacts,
            "link_tracks": link_tracks,
            "peers": peers,
            "stores": stores,
            "countermeasures": {"chaff": int(cm.chaff), "flare": int(cm.flare)},
        }

    def observe_all(self) -> dict[str, dict[str, Any]]:
        """Collect legal Agent observations for every live aircraft (truth == 0)."""
        obs: dict[str, dict[str, Any]] = {}
        for cs in self._agents:
            try:
                obs[cs] = self.observe(cs)
            except Exception:
                # Vehicle destroyed or removed; omit from active agent observations
                continue
        return obs

    def _apply_external_action(self, callsign: str, action: Mapping[str, Any]) -> None:
        agent = self._agents[callsign]
        if "hsa" in action and isinstance(action["hsa"], Mapping):
            hsa = action["hsa"]
            kwargs: dict[str, Any] = {}
            if "heading_deg" in hsa:
                kwargs["heading_rad"] = _wrap_angle_rad(math.radians(float(hsa["heading_deg"])))
            elif "heading_rad" in hsa:
                kwargs["heading_rad"] = float(hsa["heading_rad"])
            if "speed_ms" in hsa:
                kwargs["speed"] = float(hsa["speed_ms"])
                kwargs["speed_reference"] = SpeedReference.TRUE_AIRSPEED
            if "altitude_m" in hsa:
                kwargs["altitude_m"] = float(hsa["altitude_m"])
                kwargs["altitude_reference"] = AltitudeReference.MSL
            if kwargs:
                agent.submit_hsa(**kwargs)
        if action.get("dispense") in ("chaff", "flare"):
            agent.dispense(str(action["dispense"]))

    def step(
        self,
        actions: Mapping[str, Mapping[str, Any]] | None = None,
        steps: int = 1,
    ) -> tuple[dict[str, dict[str, Any]], dict[str, Any], bool, dict[str, Any]]:
        """Advance simulation by ``steps`` ticks.

        Returns ``(observations, debrief_status, done, info)`` where ``observations``
        strictly obeys ``truth == 0`` (Agent-only), and referee scoring lives separately
        in ``debrief_status`` / ``info["referee"]``.
        """
        if self._world is None:
            raise RuntimeError("ArenaEnv is closed or not reset")

        if actions:
            for cs, act in actions.items():
                if cs in self._agents and isinstance(act, Mapping):
                    self._apply_external_action(cs, act)

        remaining = max(1, int(steps))
        sub_max = 6
        while remaining > 0:
            now_s = float(self._world.time)
            # Fire scheduled deck catapult launches on range-side carrier deck authority
            for cat in self._pending_catapults:
                if not cat["fired"] and now_s >= cat["fire_delay_s"]:
                    try:
                        self._world.fire_carrier_catapult(cat["vehicle_id"])
                    except Exception:
                        pass
                    cat["fired"] = True

            for cs, agent in self._agents.items():
                if not actions or cs not in actions:
                    self._step_behavior(cs, agent, now_s)

            batch = min(sub_max, remaining)
            self._world.step(batch)
            self._record_carrier_snapshot(force=False)
            remaining -= batch

        observations = self.observe_all()
        summary = self.debrief()
        done = bool(summary["done"])
        info = {
            "scenario_id": self.scenario_id,
            "sim_time": summary["sim_time"],
            "referee": summary,
        }
        return observations, summary, done, info

    def _build_carrier_frame(self) -> dict[str, Any] | None:
        if self._world is None or not self._carrier_ids:
            return None
        carriers = self._world.carriers()
        if not carriers:
            return None
        c_rows = []
        o_rows = []
        for cst in carriers:
            c_rows.append({
                "id": int(cst.id),
                "name": str(cst.name),
                "lat_rad": float(cst.latitude_rad),
                "lon_rad": float(cst.longitude_rad),
                "alt_m": float(cst.altitude_msl_m),
                "roll_rad": float(cst.roll_rad),
                "pitch_rad": float(cst.pitch_rad),
                "yaw_rad": float(cst.yaw_rad),
                "steady_heading_rad": float(cst.steady_heading_rad),
                "speed_ms": float(cst.steady_speed_ms),
                "sea_state": int(cst.sea_state),
                "deck_height_msl_m": float(cst.deck_height_msl_m),
                "angled_deck_deg": float(cst.angled_deck_deg),
                "pos_ecef": [float(v) for v in cst.position_ecef],
                "rot_ship_to_ecef": [float(v) for v in cst.rotation_ship_to_ecef],
            })
            ov = self._world.carrier_overlay(cst.id)
            if ov is not None:
                o_rows.append({
                    "carrier_id": int(ov.carrier_id),
                    "meatball": float(ov.meatball_norm),
                    "wave_off": bool(ov.wave_off_lights),
                    "cut": bool(ov.cut_lights),
                    "wire_engaged": [bool(x) for x in ov.wire_engaged],
                    "wire_hook_local": [[float(c) for c in pt] for pt in ov.wire_hook_ship_local],
                    "wire_tension_n": [float(x) for x in ov.wire_tension_n],
                    "cat_firing": [bool(x) for x in ov.catapult_firing],
                    "cat_progress": [float(x) for x in ov.catapult_shuttle_progress],
                })
        hooks = []
        for cs, vid in self._vehicle_ids.items():
            tel = self._world.carrier_deck_telemetry(vid)
            if tel is not None:
                hooks.append({"slot": int(self._vehicle_slots[cs]), "deployed": float(tel.hook_deployed01)})
        return {
            "t": float(self._world.time),
            "carriers": c_rows,
            "overlays": o_rows,
            "hooks": hooks,
        }

    def _record_carrier_snapshot(self, *, force: bool = False) -> None:
        if self._world is None or not self._carrier_ids:
            return
        if not self._record_path and not self._live_carriers_path:
            return
        now_s = float(self._world.time)
        need_rec = bool(self._record_path) and (force or (now_s - self._last_carrier_record_s) >= max(0.02, self._record_interval_s))
        need_live = bool(self._live_carriers_path) and (force or (now_s - self._last_live_carrier_write_s) >= 0.04)
        if not need_rec and not need_live:
            return
        frame = self._build_carrier_frame()
        if frame is None:
            return
        if need_rec:
            self._carrier_frames.append(frame)
            self._last_carrier_record_s = now_s
        if need_live and self._live_carriers_path:
            self._last_live_carrier_write_s = now_s
            try:
                dst = Path(self._live_carriers_path)
                dst.parent.mkdir(parents=True, exist_ok=True)
                tmp = dst.with_suffix(dst.suffix + ".tmp")
                tmp.write_text(json.dumps({"schema": "fsim.carriers.v1", "frames": [frame]}), encoding="utf-8")
                os.replace(tmp, dst)
            except OSError:
                pass

    def _flush_carrier_sidecar(self) -> None:
        if self._record_path and self._carrier_frames:
            try:
                sidecar = Path(str(self._record_path)).with_suffix(".carriers.json")
                sidecar.parent.mkdir(parents=True, exist_ok=True)
                sidecar.write_text(
                    json.dumps({"schema": "fsim.carriers.v1", "frames": self._carrier_frames}),
                    encoding="utf-8",
                )
            except OSError:
                pass

    def debrief(self) -> dict[str, Any]:
        """Compute structured referee-side debrief metrics (kept strictly outside actor observations)."""
        if self._world is None or self._referee is None:
            return {"scenario_id": self.scenario_id, "sim_time": 0.0, "done": True}

        ref = self._referee
        live_ids = set(ref.vehicles())
        sim_time = float(ref.time)
        max_dur = float(self._spec.get("criteria", {}).get("max_duration_s", self._spec.get("duration_s", 180.0)))

        alive_by_side: dict[str, int] = {"blue": 0, "red": 0, "neutral": 0}
        initial_by_side: dict[str, int] = {"blue": 0, "red": 0, "neutral": 0}
        fuel_by_callsign: dict[str, float] = {}
        refuel_status: list[dict[str, Any]] = []
        fuel_transferred_kg = 0.0
        traps_completed = 0
        bolters = 0
        catapult_launches = 0
        wires_caught: list[dict[str, Any]] = []
        detections = 0
        c2_peer_events = 0

        _REFUEL_STATE_NAMES = {0: "Stowed", 1: "Deploying", 2: "Ready", 3: "Contact", 4: "Breakaway"}
        _REFUEL_METHOD_NAMES = {0: "boom", 1: "drogue"}

        for cs, agent in self._agents.items():
            side = self._agent_meta[cs]["side"]
            initial_by_side[side] = initial_by_side.get(side, 0) + 1
            if agent.vehicle_id in live_ids:
                st = ref.state(agent.vehicle_id)
                if not st.crashed and not st.diverged:
                    alive_by_side[side] = alive_by_side.get(side, 0) + 1
                fuel_by_callsign[cs] = float(st.fuel_kg)
                try:
                    c2_peer_events += len(agent.peers())
                    for p in agent.payloads:
                        if p.family == "air_radar":
                            detections += len(agent.amti_tracks(p.index))
                        elif p.family == "refuel" or p.name == "refuel" or "boom" in p.card or "refuel" in p.card:
                            rep = {kv.name: float(kv.value) for kv in agent.payload_report(p.index)}
                            xfer = float(rep.get("total_transferred_kg", 0.0))
                            if math.isfinite(xfer) and xfer > 0.0:
                                fuel_transferred_kg += xfer
                            st_code = int(round(rep.get("state", 0.0)))
                            m_code = int(round(rep.get("method", 0.0)))
                            refuel_status.append({
                                "tanker": cs,
                                "state": _REFUEL_STATE_NAMES.get(st_code, str(st_code)),
                                "state_code": st_code,
                                "method": _REFUEL_METHOD_NAMES.get(m_code, str(m_code)),
                                "receiver_in_box": bool(round(rep.get("receiver_in_box", 0.0))),
                                "actual_transfer_rate_kg_s": float(rep.get("actual_transfer_rate_kg_s", 0.0)),
                                "total_transferred_kg": xfer if math.isfinite(xfer) else 0.0,
                                "boom_length_m": float(rep.get("boom_length_m", 0.0)),
                                "relative_speed_ms": float(rep.get("relative_speed_ms", 0.0)),
                            })
                except Exception:
                    pass
                tel = self._world.carrier_deck_telemetry(agent.vehicle_id)
                if tel is not None:
                    if tel.wire_caught >= 1:
                        traps_completed += 1
                        wires_caught.append({"callsign": cs, "wire": int(tel.wire_caught), "arrest_phase": int(tel.arrest_phase)})
                    if tel.bolter_detected:
                        bolters += 1
                    if tel.catapult_phase in (3, 4):  # CatapultPhase::Stroke or Released
                        catapult_launches += 1

        weapons = ref.weapons()
        damaged_weapons = {
            int(ev.entity)
            for ev in self._world.engagement_events(0)
            if getattr(ev, "kind", "") == "damage" and int(getattr(ev, "entity", 0)) > 0
        }
        hits = 0
        for w in weapons:
            if int(getattr(w, "id", 0)) in damaged_weapons:
                hits += 1
                continue
            end_state = str(getattr(w, "end", "") or getattr(w, "end_reason", "")).lower()
            if end_state in ("detonated", "hit", "proximity_detonation") and int(getattr(w, "holding", 0)) < 0x70000000:
                hits += 1
        kills_by_side = {s: max(0, initial_by_side[s] - alive_by_side[s]) for s in initial_by_side}
        carrier_rows = [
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
        done = sim_time >= max_dur
        if initial_by_side["blue"] > 0 and initial_by_side["red"] > 0:
            if alive_by_side["blue"] == 0 or alive_by_side["red"] == 0:
                done = True

        return {
            "scenario_id": self.scenario_id,
            "sim_time": sim_time,
            "max_duration_s": max_dur,
            "done": done,
            "alive_by_side": alive_by_side,
            "initial_by_side": initial_by_side,
            "kills_by_side": kills_by_side,
            "weapons_released": len(weapons),
            "weapon_hits": hits,
            "fuel_kg": fuel_by_callsign,
            "fuel_transferred_kg": round(fuel_transferred_kg, 3),
            "refuel_status": refuel_status,
            "carriers": carrier_rows,
            "traps_completed": traps_completed,
            "bolters": bolters,
            "catapult_launches": catapult_launches,
            "wires_caught": wires_caught,
            "detections": detections,
            "c2_peer_events": c2_peer_events,
            "recording": bool(self._world.recording),
            "published": bool(self._world.published),
        }

    def close(self) -> None:
        if self._world is not None:
            self._record_carrier_snapshot(force=True)
            self._flush_carrier_sidecar()
            self._world.close()
            self._world = None
        self._referee = None
        self._agents.clear()
        self._carrier_ids.clear()
        self._vehicle_ids.clear()
        self._vehicle_slots.clear()
        self._pending_catapults.clear()
        self._carrier_frames.clear()
        self._closed = True

    def __enter__(self) -> ArenaEnv:
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()


def load_scenario(
    id_or_path: str | Path,
    *,
    world_name: str | None = None,
    publish: bool = False,
    record_path: str | Path | None = None,
    live_carriers_path: str | Path | None = None,
    weather_override: str | None = None,
    loadout_override: str | None = None,
    seed: int | None = None,
    scenarios_dir: str | Path | None = None,
) -> ArenaEnv:
    """One-line entry point to instantiate a validated ``ArenaEnv`` from any scenario ID or JSON path."""
    return ArenaEnv(
        id_or_path,
        world_name=world_name,
        publish=publish,
        record_path=record_path,
        live_carriers_path=live_carriers_path,
        weather_override=weather_override,
        loadout_override=loadout_override,
        seed_override=seed,
        scenarios_dir=scenarios_dir,
        auto_reset=True,
    )


__all__ = [
    "ArenaEnv",
    "SCENARIO_SCHEMA",
    "ScenarioInfo",
    "VALID_BEHAVIORS",
    "VALID_SIDES",
    "VALID_VIEW_MODES",
    "VALID_WEATHER_PRESETS",
    "find_scenarios_dir",
    "list_scenarios",
    "load_scenario",
    "load_scenario_spec",
    "validate_scenario",
]
