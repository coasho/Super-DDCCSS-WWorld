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
    "a10c": ("boom", (6.35, 0.0, -1.08)),
    "b52h": ("boom", (11.50, 0.0, -1.72)),
    "c17a": ("boom", (13.50, 0.0, -2.62)),
    "e3g": ("boom", (13.50, 0.0, -1.72)),
    "e7a": ("boom", (9.00, 0.0, -1.80)),
    "ec130h": ("boom", (7.00, 0.0, -1.24)),
    "f15c": ("boom", (1.85, -1.12, -0.68)),
    "f16c": ("boom", (-0.85, 0.0, -0.70)),
    "f22a": ("boom", (-1.10, 0.0, -0.98)),
    "f35a": ("boom", (-0.95, 0.0, -1.10)),
    "kc46a": ("boom", (16.50, 0.0, -3.20)),
    "rc135w": ("boom", (12.50, 0.0, -2.44)),
    "ea18g": ("drogue", (6.95, 0.64, -0.60)),
    "fa18c": ("drogue", (6.25, 0.62, -0.58)),
    "gripen": ("drogue", (4.20, -0.68, -0.62)),
    "j10a": ("drogue", (6.15, 0.66, -0.72)),
    "j20a": ("drogue", (7.55, 0.82, -0.82)),
    "mirage2000": ("drogue", (5.45, 0.58, -0.56)),
    "rafale": ("drogue", (5.35, 0.64, -0.62)),
    "su57": ("drogue", (7.35, -0.72, -0.78)),
    "typhoon": ("drogue", (5.85, 0.64, -0.68)),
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
_CATAPULT_TRACKS = (
    (62.0, 9.5, 0.0),
    (58.0, -6.5, -1.5),
    (-48.0, -13.5, -5.5),
    (-62.0, -22.5, -8.5),
)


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


def _angled_to_ship_xy(along_m: float, cross_m: float, angled_deg: float = -9.15) -> tuple[float, float]:
    a = math.radians(angled_deg)
    ca, sa = math.cos(a), math.sin(a)
    sx = -166.4 + along_m * ca - cross_m * sa
    sy = 1.5 + along_m * sa + cross_m * ca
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
            if beh == "carrier_case1":
                c_key = str(bparams.get("carrier_id", ""))
                cid_for_ac = self._carrier_ids.get(c_key, next(iter(self._carrier_ids.values()), 0))
                if cid_for_ac:
                    cst = world.carrier_state(cid_for_ac)
                    phase = str(bparams.get("phase", "")).lower()
                    if cst is not None and phase == "catapult":
                        cat_idx = int(bparams.get("catapult_index", 0)) % 4
                        cx, cy, c_hdg_off = _CATAPULT_TRACKS[cat_idx]
                        lat_deg, lon_deg, deck_alt = _ship_local_to_geodetic(cst, (cx, cy, -cst.deck_height_msl_m))
                        alt_m = deck_alt + 2.1
                        hdg_deg = (math.degrees(cst.steady_heading_rad) + c_hdg_off) % 360.0
                        spd_ms = 0.0
                        on_ground = True
                    elif cst is not None and phase == "approach":
                        range_aft_m = float(bparams.get("range_aft_m", 1350.0))
                        gs_deg = float(bparams.get("glideslope_deg", 3.5))
                        init_tas = float(bparams.get("target_speed_ms", spd_ms or 69.0))
                        aim_along = 61.1  # Wire #3 station forward of stern ramp
                        sx, sy = _angled_to_ship_xy(aim_along - range_aft_m, 0.0, cst.angled_deck_deg)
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

            # Configure carrier deck catapult / tailhook BEFORE sealing the World
            if beh == "carrier_case1" and cid_for_ac:
                phase = str(bparams.get("phase", "")).lower()
                if phase == "catapult":
                    cat_idx = int(bparams.get("catapult_index", 0)) % 4
                    end_spd = float(bparams.get("target_end_airspeed_ms", 76.0))
                    world.arm_carrier_catapult(v, cat_idx, end_spd)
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
                elif phase == "catapult" and cid > 0:
                    agent.submit_behavior(
                        "launch",
                        carrier_mode=1.0,
                        carrier_id=float(cid),
                        catapult=float(int(params.get("catapult_index", 0)) % 4),
                        complete_agl_m=float(params.get("complete_agl_m", 140.0)),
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
        cadence_s = 0.12 if beh == "tanker_orbit" else 1.0
        if now_s - st["last_action_s"] < cadence_s:
            return
        st["last_action_s"] = now_s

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
                            # Tanker broadcasts own legal refuel status & director-light/basket geometry
                            # for visually acquired close-in receivers (strictly ownship Agent data, zero truth).
                            rep = {kv.name: float(kv.value) for kv in agent.payload_report(r_name)}
                            t_own = agent.ownship()
                            st["tanker_radio_status"] = {
                                "state": int(round(rep.get("state", 0.0))),
                                "method": int(round(rep.get("method", 0.0))),
                                "pitch_rad": float(t_own.euler_rad[1]) if hasattr(t_own, "euler_rad") else 0.0,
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

                # Compute exact target contact CG offset aligning THIS aircraft's authored .glb receptacle/probe
                # with the tanker's real boom contact sweet-spot or gravity-aligned drogue basket.
                t_pitch = float(t_radio.get("pitch_rad", 0.035)) if range_to_tanker < 120.0 else 0.035
                c_tp, s_tp = math.cos(t_pitch), math.sin(t_pitch)
                piv_ahead = pivot_body[0] * c_tp + pivot_body[2] * s_tp
                piv_below = -pivot_body[0] * s_tp + pivot_body[2] * c_tp

                if is_drogue:
                    hose_aft, hose_drop = _solve_hose_catenary(15.2, t_alt, t_tas)
                    tip_ahead = piv_ahead - hose_aft
                    tip_right = pivot_body[1]
                    tip_below = piv_below + hose_drop
                    # Inside visual sight range (< 85 m), optically track live basket including bow-wave deflection
                    if range_to_tanker < 85.0 and "tip_body_m" in t_radio and t_refuel_state in (2, 3):
                        tb = t_radio["tip_body_m"]
                        if t_refuel_state == 2:
                            tip_ahead = tb[0] * c_tp + tb[2] * s_tp
                            tip_right = tb[1]
                            tip_below = -tb[0] * s_tp + tb[2] * c_tp
                        else:
                            # Coupled in Contact: push 0.90 m forward into flexible hose slack loop!
                            tip_ahead = piv_ahead - (hose_aft - 0.90)
                            tip_right = pivot_body[1]
                            tip_below = piv_below + hose_drop
                else:
                    # Flying boom nominal sweet-spot: 11.2 m length @ -30 deg in tanker body axes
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
                phase = str(st.get("refuel_phase", "astern"))
                lead_cs = str(params.get("lead_receiver_callsign", "") or "")
                lead_done = True
                if lead_cs:
                    lead_phase = str(self._behavior_state.get(lead_cs, {}).get("refuel_phase", "astern"))
                    lead_done = lead_phase in ("disconnect", "echelon")

                target_transfer_kg = float(params.get("target_transfer_kg", 400.0))
                fuel_gained_kg = float(own.fuel_kg) - float(st.get("initial_fuel_kg", float(own.fuel_kg)))
                if t_refuel_state == 3 and range_to_tanker < 65.0:
                    st["contact_seen"] = True

                if phase == "observation":
                    slot_ahead, slot_right, slot_below = -65.0, -55.0, 12.0
                    if lead_done and range_to_tanker < 220.0:
                        phase = "pre_contact"
                elif phase == "astern":
                    slot_ahead = -58.0 if is_drogue else -54.0
                    slot_right = contact_right
                    slot_below = contact_below + 5.5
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
                elif phase == "disconnect":
                    slot_ahead, slot_right, slot_below = contact_ahead - 22.0, contact_right + 12.0, contact_below + 6.0
                    if own_ahead < contact_ahead - 15.0:
                        phase = "echelon"
                else:  # echelon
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
                st["refuel_phase"] = phase

                # Wake-trimming integral compensation: heavy tanker Biot-Savart downwash (~1.5-2.5 m/s) creates
                # a ~5-8 m steady-state droop in a proportional HSA altitude loop unless integral trim stays active!
                int_along = float(st.get("int_along", 0.0))
                if abs(along_err) < 12.0 and abs(rel_along_v) < 2.5:
                    int_along = max(-14.0, min(14.0, int_along + 0.55 * along_err * dt_ctl))
                else:
                    int_along *= 0.88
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

                # Smooth kinematic braking curve matched to real clean-fighter idle drag (~0.85 m/s^2 at 6.5 km)
                # so multi-km approaches decelerate asymptotically into PreContact with ZERO overshoot!
                if phase in ("astern", "observation") and abs(along_err) > 15.0:
                    v_des = math.copysign(min(55.0, math.sqrt(2.0 * 0.90 * abs(along_err))), along_err)
                    spd_corr = max(-30.0, min(55.0, v_des - 0.85 * (rel_along_v - v_des)))
                elif phase == "cleared":
                    # Controlled final creep into boom nozzle / drogue basket (<= 3.8 m/s far, <= 0.55 m/s inside 2.0 m)
                    creep_cap = 0.55 if abs(along_err) < 2.0 else 3.8
                    spd_corr = max(-creep_cap, min(creep_cap, 0.55 * along_err + int_along - 1.70 * rel_along_v))
                elif phase == "pre_contact" and abs(along_err) > 18.0:
                    v_des = math.copysign(min(40.0, math.sqrt(2.0 * 0.85 * abs(along_err))), along_err)
                    spd_corr = max(-25.0, min(40.0, v_des - 0.85 * (rel_along_v - v_des)))
                else:
                    spd_corr = max(-18.0, min(18.0, 0.55 * along_err + int_along - 1.75 * rel_along_v))

                hdg_corr = max(-0.30, min(0.30, 0.014 * cross_err + int_cross - 0.028 * rel_cross_v))
                alt_lead = max(-28.0, min(28.0, 1.8 * t_vs + 0.72 * alt_err + int_alt - 1.55 * rel_alt_v))

                cmd_tas = max(155.0, min(275.0, t_tas + spd_corr))
                cmd_hdg = _wrap_angle_rad(t_hdg + hdg_corr)
                cmd_alt = max(500.0, (t_alt - slot_below) + alt_lead)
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
                "lat_rad": float(cst.latitude_rad),
                "lon_rad": float(cst.longitude_rad),
                "alt_m": float(cst.altitude_msl_m),
                "roll_rad": float(cst.roll_rad),
                "pitch_rad": float(cst.pitch_rad),
                "yaw_rad": float(cst.yaw_rad),
                "sea_state": int(cst.sea_state),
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
        hits = sum(1 for w in weapons if getattr(w, "end_reason", "") in ("hit", "proximity_detonation", "impact"))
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
