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
from pathlib import Path
from typing import Any, Mapping, Sequence

from .agent import Agent, Referee
from .world import (
    AmtiMode,
    DestructionModeV1,
    PatternKind,
    PayloadState,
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

        for ac in self._spec["aircraft"]:
            cs = str(ac["callsign"])
            ac_type = str(ac["type"])
            if ":" not in ac_type:
                ac_type = f"jsbsim:{ac_type}"
            v = world.create_vehicle(
                name=cs,
                type=ac_type,
                latitude_deg=float(ac["latitude_deg"]),
                longitude_deg=float(ac["longitude_deg"]),
                altitude_msl_m=float(ac["altitude_msl_m"]),
                heading_deg=float(ac.get("heading_deg", 0.0)),
                airspeed_ms=float(ac["airspeed_ms"]),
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
            vehicles_by_cs[cs] = v
            self._agent_meta[cs] = {
                "side": str(ac.get("side", "neutral")),
                "type": ac_type,
                "behavior": str(ac.get("behavior", "none")),
                "behavior_params": dict(ac.get("behavior_params", {}) or {}),
                "initial_heading_deg": float(ac.get("heading_deg", 0.0)),
                "initial_altitude_m": float(ac["altitude_msl_m"]),
                "initial_speed_ms": float(ac["airspeed_ms"]),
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
        st: dict[str, Any] = {"initialized": True, "last_action_s": -1e9, "shots": 0, "dogfight_phase": 0}
        self._behavior_state[callsign] = st

        if beh == "none":
            return

        # Power on & configure air radar if requested and present on this airframe
        want_radar = bool(params.get("radar_search", beh in ("bvr_patrol", "awacs_orbit", "dogfight")))
        if want_radar:
            try:
                for p in agent.payloads:
                    if p.family == "air_radar":
                        agent.set_payload_state(p.index, PayloadState.OPERATING)
                        agent.amti_search(p.index, AmtiMode.RANGE_WHILE_SEARCH)
                        st["radar_payload"] = p.index
                        break
            except Exception:
                pass

        # Issue initial Agent flight guidance
        try:
            if beh in ("awacs_orbit", "tanker_orbit") and params.get("role") != "receiver":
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
        if now_s - st["last_action_s"] < 1.0:
            return
        st["last_action_s"] = now_s
        params = meta["behavior_params"]

        # C2 auto-consent approval through Agent handle
        try:
            for req in agent.consent_requests():
                agent.answer_consent(req.system, req.request_id, True)
        except Exception:
            pass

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
                                        agent.set_payload_state(p.index, PayloadState.OPERATING)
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

        now_s = float(self._world.time)
        for cs, agent in self._agents.items():
            if not actions or cs not in actions:
                self._step_behavior(cs, agent, now_s)

        self._world.step(max(1, int(steps)))

        observations = self.observe_all()
        summary = self.debrief()
        done = bool(summary["done"])
        info = {
            "scenario_id": self.scenario_id,
            "sim_time": summary["sim_time"],
            "referee": summary,
        }
        return observations, summary, done, info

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

        for cs, agent in self._agents.items():
            side = self._agent_meta[cs]["side"]
            initial_by_side[side] = initial_by_side.get(side, 0) + 1
            if agent.vehicle_id in live_ids:
                st = ref.state(agent.vehicle_id)
                if not st.crashed and not st.diverged:
                    alive_by_side[side] = alive_by_side.get(side, 0) + 1
                fuel_by_callsign[cs] = float(st.fuel_kg)

        weapons = ref.weapons()
        hits = sum(1 for w in weapons if getattr(w, "end_reason", "") in ("hit", "proximity_detonation", "impact"))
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
            "weapons_released": len(weapons),
            "weapon_hits": hits,
            "fuel_kg": fuel_by_callsign,
            "recording": bool(self._world.recording),
            "published": bool(self._world.published),
        }

    def close(self) -> None:
        if self._world is not None:
            self._world.close()
            self._world = None
        self._referee = None
        self._agents.clear()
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
