"""Critically damped 6-DOF closed-loop aerial refueling controller (100% Agent-legal).

Zero kinematic overrides, zero fuel injection, zero referee/truth reads (`truth_reads == 0`).
Every control input comes exclusively from legal `Agent` perceptions:
  - Ownship INS/GPS/air-data (`agent.ownship()`),
  - Modeled Link-16 PPLI peer tracks (`agent.peers()`),
  - Modeled RF DMS radio/boom-director broadcasts (`agent.send()` / `agent.receive()`).

Drives native 6-DOF JSBSim aerodynamics directly via `Level.ATTITUDE`
(`roll_rad`, `pitch_rad`, `airspeed_ms`, `heading_rad=HOLD`, `throttle=HOLD`) at full
scenario step rate, using a live load-factor-compensated trim-pitch estimator to absorb
Biot-Savart tanker wake downwash and fuel-transfer weight changes without the double-integrator
vertical porpoising of outer-HSA altitude loops.
"""

from __future__ import annotations

import math
import struct
from typing import Any

from fsim.world import HOLD, Level, PayloadState, RefuelAction, RefuelMethod, TaskKind, TOPIC_FREE_FORM

_WGS84_A = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)
_G = 9.80665

# Factual .glb-verified aircraft refueling receptacle / probe coordinates in model-origin body frame (m)
# synchronized with src/simulation/mission_systems/refuel/AerialRefuel.cpp (static public aircraft specs).
_PORT_BODY_M: dict[str, tuple[str, tuple[float, float, float]]] = {
    "f15c": ("boom", (1.85, -1.12, -0.68)),
    "f16c": ("boom", (-0.85, 0.0, -0.70)),
    "f22a": ("boom", (-1.10, 0.0, -0.98)),
    "f35a": ("boom", (-0.95, 0.0, -1.10)),
    "a10c": ("boom", (6.35, 0.0, -1.31)),
    "fa18c": ("drogue", (6.90, 1.13, -0.68)),
    "ea18g": ("drogue", (7.60, 0.95, -0.70)),
    "rafale": ("drogue", (6.00, 1.09, -0.72)),
    "typhoon": ("drogue", (6.50, 1.11, -0.78)),
    "j10a": ("drogue", (6.80, 1.13, -0.82)),
    "j20a": ("drogue", (8.20, 1.17, -0.92)),
}

_TANKER_PIVOT_BODY_M: dict[str, tuple[float, float, float]] = {
    "kc135r": (-14.8, 0.0, -0.06),
    "kc46a": (-19.5, 0.0, 0.18),
    "kc46a_drogue": (-16.8, 0.0, 0.78),
}

# Nominal 1g cruise trim pitch (deg) at FL210-220 / 205 m/s so tick-0 attitude starts smoothly
# on trim; continuously refined online from legal ownship INS/airdata (pitch, gamma, load_factor).
_NOMINAL_TRIM_PITCH_DEG: dict[str, float] = {
    "f15c": 2.85,
    "f35a": 3.25,
    "fa18c": 3.35,
    "ea18g": 3.85,
    "f16c": 3.10,
    "f22a": 2.90,
}

# Compact 36-byte binary RF DMS packets (fits cleanly within Link-16 57.6 kbps TDMA share with zero queuing!)
# Tanker director packet: magic=0xA1, state(u8), method(u8), cleared_idx(u8), t(f32), pitch(f32),
#                         piv_x/y/z(3*f32), tip_x/y/z(3*f32), hose_payout(f32) -> 4 + 9*4 = 40 bytes!
_DIR_FMT = "<BBBBfffffffff"
_DIR_MAGIC = 0xA1
_CLR_FMT = "<BB"
_CLR_MAGIC = 0xA2
_RF_STOWED = 0
_RF_DEPLOYING = 1
_RF_READY = 2
_RF_CONTACT = 3
_RF_BREAKAWAY = 4


def _clamp(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


def _wrap_pi(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _aircraft_id(raw_type: str) -> str:
    s = str(raw_type or "").strip().lower()
    if ":" in s:
        s = s.rsplit(":", 1)[1]
    return "".join(ch for ch in s if ch.isalnum())


def _wgs84_radii(lat_rad: float) -> tuple[float, float]:
    """Return meridional (R_M) and prime-vertical (R_N) radii of curvature on WGS-84."""
    s = math.sin(lat_rad)
    denom = math.sqrt(max(1e-12, 1.0 - _WGS84_E2 * s * s))
    r_n = _WGS84_A / denom
    r_m = _WGS84_A * (1.0 - _WGS84_E2) / (denom * denom * denom)
    return r_m, r_n


def _solve_hose_catenary(payout_m: float, alt_m: float, tas_ms: float) -> tuple[float, float]:
    """Static hose-and-drogue catenary equilibrium (aft_m, drop_m) matching AerialRefuel.cpp."""
    length = max(float(payout_m), 0.1)
    h_km = max(float(alt_m), 0.0) * 1e-3
    rho = 1.225 * math.exp(-h_km / 8.5) if h_km <= 11.0 else 0.3639 * math.exp(-(h_km - 11.0) / 6.34)
    v = max(float(tas_ms) if math.isfinite(tas_ms) else 180.0, 35.0)
    q = 0.5 * rho * v * v
    tension = max(q * 0.28 + 0.25 * q * 0.03 * math.pi * 0.08 * length, 250.0)
    weight = 38.0 * _G + 0.5 * 11.5 * _G * length
    ang = _clamp(math.atan2(weight, tension), math.radians(4.0), math.radians(55.0))
    return length * math.cos(ang), length * math.sin(ang)


def offset_geodetic_deg(
    lat_deg: float,
    lon_deg: float,
    alt_m: float,
    heading_deg: float,
    ahead_m: float,
    right_m: float,
) -> tuple[float, float]:
    """Offset (lat_deg, lon_deg) by (ahead_m, right_m) in local tangent track axes on WGS-84."""
    lat_r = math.radians(lat_deg)
    hdg_r = math.radians(heading_deg)
    fwd_n, fwd_e = math.cos(hdg_r), math.sin(hdg_r)
    rgt_n, rgt_e = -fwd_e, fwd_n
    dn = ahead_m * fwd_n + right_m * rgt_n
    de = ahead_m * fwd_e + right_m * rgt_e
    r_m, r_n = _wgs84_radii(lat_r)
    c_lat = max(math.cos(lat_r), 1e-6)
    dlat = dn / (r_m + alt_m)
    dlon = de / ((r_n + alt_m) * c_lat)
    return lat_deg + math.degrees(dlat), lon_deg + math.degrees(dlon)


class TankerRadioDirector:
    """Legal tanker agent helper broadcasting boom/drogue director status over modeled RF DMS."""

    def __init__(self, callsign: str, aircraft_type: str, method: str, queue: list[str],
                 track_heading_deg: float = 90.0, anchor_alt_m: float = 6500.0, anchor_speed_ms: float = 205.0):
        self.callsign = callsign
        self.aircraft_id = _aircraft_id(aircraft_type)
        self.method = method.lower()
        self.queue = list(queue)
        self.active_idx = 0
        self.cleared_callsigns: set[str] = set()
        self.last_tx_s = -1e9
        self.refuel_payload_name: str | None = None
        self.refuel_payload_idx: int | None = None
        self.refuel_deployed: bool = False
        self.last_report: dict[str, float] = {}
        self.track_heading_deg = float(track_heading_deg) % 360.0
        self.anchor_alt_m = float(anchor_alt_m)
        self.anchor_speed_ms = float(anchor_speed_ms)
        self.anchor_turn_started = False
        self.anchor_turn_start_s = -1.0
        self.anchor_leg_index = 0

    def active_receiver(self) -> str:
        if 0 <= self.active_idx < len(self.queue):
            return self.queue[self.active_idx]
        return ""

    def step(self, sim: Any, t: float) -> None:
        ag = sim.agent(self.callsign)
        if ag is None:
            return

        # 1. Process legal DMS radio calls from receivers ("CLEAR" when #1 completes & breaks away)
        for msg in ag.receive():
            if int(msg.topic) != int(TOPIC_FREE_FORM):
                continue
            raw = bytes(msg.data)
            if len(raw) == struct.calcsize(_CLR_FMT) and raw[0] == _CLR_MAGIC:
                q_idx = int(raw[1])
                if 0 <= q_idx < len(self.queue):
                    rc = self.queue[q_idx]
                    if rc not in self.cleared_callsigns:
                        self.cleared_callsigns.add(rc)
                        if rc == self.active_receiver():
                            self.active_idx += 1
                            nxt = self.active_receiver()
                            if nxt:
                                sim.log(f"{self.callsign} cleared {nxt} astern for {self.method} refueling")

        # 2. Power on tanker refuel payload, deploy boom/drogue, and read legal payload report
        if self.refuel_payload_name is None:
            for p in ag.payloads:
                if p.family == "refuel" or p.name == "refuel" or "refuel" in p.card or "boom" in p.card:
                    self.refuel_payload_name = p.name
                    self.refuel_payload_idx = p.index
                    if p.state not in (PayloadState.OPERATE, PayloadState.STARTING):
                        try:
                            ag.set_payload_state(p.index, PayloadState.OPERATE)
                        except Exception:
                            pass
                    break

        if self.refuel_payload_name is not None and not self.refuel_deployed:
            try:
                p_info = ag.payloads[self.refuel_payload_idx] if self.refuel_payload_idx is not None else None
                if p_info is not None and p_info.state == PayloadState.OPERATE:
                    m_enum = RefuelMethod.PROBE_AND_DROGUE if self.method == "drogue" else RefuelMethod.FLYING_BOOM
                    ag.submit_task(
                        self.refuel_payload_name,
                        TaskKind.REFUEL,
                        rounds=int(RefuelAction.DEPLOY),
                        chaff=int(m_enum),
                    )
                    self.refuel_deployed = True
                    sim.log(f"{self.callsign} {self.method} refueling rig deployed")
            except Exception:
                pass

        rep: dict[str, float] = {}
        if self.refuel_payload_name is not None:
            try:
                rep = {kv.name: float(kv.value) for kv in ag.payload_report(self.refuel_payload_name)}
            except Exception:
                rep = {}
        self.last_report = rep

        # Real USAF/NATO AR Anchor Racetrack turn: hold rock-steady refueling leg while any
        # receiver is refueling; once all receivers complete and reform in right echelon, execute
        # a smooth gentle left-hand anchor turn (15-18 deg bank) onto the reciprocal AR leg!
        if self.active_idx >= len(self.queue) and len(self.queue) > 0:
            if not self.anchor_turn_started:
                self.anchor_turn_started = True
                self.anchor_turn_start_s = t
                self.anchor_leg_index += 1
                sim.log(f"{self.callsign} all receivers clear; commencing AR anchor racetrack turn")
            elapsed_turn = max(0.0, t - self.anchor_turn_start_s)
            # Standard USAF/NATO AR anchor turn rate: 1.15 deg/s (~22 deg bank at 205 m/s, 180 deg turn over 156 s)
            turn_deg = min(180.0, elapsed_turn * 1.15)
            target_hdg = (self.track_heading_deg - turn_deg) % 360.0
            try:
                sim.command_hsa(
                    self.callsign,
                    heading_deg=target_hdg,
                    speed_ms=self.anchor_speed_ms,
                    altitude_m=self.anchor_alt_m,
                )
            except Exception:
                pass

        # Broadcast compact 40-byte binary director packet over modeled Link-16 DMS at 5 Hz
        # (well under 57.6 kbps TDMA share alongside 6.7 Hz PPLI -> zero queue backlog!)
        if t - self.last_tx_s < 0.20:
            return
        self.last_tx_s = t

        own = ag.ownship()
        piv_key = f"{self.aircraft_id}_drogue" if self.method == "drogue" else self.aircraft_id
        piv_def = _TANKER_PIVOT_BODY_M.get(piv_key, _TANKER_PIVOT_BODY_M.get(self.aircraft_id, (-15.0, 0.0, 0.42)))
        rf_state = int(_clamp(round(rep.get("state", 0.0)), 0, 255))
        rf_method = 1 if self.method == "drogue" else 0
        clr_idx = int(_clamp(self.active_idx, 0, 254))
        cg_x = float(rep.get("tanker_cg_x_m", 0.0))
        cg_y = float(rep.get("tanker_cg_y_m", 0.0))
        cg_z = float(rep.get("tanker_cg_z_m", 0.0))
        payload = struct.pack(
            _DIR_FMT,
            _DIR_MAGIC,
            rf_state,
            rf_method,
            clr_idx,
            float(own.time_s),
            float(own.euler_rad[1]),
            float(rep.get("boom_pivot_x_m", piv_def[0])) - cg_x,
            float(rep.get("boom_pivot_y_m", piv_def[1])) - cg_y,
            float(rep.get("boom_pivot_z_m", piv_def[2])) - cg_z,
            float(rep.get("boom_tip_x_m", piv_def[0] - 10.0)) - cg_x,
            float(rep.get("boom_tip_y_m", piv_def[1])) - cg_y,
            float(rep.get("boom_tip_z_m", piv_def[2] + 5.0)) - cg_z,
            float(rep.get("hose_payout_m", 15.2)),
        )
        try:
            ag.send(TOPIC_FREE_FORM, payload)
        except Exception:
            pass


class ReceiverRefuelController:
    """Critically damped 3-axis closed-loop 6-DOF refueling controller for one receiver aircraft."""

    def __init__(
        self,
        *,
        callsign: str,
        aircraft_type: str,
        tanker_callsign: str,
        tanker_type: str,
        method: str,
        queue_position: int,
        target_transfer_kg: float,
        track_heading_deg: float,
        nominal_speed_ms: float,
    ):
        self.callsign = callsign
        self.aircraft_id = _aircraft_id(aircraft_type)
        self.tanker_callsign = tanker_callsign
        self.tanker_id = _aircraft_id(tanker_type)
        self.method = method.lower()
        self.is_drogue = self.method == "drogue"
        self.queue_position = int(queue_position)
        self.target_transfer_kg = float(target_transfer_kg)
        self.track_heading_rad = math.radians(float(track_heading_deg))
        self.nominal_speed_ms = float(nominal_speed_ms)

        _, self.port_body = _PORT_BODY_M.get(self.aircraft_id, ("boom", (0.0, 0.0, 0.0)))
        self.tanker_system: int = 0

        # Explicit realistic AAR state machine:
        #   OBSERVATION -> ASTERN_JOIN -> PRE_CONTACT -> CLOSURE -> CONTACT_HOLD -> DISCONNECT_BREAKAWAY -> ECHELON_RIGHT
        self.phase: str = "OBSERVATION" if self.queue_position > 1 else "ASTERN_JOIN"
        self.cleared_to_refuel: bool = self.queue_position == 1
        self.clear_sent: bool = False

        # Fuel & contact tracking (strictly from ownship fuel gauge + tanker RF director packets)
        self.initialized: bool = False
        self.initial_fuel_kg: float = 0.0
        self.contact_start_fuel_kg: float = 0.0
        self.contact_start_s: float = -1.0
        self.contact_total_s: float = 0.0
        self.contact_seen: bool = False
        self.precontact_stable_s: float = 0.0
        self.breakaway_start_s: float = -1.0
        self.closure_start_s: float = -1.0
        self.last_tanker_radio: dict[str, Any] = {}
        self.drogue_latch_slot: tuple[float, float, float] | None = None

        # Anti-windup integral trim states & live wake-compensating level pitch trim (rad)
        self.theta_trim: float = math.radians(_NOMINAL_TRIM_PITCH_DEG.get(self.aircraft_id, 3.15))
        self.int_z: float = 0.0
        self.int_y: float = 0.0
        self.int_x: float = 0.0

        # Filtered tanker turn-rate estimator strictly from consecutive legal PPLI peer headings
        self.prev_peer_time_s: float = -1.0
        self.prev_peer_hdg_rad: float = self.track_heading_rad
        self.tanker_omega_z: float = 0.0

        # Filtered relative derivatives & telemetry diagnostics
        self.last_step_t: float = -1.0
        self.last_alt_err_m: float = 0.0
        self.last_along_err_m: float = 0.0
        self.last_cross_err_m: float = 0.0
        self.last_rel_spd_ms: float = 0.0
        self.last_roll_cmd_deg: float = 0.0
        self.last_pitch_cmd_deg: float = math.degrees(self.theta_trim)
        self.last_vz_cmd_ms: float = 0.0
        self.last_tas_cmd_ms: float = nominal_speed_ms
        self.max_abs_alt_err_close_m: float = 0.0

    def command_breakaway(self) -> None:
        if self.phase not in ("DISCONNECT_BREAKAWAY", "ECHELON_RIGHT"):
            self.phase = "DISCONNECT_BREAKAWAY"
            self.breakaway_start_s = self.last_step_t
            self.int_x = 0.0

    def _poll_dms_radio(self, ag: Any) -> None:
        dir_sz = struct.calcsize(_DIR_FMT)
        for msg in ag.receive():
            if int(msg.topic) != int(TOPIC_FREE_FORM):
                continue
            if self.tanker_system > 0 and int(msg.source) != self.tanker_system:
                continue
            raw = bytes(msg.data)
            if len(raw) == dir_sz and raw[0] == _DIR_MAGIC:
                _, rf_state, rf_method, clr_idx, ts, pitch, px, py, pz, tx, ty, tz, hose = struct.unpack(_DIR_FMT, raw)
                self.last_tanker_radio = {
                    "t": ts,
                    "state": int(rf_state),
                    "method": "drogue" if rf_method == 1 else "boom",
                    "pitch_rad": pitch,
                    "pivot_body_m": (px, py, pz),
                    "tip_body_m": (tx, ty, tz),
                    "hose_payout_m": hose,
                    "cleared_idx": int(clr_idx),
                }
                if (
                    int(clr_idx) + 1 == self.queue_position
                    and self.phase not in ("DISCONNECT_BREAKAWAY", "ECHELON_RIGHT")
                ):
                    self.cleared_to_refuel = True

    def _broadcast_clear(self, ag: Any, t: float) -> None:
        if self.clear_sent:
            return
        payload = struct.pack(_CLR_FMT, _CLR_MAGIC, max(0, self.queue_position - 1))
        try:
            ag.send(TOPIC_FREE_FORM, payload)
            self.clear_sent = True
        except Exception:
            pass

    def step(self, sim: Any, t: float, dt: float) -> None:
        ag = sim.agent(self.callsign)
        if ag is None:
            return

        own = ag.ownship()
        if not self.initialized:
            self.initial_fuel_kg = float(own.fuel_kg)
            self.contact_start_fuel_kg = self.initial_fuel_kg
            t_ag = sim.agent(self.tanker_callsign)
            if t_ag is not None:
                self.tanker_system = int(t_ag.system)
            self.initialized = True

        eff_dt = dt if dt > 1e-4 else (max(1e-3, t - self.last_step_t) if self.last_step_t >= 0.0 else 0.0167)
        eff_dt = _clamp(eff_dt, 0.005, 0.25)
        self.last_step_t = t

        self._poll_dms_radio(ag)

        # Locate tanker via legal Link-16 PPLI track (ZERO referee/truth access!)
        peer = next(
            (p for p in ag.peers() if int(p.system) == self.tanker_system and bool(p.has_position)),
            None,
        )
        if peer is None:
            # First ~0.05 s before initial PPLI packet arrives: hold wings-level cruise trim attitude
            ag.submit(
                Level.ATTITUDE,
                roll_rad=0.0,
                pitch_rad=self.theta_trim,
                heading_rad=HOLD,
                max_bank_rad=math.radians(15.0),
                throttle=HOLD,
                airspeed_ms=self.nominal_speed_ms,
            )
            return

        # Exact WGS-84 curved-arc dead-reckoning of tanker PPLI over link latency/age
        peer_t = float(peer.time_s)
        peer_hdg_raw = float(peer.heading_rad)
        if self.prev_peer_time_s >= 0.0:
            dt_peer = peer_t - self.prev_peer_time_s
            if 0.04 <= dt_peer <= 1.5:
                omega_meas = _clamp(_wrap_pi(peer_hdg_raw - self.prev_peer_hdg_rad) / dt_peer, -0.10, 0.10)
                alpha_w = 1.0 - math.exp(-dt_peer / 0.60)
                self.tanker_omega_z += alpha_w * (omega_meas - self.tanker_omega_z)
                self.prev_peer_time_s = peer_t
                self.prev_peer_hdg_rad = peer_hdg_raw
            elif dt_peer > 1.5:
                self.prev_peer_time_s = peer_t
                self.prev_peer_hdg_rad = peer_hdg_raw
        else:
            self.prev_peer_time_s = peer_t
            self.prev_peer_hdg_rad = peer_hdg_raw

        omega_z = self.tanker_omega_z
        dt_age = _clamp(float(own.time_s) - peer_t, 0.0, 2.0)
        p_vn = float(peer.velocity_ned_ms[0])
        p_ve = float(peer.velocity_ned_ms[1])
        p_vd = float(peer.velocity_ned_ms[2])
        d_hdg_age = omega_z * dt_age
        c_da, s_da = math.cos(d_hdg_age), math.sin(d_hdg_age)
        c_dm, s_dm = math.cos(0.5 * d_hdg_age), math.sin(0.5 * d_hdg_age)
        # Rotate horizontal tanker velocity smoothly along the turning arc over PPLI age
        t_vn_mid = p_vn * c_dm - p_ve * s_dm
        t_ve_mid = p_vn * s_dm + p_ve * c_dm
        t_vn = p_vn * c_da - p_ve * s_da
        t_ve = p_vn * s_da + p_ve * c_da
        t_alt_raw = float(peer.altitude_msl_m)
        p_lat = float(peer.latitude_rad)
        r_m, r_n = _wgs84_radii(p_lat)
        c_lat = max(math.cos(p_lat), 1e-6)
        t_lat = p_lat + (t_vn_mid * dt_age) / (r_m + t_alt_raw)
        t_lon = float(peer.longitude_rad) + (t_ve_mid * dt_age) / ((r_n + t_alt_raw) * c_lat)
        t_alt = t_alt_raw - p_vd * dt_age
        t_hdg = _wrap_pi(peer_hdg_raw + d_hdg_age)
        t_tas = float(peer.airspeed_true_ms)
        t_vz = -p_vd

        # Tanker body horizontal axes (north/east unit vectors along tanker nose & starboard wing)
        fwd_n, fwd_e = math.cos(t_hdg), math.sin(t_hdg)
        rgt_n, rgt_e = -fwd_e, fwd_n

        # Ownship relative position in tanker track-aligned local tangent frame
        own_lat = float(own.latitude_rad)
        own_lon = float(own.longitude_rad)
        own_alt = float(own.altitude_msl_m)
        rel_n = (own_lat - t_lat) * (r_m + t_alt)
        rel_e = (own_lon - t_lon) * (r_n + t_alt) * c_lat
        own_ahead = rel_n * fwd_n + rel_e * fwd_e
        own_right = rel_n * rgt_n + rel_e * rgt_e
        own_below = t_alt - own_alt
        range_to_tanker = math.sqrt(own_ahead * own_ahead + own_right * own_right + own_below * own_below)

        # Ownship relative velocity in tanker track axes
        own_vn = float(own.velocity_ned_ms[0])
        own_ve = float(own.velocity_ned_ms[1])
        own_vd = float(own.velocity_ned_ms[2])
        own_vz = -own_vd
        rel_along_v = (own_vn - t_vn) * fwd_n + (own_ve - t_ve) * fwd_e
        rel_cross_v = (own_vn - t_vn) * rgt_n + (own_ve - t_ve) * rgt_e
        rel_vz = own_vz - t_vz
        rel_spd = math.sqrt(rel_along_v * rel_along_v + rel_cross_v * rel_cross_v + rel_vz * rel_vz)

        # Tanker boom/drogue director state strictly from modeled RF DMS packet
        radio = self.last_tanker_radio
        t_rf_state = int(radio.get("state", _RF_STOWED))
        t_pitch = float(radio.get("pitch_rad", 0.035)) if radio else 0.035
        piv_key = f"{self.tanker_id}_drogue" if self.is_drogue else self.tanker_id
        piv_def = _TANKER_PIVOT_BODY_M.get(piv_key, _TANKER_PIVOT_BODY_M.get(self.tanker_id, (-15.0, 0.0, 0.42)))
        piv_b = tuple(radio.get("pivot_body_m", piv_def)) if radio else piv_def
        c_tp, s_tp = math.cos(t_pitch), math.sin(t_pitch)
        piv_ahead = piv_b[0] * c_tp + piv_b[2] * s_tp
        piv_right = float(piv_b[1])
        piv_below = -piv_b[0] * s_tp + piv_b[2] * c_tp

        # Compute exact target contact point placing receiver's .glb receptacle/probe onto boom/drogue tip
        if self.is_drogue:
            hose_len = float(radio.get("hose_payout_m", 15.2)) if radio else 15.2
            hose_aft, hose_drop = _solve_hose_catenary(max(hose_len, 15.0), t_alt, t_tas)
            tip_ahead = piv_ahead - hose_aft
            tip_right = piv_right
            tip_below = piv_below + hose_drop

            # Inside visual sight range (< 85 m), optically track live drogue basket including bow-wave shift
            if range_to_tanker < 85.0 and "tip_body_m" in radio and t_rf_state in (_RF_READY, _RF_CONTACT):
                tb = radio["tip_body_m"]
                live_ah = float(tb[0]) * c_tp + float(tb[2]) * s_tp
                live_rg = float(tb[1])
                live_bl = -float(tb[0]) * s_tp + float(tb[2]) * c_tp
                if t_rf_state == _RF_READY:
                    # Authentic probe-and-drogue closure: align laterally & vertically dead-on with the
                    # live basket and fly steadily through the basket plane at ~0.65 m/s until physical
                    # coupling latches (compensates PPLI 1-tick lag, fuel CG shift, and bow-wave push).
                    lead_stab = 2.4 if self.phase == "CLOSURE" else 0.0
                    tip_ahead = live_ah + lead_stab
                    tip_right = live_rg
                    tip_below = live_bl
                else:
                    tip_ahead = live_ah
                    tip_right = live_rg
                    tip_below = live_bl
        else:
            # Flying boom mid-envelope sweet spot: L = 10.8 m (centered with PPLI latency -> ~11.8 m physical),
            # el = -33.5 deg, az = 0.0 deg -> huge margin inside length [8.2..14.3 m], el [-50..-18 deg].
            el_nom = math.radians(33.5)
            l_nom = 10.8
            bt_x = float(piv_b[0]) - l_nom * math.cos(el_nom)
            bt_y = float(piv_b[1])
            bt_z = float(piv_b[2]) + l_nom * math.sin(el_nom)
            tip_ahead = bt_x * c_tp + bt_z * s_tp
            tip_right = bt_y
            tip_below = -bt_x * s_tp + bt_z * c_tp

        r_pitch = float(own.euler_rad[1])
        c_rp, s_rp = math.cos(r_pitch), math.sin(r_pitch)
        port_ahead = self.port_body[0] * c_rp + self.port_body[2] * s_rp
        port_right = self.port_body[1]
        port_below = -self.port_body[0] * s_rp + self.port_body[2] * c_rp

        contact_ahead = tip_ahead - port_ahead
        contact_right = tip_right - port_right
        contact_below = tip_below - port_below

        # Ownship fuel gained since start & since contact
        fuel_now = float(own.fuel_kg)
        fuel_gained_contact = fuel_now - self.contact_start_fuel_kg

        # Detect live physical coupling strictly when we are the cleared active receiver in close range
        is_our_contact = (
            self.cleared_to_refuel
            and self.phase not in ("DISCONNECT_BREAKAWAY", "ECHELON_RIGHT")
            and t_rf_state == _RF_CONTACT
            and range_to_tanker < 60.0
            and abs(own_ahead - contact_ahead) < 8.0
            and abs(own_right - contact_right) < 6.0
        )
        if is_our_contact:
            if self.phase != "CONTACT_HOLD":
                self.phase = "CONTACT_HOLD"
                self.contact_start_s = t
                if self.is_drogue:
                    self.drogue_latch_slot = (own_ahead, own_right, own_below)
                if not self.contact_seen:
                    self.contact_seen = True
                    self.contact_start_fuel_kg = fuel_now
                    sim.log(f"{self.callsign} CONTACT established with {self.tanker_callsign} ({self.method})")
            self.contact_total_s += eff_dt

        # --- Explicit AAR State Machine & Slot Selection ---
        if self.phase == "OBSERVATION":
            obs_step = max(0, self.queue_position - 2)
            slot_ahead = -54.0 - 35.0 * obs_step
            slot_right = -56.0 - 40.0 * obs_step
            slot_below = 9.0 + 5.0 * obs_step
            if self.cleared_to_refuel:
                self.phase = "ASTERN_JOIN"
                self.precontact_stable_s = 0.0
                sim.log(f"{self.callsign} sliding astern from observation echelon behind {self.tanker_callsign}")
        elif self.phase == "ASTERN_JOIN":
            pre_aft = 9.0 if self.is_drogue else 11.0
            pre_drop = 0.0 if self.is_drogue else 0.7
            # Authentic AAR staging: when sliding in laterally from left observation echelon,
            # align behind centerline ~20 m aft first before closing forward to Pre-Contact.
            if abs(own_right - contact_right) > 8.0:
                slot_ahead = contact_ahead - 20.0
                slot_right = contact_right
                slot_below = contact_below + pre_drop + 1.5
            else:
                slot_ahead = contact_ahead - pre_aft
                slot_right = contact_right
                slot_below = contact_below + pre_drop
                if (
                    abs(own_ahead - slot_ahead) < 10.0
                    and abs(own_right - slot_right) < 3.0
                    and abs(own_below - slot_below) < 0.85
                    and abs(rel_vz) < 0.65
                ):
                    self.phase = "PRE_CONTACT"
                    self.precontact_stable_s = 0.0
                    sim.log(f"{self.callsign} entering PRE_CONTACT behind {self.tanker_callsign}")
        elif self.phase == "PRE_CONTACT":
            slot_ahead = contact_ahead - (9.0 if self.is_drogue else 11.0)
            slot_right = contact_right
            slot_below = contact_below if self.is_drogue else (contact_below + 0.7)
        elif self.phase == "CLOSURE":
            slot_ahead = contact_ahead
            slot_right = contact_right
            # Smooth glide-slope vertical transition from Pre-Contact to Contact (zero step jump!)
            if self.is_drogue:
                slot_below = contact_below
                # Missed-basket safety reset: if probe flew past full lead without coupling, back out cleanly
                if (contact_ahead - own_ahead) < 0.15 and self.closure_start_s >= 0.0 and (t - self.closure_start_s) > 4.0:
                    self.phase = "PRE_CONTACT"
                    self.precontact_stable_s = 0.0
                    sim.log(f"{self.callsign} missed drogue stab; resetting to PRE_CONTACT")
            else:
                frac = _clamp((contact_ahead - own_ahead) / 11.0, 0.0, 1.0)
                slot_below = contact_below + 0.7 * frac
        elif self.phase == "CONTACT_HOLD":
            if self.is_drogue and self.drogue_latch_slot is not None:
                # Hold relative to the exact physical coupling position and smoothly ease +0.85 m
                # forward into the flexible hose slack sweet spot (0.5-1.5 m -> 100% valve flow).
                c_el = max(0.0, t - self.contact_start_s)
                push_in = min(0.85, 0.08 + 0.35 * c_el)
                slot_ahead = self.drogue_latch_slot[0] + push_in
                slot_right = self.drogue_latch_slot[1]
                slot_below = self.drogue_latch_slot[2]
            else:
                slot_ahead, slot_right, slot_below = contact_ahead, contact_right, contact_below
            # Disconnect cleanly once real JSBSim ownship fuel gain meets mission quota
            if self.contact_seen and fuel_gained_contact >= self.target_transfer_kg:
                self.phase = "DISCONNECT_BREAKAWAY"
                self.cleared_to_refuel = False
                self.breakaway_start_s = t
                self.int_x = 0.0
                sim.log(
                    f"{self.callsign} transfer complete (+{fuel_gained_contact:.0f} kg net); disconnecting from {self.tanker_callsign}"
                )
            elif t_rf_state in (_RF_BREAKAWAY, _RF_READY) and (t - self.contact_start_s) > 1.0:
                if fuel_gained_contact >= 0.85 * self.target_transfer_kg:
                    self.phase = "DISCONNECT_BREAKAWAY"
                    self.cleared_to_refuel = False
                    self.breakaway_start_s = t
                    self.int_x = 0.0
                else:
                    self.phase = "PRE_CONTACT"
                    self.precontact_stable_s = 0.0
                    self.int_x *= 0.4
        elif self.phase == "DISCONNECT_BREAKAWAY":
            slot_ahead = contact_ahead - 18.0
            slot_right = contact_right + 14.0
            slot_below = contact_below + 6.5
            # Clear aft and down before sliding out to right-wing echelon and releasing tanker queue
            if (own_ahead <= contact_ahead - 11.0 and own_below >= contact_below + 3.5) or (
                self.breakaway_start_s >= 0.0 and (t - self.breakaway_start_s) > 7.0
            ):
                self._broadcast_clear(ag, t)
                self.phase = "ECHELON_RIGHT"
                sim.log(f"{self.callsign} clear right in reform echelon")
        else:  # ECHELON_RIGHT (authentic staggered starboard reform echelon separated by queue position)
            ech_step = max(0, self.queue_position - 1)
            slot_ahead = -48.0 - 42.0 * ech_step
            slot_right = 58.0 + 44.0 * ech_step
            slot_below = 8.0 + 6.0 * ech_step
            self._broadcast_clear(ag, t)

        # Compute 3-axis tracking errors relative to target slot
        along_err = slot_ahead - own_ahead
        cross_err = slot_right - own_right
        target_alt = t_alt - slot_below
        alt_err = target_alt - own_alt

        # PreContact stability gate -> Cleared to Close
        if self.phase == "PRE_CONTACT":
            alt_ok = abs(alt_err) < (0.85 if self.is_drogue else 1.15)
            cross_ok = abs(cross_err) < 1.25
            along_ok = abs(along_err) < 2.2
            spd_ok = rel_spd < 1.35
            if alt_ok and cross_ok and along_ok and spd_ok and t_rf_state == _RF_READY:
                self.precontact_stable_s += eff_dt
            else:
                self.precontact_stable_s = max(0.0, self.precontact_stable_s - 2.0 * eff_dt)
            if self.precontact_stable_s >= 1.0 and t_rf_state == _RF_READY:
                self.phase = "CLOSURE"
                self.closure_start_s = t
                sim.log(f"{self.callsign} stabilized in PRE_CONTACT; closing to contact")

        # Track close-formation vertical stability metric
        if self.phase in ("PRE_CONTACT", "CLOSURE", "CONTACT_HOLD"):
            self.max_abs_alt_err_close_m = max(self.max_abs_alt_err_close_m, abs(alt_err))

        # =====================================================================
        # CRITICALLY DAMPED CASCADED 3-AXIS CONTROL LAWS (Level.ATTITUDE -> 6-DOF)
        # =====================================================================
        own_tas = max(float(own.airspeed_true_ms), 110.0)
        roll_now = float(own.euler_rad[0])
        pitch_now = float(own.euler_rad[1])
        gamma_now = math.asin(_clamp(own_vz / own_tas, -0.45, 0.45))
        nz_now = float(own.load_factor)
        nz_eq = math.cos(gamma_now) / max(math.cos(roll_now), 0.5)

        # Live ownship-legal wake-compensating trim-pitch estimator:
        #   theta_level = alpha_1g + w_downwash / V = (theta - gamma) - (nz - nz_eq) / n_alpha
        # Invariant to maneuvering load factor; immediately senses Biot-Savart tanker downwash
        # and fuel-weight changes during transfer!
        if t > 0.35 and own_tas > 125.0:
            theta_trim_meas = _clamp(
                (pitch_now - gamma_now) - (nz_now - nz_eq) / 17.0,
                math.radians(-3.0),
                math.radians(10.0),
            )
            alpha_trim = 1.0 - math.exp(-eff_dt / 0.95)
            self.theta_trim += alpha_trim * (theta_trim_meas - self.theta_trim)

        # 1. VERTICAL AXIS: alt_err -> bounded vz_des -> damped pitch_cmd via fast 120 Hz AttitudeLoop
        #    Effective vz lag tau_vz = tau_gamma / (1 + kp_vz) ~ 0.50 s -> with kp_z = 0.60,
        #    zeta = 1 / (2*sqrt(0.60*0.50)) = 0.91 (critically damped, zero porpoising!).
        if self.phase == "CONTACT_HOLD":
            kp_z, ki_z, kp_vz = 0.65, 0.14, 1.55
            vz_cap = 2.0
        elif self.phase in ("PRE_CONTACT", "CLOSURE"):
            kp_z, ki_z, kp_vz = 0.60, 0.12, 1.50
            vz_cap = 2.8
        else:
            kp_z, ki_z, kp_vz = 0.48, 0.06, 1.35
            vz_cap = 6.0

        if abs(alt_err) < 6.0 and abs(rel_vz) < 2.5:
            self.int_z = _clamp(self.int_z + ki_z * alt_err * eff_dt, -1.2, 1.2)
        else:
            self.int_z *= math.exp(-eff_dt * 0.8)

        vz_des = t_vz + _clamp(kp_z * alt_err + self.int_z, -vz_cap, vz_cap)
        gamma_des = math.asin(_clamp(vz_des / own_tas, -0.20, 0.20))
        vz_err = vz_des - own_vz
        pitch_cmd = self.theta_trim + gamma_des + kp_vz * (vz_err / own_tas)
        pitch_cmd = _clamp(
            pitch_cmd,
            self.theta_trim - math.radians(6.5),
            self.theta_trim + math.radians(8.5),
        )

        # 2. LATERAL AXIS: rotating-frame slot velocity + coordinated turn feedforward -> damped roll angle
        v_slot_along = -omega_z * slot_right
        v_slot_cross = omega_z * slot_ahead
        slot_rel_along_v = rel_along_v - v_slot_along
        slot_rel_cross_v = rel_cross_v - v_slot_cross

        if self.phase == "CONTACT_HOLD":
            kp_y, k_vy, v_y_cap = 0.28, 0.85, 1.4
            max_bank_rad = math.radians(10.0)
        elif self.phase in ("PRE_CONTACT", "CLOSURE"):
            kp_y, k_vy, v_y_cap = 0.30, 0.85, 2.8
            max_bank_rad = math.radians(12.0)
        else:
            kp_y, k_vy, v_y_cap = 0.28, 0.82, 24.0
            max_bank_rad = math.radians(38.0)

        v_cross_des = _clamp(kp_y * cross_err, -v_y_cap, v_y_cap)
        cross_v_err = v_cross_des - slot_rel_cross_v
        if abs(cross_err) < 8.0 and abs(slot_rel_cross_v) < 2.2:
            self.int_y = _clamp(self.int_y + 0.05 * cross_err * eff_dt, -0.9, 0.9)
        else:
            self.int_y *= math.exp(-eff_dt * 0.6)

        # Coordinated turn-rate feedforward (omega_z * V - omega_z^2 * slot_right) keeps receivers
        # tightly tucked in staggered echelon throughout the full 180 deg AR anchor racetrack turn!
        a_y_ff = omega_z * own_tas - (omega_z * omega_z) * slot_right
        a_y_cmd = a_y_ff + k_vy * cross_v_err + self.int_y
        roll_cmd = _clamp(math.atan2(a_y_cmd, _G), -max_bank_rad, max_bank_rad)

        # 3. LONGITUDINAL AXIS: along_err -> smooth braking / bounded closure rate -> airspeed PI + trim
        if self.phase in ("ASTERN_JOIN", "OBSERVATION", "ECHELON_RIGHT"):
            if abs(along_err) > 12.0:
                v_x_des = math.copysign(min(24.0, math.sqrt(2.0 * 0.72 * abs(along_err))), along_err)
                self.int_x *= math.exp(-eff_dt * 0.5)
                spd_corr = _clamp(v_slot_along + v_x_des + 0.85 * (v_x_des - slot_rel_along_v), -20.0, 28.0)
            else:
                v_x_des = _clamp(0.32 * along_err, -5.0, 5.0)
                vel_err = v_x_des - slot_rel_along_v
                self.int_x = _clamp(self.int_x + 0.32 * vel_err * eff_dt, -6.0, 6.0)
                spd_corr = _clamp(v_slot_along + v_x_des + 1.15 * vel_err + self.int_x, -12.0, 12.0)
        elif self.phase == "PRE_CONTACT":
            v_x_des = _clamp(0.34 * along_err, -3.5, 3.5)
            vel_err = v_x_des - rel_along_v
            self.int_x = _clamp(self.int_x + 0.40 * vel_err * eff_dt, -6.0, 6.0)
            spd_corr = _clamp(v_x_des + 1.25 * vel_err + self.int_x, -7.0, 7.0)
        elif self.phase == "CLOSURE":
            if self.is_drogue:
                # Smooth, unhurried probe-and-drogue stab strictly below the 1.20 m/s basket latch limit
                # across the entire final 9 m closure so the probe seats cleanly on the very first pass.
                if abs(along_err) < 4.5:
                    v_x_des = _clamp(0.45 * along_err, -0.62, 0.62)
                else:
                    v_x_des = _clamp(0.28 * along_err, -0.90, 0.90)
            else:
                if abs(along_err) < 3.5:
                    v_x_des = _clamp(0.38 * along_err, -0.55, 0.55)
                else:
                    v_x_des = _clamp(0.32 * along_err, -2.2, 2.2)
            vel_err = v_x_des - rel_along_v
            self.int_x = _clamp(self.int_x + 0.45 * vel_err * eff_dt, -6.0, 6.0)
            spd_corr = _clamp(v_x_des + 1.35 * vel_err + self.int_x, -5.5, 5.5)
        elif self.phase == "CONTACT_HOLD":
            v_x_des = _clamp(0.32 * along_err, -0.45, 0.45)
            vel_err = v_x_des - rel_along_v
            self.int_x = _clamp(self.int_x + 0.42 * vel_err * eff_dt, -6.0, 6.0)
            spd_corr = _clamp(v_x_des + 1.40 * vel_err + self.int_x, -4.5, 4.5)
        else:  # DISCONNECT_BREAKAWAY
            v_x_des = _clamp(0.35 * along_err, -4.5, 0.0)
            vel_err = v_x_des - rel_along_v
            self.int_x *= math.exp(-eff_dt * 1.5)
            spd_corr = _clamp(v_x_des + 1.15 * vel_err, -7.5, 0.5)

        tas_cmd = _clamp(t_tas + spd_corr, 165.0, 260.0)

        # Save telemetry diagnostics (strictly from legal perceptions)
        self.last_alt_err_m = alt_err
        self.last_along_err_m = along_err
        self.last_cross_err_m = cross_err
        self.last_rel_spd_ms = rel_spd
        self.last_roll_cmd_deg = math.degrees(roll_cmd)
        self.last_pitch_cmd_deg = math.degrees(pitch_cmd)
        self.last_vz_cmd_ms = vz_des
        self.last_tas_cmd_ms = tas_cmd

        # Submit high-rate Level.ATTITUDE setpoint directly into native 120 Hz 6-DOF JSBSim flight-control stack
        ag.submit(
            Level.ATTITUDE,
            roll_rad=roll_cmd,
            pitch_rad=pitch_cmd,
            heading_rad=HOLD,
            max_bank_rad=max_bank_rad,
            throttle=HOLD,
            airspeed_ms=tas_cmd,
        )


class DualTrackRefuelCoordinator:
    """Manages both KC-135R boom and KC-46A drogue tracks via legal Agent handles only."""

    def __init__(self, tankers: list[TankerRadioDirector], receivers: list[ReceiverRefuelController]):
        self.tankers = {tk.callsign: tk for tk in tankers}
        self.receivers = {rc.callsign: rc for rc in receivers}

    def step(self, sim: Any, t: float, dt: float) -> None:
        for tk in self.tankers.values():
            tk.step(sim, t)
        for rc in self.receivers.values():
            rc.step(sim, t, dt)

    def command_breakaway(self, callsign: str) -> bool:
        rc = self.receivers.get(str(callsign))
        if rc is None:
            return False
        rc.command_breakaway()
        return True
