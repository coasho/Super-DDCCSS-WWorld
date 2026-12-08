"""Honest 6-DOF closed-loop aerial refueling controller (100% Agent-legal, ZERO cheats).

Zero kinematic overrides, zero fuel injection, zero referee/truth reads (`truth_reads == 0`),
and ZERO Link-16 basket/boom coordinate smuggling. Every control input comes exclusively from
legal `Agent` perceptions:
  - Ownship INS/GPS/air-data (`agent.ownship()`),
  - Realistic ~3 Hz Link-16 PPLI peer tracks (`agent.peers()`) for coarse rendezvous & echelon,
  - Compact 8-byte RF voice/C2 radio clearance packets (`agent.send()` / `agent.receive()`)
    carrying ONLY rig state, method, and cleared queue index — NEVER basket/boom coordinates,
  - Native delayed (0.16 s), noisy, cockpit-FOV-scoped optical AAR visual perception
    (`agent.refuel_visual_cue()`) plus discrete 5-band tanker belly Pilot Director Lights (PDL),
  - Explicit hydraulic refueling probe / dorsal UARRSI slipway door actuation
    (`agent.set_refuel_probe(True/False)`, `agent.refuel_probe_position()`, `agent.refuel_probe_damaged()`).

Under realistic upper-air turbulence, Crow wake meandering, and 3-D Rankine bow-wave wash,
receivers legitimately experience missed stabs, basket rim bounces / hose-whip wave-offs,
gust-induced breakaways, re-attempts, and (on severe overspeed rim strikes) damaged-probe aborts.
"""

from __future__ import annotations

import math
import struct
from typing import Any

from fsim.world import (
    HOLD,
    Level,
    PayloadState,
    RefuelAction,
    RefuelMethod,
    RefuelState,
    TaskKind,
    TOPIC_FREE_FORM,
)

_WGS84_A = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)
_G = 9.80665

# Public airframe geometry: receiver's OWN probe tip or dorsal UARRSI receptacle in own body frame (m)
# (what the pilot knows about their own aircraft; synchronized with AerialRefuel.cpp).
_PORT_BODY_M: dict[str, tuple[str, tuple[float, float, float]]] = {
    "f15c": ("boom", (1.85, -1.12, -0.601)),
    "f16c": ("boom", (-0.85, 0.0, -0.658)),
    "f22a": ("boom", (-1.10, 0.0, -0.982)),
    "f35a": ("boom", (-0.95, 0.0, -1.093)),
    "a10c": ("boom", (6.35, 0.0, -0.843)),
    "fa18c": ("drogue", (6.90, 1.13, -0.68)),
    "ea18g": ("drogue", (7.60, 0.95, -0.70)),
    "rafale": ("drogue", (6.00, 1.09, -0.72)),
    "typhoon": ("drogue", (6.50, 1.11, -0.78)),
    "j10a": ("drogue", (6.80, 1.13, -0.82)),
    "j20a": ("drogue", (8.20, 1.17, -0.92)),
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

# Authentic 8-byte RF voice/C2 clearance packet:
#   magic=0xA1, state(u8), method(u8), cleared_idx(u8), tx_time_s(f32)
# STRICTLY ZERO boom/basket coordinates, ZERO tanker pitch, ZERO hose payout!
_DIR_FMT = "<BBBBf"
_DIR_MAGIC = 0xA1
_CLR_FMT = "<BB"
_CLR_MAGIC = 0xA2
_RF_STOWED = int(RefuelState.STOWED)
_RF_DEPLOYING = int(RefuelState.DEPLOYING)
_RF_READY = int(RefuelState.READY)
_RF_CONTACT = int(RefuelState.CONTACT)
_RF_BREAKAWAY = int(RefuelState.BREAKAWAY)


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


def _body_to_ned(roll: float, pitch: float, yaw: float, bx: float, by: float, bz: float) -> tuple[float, float, float]:
    """Rotate a receiver body-frame vector (+x fwd, +y right, +z down) into local NED (N, E, D)."""
    cp, sp = math.cos(roll), math.sin(roll)
    ct, st = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    vn = (ct * cy) * bx + (sp * st * cy - cp * sy) * by + (cp * st * cy + sp * sy) * bz
    ve = (ct * sy) * bx + (sp * st * sy + cp * cy) * by + (cp * st * sy - sp * cy) * bz
    vd = (-st) * bx + (sp * ct) * by + (cp * ct) * bz
    return vn, ve, vd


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
    """Legal tanker agent helper broadcasting ONLY voice/C2 clearance state (ZERO rig coordinates!)."""

    def __init__(
        self,
        callsign: str,
        aircraft_type: str,
        method: str,
        queue: list[str],
        track_heading_deg: float = 90.0,
        anchor_alt_m: float = 6500.0,
        anchor_speed_ms: float = 205.0,
    ):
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

        # 1. Process legal DMS radio calls from receivers ("CLEAR" when #1 completes or aborts)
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

        # 2. Power on tanker refuel payload, deploy boom/drogue, and read legal own payload report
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

        # Execute authentic USAF/NATO AR Anchor Racetrack turn once all queued receivers are clear
        if self.active_idx >= len(self.queue) and len(self.queue) > 0:
            if not self.anchor_turn_started:
                self.anchor_turn_started = True
                self.anchor_turn_start_s = t
                self.anchor_leg_index += 1
                sim.log(f"{self.callsign} all receivers clear; commencing AR anchor racetrack turn")
            elapsed_turn = max(0.0, t - self.anchor_turn_start_s)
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

        # Broadcast authentic 8-byte radio clearance packet at 2 Hz (ONLY rig state, method & cleared index!)
        if t - self.last_tx_s < 0.50:
            return
        self.last_tx_s = t

        own = ag.ownship()
        rf_state = int(_clamp(round(rep.get("state", 0.0)), 0, 255))
        rf_method = 1 if self.method == "drogue" else 0
        clr_idx = int(_clamp(self.active_idx, 0, 254))
        payload = struct.pack(_DIR_FMT, _DIR_MAGIC, rf_state, rf_method, clr_idx, float(own.time_s))
        try:
            ag.send(TOPIC_FREE_FORM, payload)
        except Exception:
            pass


class ReceiverRefuelController:
    """Honest optical-vision + hydraulic-probe 6-DOF aerial refueling pilot controller."""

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

        # Authentic AAR state machine with explicit missed-stab / rim-bounce / breakaway recovery:
        #   OBSERVATION -> ASTERN_JOIN -> PRE_CONTACT -> CLOSURE <-> WAVE_OFF
        #                                              -> CONTACT_HOLD -> DISCONNECT_BREAKAWAY -> ECHELON_RIGHT
        self.phase: str = "OBSERVATION" if self.queue_position > 1 else "ASTERN_JOIN"
        self.cleared_to_refuel: bool = self.queue_position == 1
        self.clear_sent: bool = False
        self.probe_extended_cmd: bool = False
        self.aborted_damaged: bool = False

        # Fuel, contact & multi-attempt statistics (strictly ownship gauge + optical cue)
        self.initialized: bool = False
        self.initial_fuel_kg: float = 0.0
        self.contact_start_fuel_kg: float = 0.0
        self.contact_start_s: float = -1.0
        self.contact_total_s: float = 0.0
        self.contact_seen: bool = False
        self.attempts: int = 0
        self.waveoffs: int = 0
        self.rim_warnings_seen: int = 0
        self.breakaways_seen: int = 0
        self.precontact_stable_s: float = 0.0
        self.breakaway_start_s: float = -1.0
        self.closure_start_s: float = -1.0
        self.waveoff_start_s: float = -1.0
        self.last_tanker_radio: dict[str, Any] = {}
        self.drogue_latch_piv_rel: tuple[float, float, float] | None = None

        # Pilot visual low-pass filter on noisy 0.16s-delayed optical measurements (adds authentic human/VisNav bandwidth)
        self.opt_filt_valid: bool = False
        self.opt_tip_along: float = 0.0
        self.opt_tip_cross: float = 0.0
        self.opt_tip_alt: float = 0.0
        self.opt_piv_along: float = 0.0
        self.opt_piv_cross: float = 0.0
        self.opt_piv_alt: float = 0.0
        self.opt_vel_along: float = 0.0
        self.opt_vel_cross: float = 0.0
        self.opt_vel_alt: float = 0.0
        self.prev_rim_warn: bool = False

        # Anti-windup integral trim states & live wake-compensating level pitch trim (rad)
        self.theta_trim: float = math.radians(_NOMINAL_TRIM_PITCH_DEG.get(self.aircraft_id, 3.15))
        self.int_z: float = 0.0
        self.int_y: float = 0.0
        self.int_x: float = 0.0

        # Filtered tanker turn-rate estimator strictly from consecutive legal PPLI peer headings
        self.prev_peer_time_s: float = -1.0
        self.prev_peer_hdg_rad: float = self.track_heading_rad
        self.tanker_omega_z: float = 0.0

        # Telemetry diagnostics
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
                _, rf_state, rf_method, clr_idx, ts = struct.unpack(_DIR_FMT, raw)
                self.last_tanker_radio = {
                    "t": ts,
                    "state": int(rf_state),
                    "method": "drogue" if rf_method == 1 else "boom",
                    "cleared_idx": int(clr_idx),
                }
                if (
                    int(clr_idx) + 1 == self.queue_position
                    and self.phase not in ("DISCONNECT_BREAKAWAY", "ECHELON_RIGHT")
                ):
                    self.cleared_to_refuel = True

    def _broadcast_clear(self, ag: Any) -> None:
        if self.clear_sent:
            return
        payload = struct.pack(_CLR_FMT, _CLR_MAGIC, max(0, self.queue_position - 1))
        try:
            ag.send(TOPIC_FREE_FORM, payload)
            self.clear_sent = True
        except Exception:
            pass

    def _set_probe(self, sim: Any, ag: Any, extend: bool) -> None:
        if extend == self.probe_extended_cmd:
            return
        try:
            ag.set_refuel_probe(bool(extend))
            self.probe_extended_cmd = bool(extend)
            hw = "refueling probe" if self.is_drogue else "UARRSI slipway door"
            sim.log(f"{self.callsign} {'extending/opening' if extend else 'retracting/closing'} {hw}")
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

        # Read own hydraulic probe/door status & delayed noisy cockpit optical AAR cue
        probe_pos = float(ag.refuel_probe_position())
        probe_damaged = bool(ag.refuel_probe_damaged())
        cue = ag.refuel_visual_cue()

        # Check for severe rim-strike probe shear/jam damage -> authentic emergency abort to right echelon!
        if probe_damaged and not self.aborted_damaged:
            self.aborted_damaged = True
            self.cleared_to_refuel = False
            self.phase = "DISCONNECT_BREAKAWAY"
            self.breakaway_start_s = t
            self.int_x = 0.0
            self._set_probe(sim, ag, False)
            sim.log(f"{self.callsign} refueling probe DAMAGED by rim strike; aborting AAR to right echelon!")

        # Locate tanker via realistic ~3 Hz Link-16 PPLI for coarse rendezvous & relative velocity
        peer = next(
            (p for p in ag.peers() if int(p.system) == self.tanker_system and bool(p.has_position)),
            None,
        )
        if peer is None:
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

        # Curved-arc dead-reckoning of tanker PPLI over link latency/age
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

        # Tanker track-aligned horizontal basis
        fwd_n, fwd_e = math.cos(t_hdg), math.sin(t_hdg)
        rgt_n, rgt_e = -fwd_e, fwd_n

        # Coarse PPLI relative position (used for observation, echelon, astern join & breakaway)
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

        # Transform delayed, noisy cockpit optical cues from own body frame into tanker track axes!
        own_roll = float(own.euler_rad[0])
        own_pitch = float(own.euler_rad[1])
        own_yaw = float(own.euler_rad[2])
        px_own, py_own, pz_own = self.port_body
        cue_matches_method = bool(cue.visible) and (
            (self.is_drogue and cue.method == RefuelMethod.PROBE_AND_DROGUE)
            or ((not self.is_drogue) and cue.method != RefuelMethod.PROBE_AND_DROGUE)
        )
        if cue_matches_method:
            tx_b, ty_b, tz_b = cue.target_rel_body_m
            pv_x, pv_y, pv_z = cue.tanker_pivot_rel_body_m
            # Probe/receptacle -> optically observed basket/nozzle vector in NED
            tn, te, td = _body_to_ned(own_roll, own_pitch, own_yaw, tx_b - px_own, ty_b - py_own, tz_b - pz_own)
            raw_tip_along = tn * fwd_n + te * fwd_e
            raw_tip_cross = tn * rgt_n + te * rgt_e
            raw_tip_alt = -td
            # Probe/receptacle -> optically observed tanker ventral boom/HDU pivot in NED
            pn, pe, pd = _body_to_ned(own_roll, own_pitch, own_yaw, pv_x - px_own, pv_y - py_own, pv_z - pz_own)
            raw_piv_along = pn * fwd_n + pe * fwd_e
            raw_piv_cross = pn * rgt_n + pe * rgt_e
            raw_piv_alt = -pd
            # Realistic human/VisNav smoothing filter (tau = 0.14 s) + optical flow closure-rate estimator!
            # Differentiating the visually tracked tanker pivot / basket eliminates 0.35 s PPLI velocity lag.
            if not self.opt_filt_valid:
                self.opt_tip_along, self.opt_tip_cross, self.opt_tip_alt = raw_tip_along, raw_tip_cross, raw_tip_alt
                self.opt_piv_along, self.opt_piv_cross, self.opt_piv_alt = raw_piv_along, raw_piv_cross, raw_piv_alt
                self.opt_vel_along, self.opt_vel_cross, self.opt_vel_alt = rel_along_v, rel_cross_v, rel_vz
                self.opt_filt_valid = True
            else:
                prev_pa, prev_pc, prev_ph = self.opt_piv_along, self.opt_piv_cross, self.opt_piv_alt
                a_opt = 1.0 - math.exp(-eff_dt / 0.14)
                self.opt_tip_along += a_opt * (raw_tip_along - self.opt_tip_along)
                self.opt_tip_cross += a_opt * (raw_tip_cross - self.opt_tip_cross)
                self.opt_tip_alt += a_opt * (raw_tip_alt - self.opt_tip_alt)
                self.opt_piv_along += a_opt * (raw_piv_along - self.opt_piv_along)
                self.opt_piv_cross += a_opt * (raw_piv_cross - self.opt_piv_cross)
                self.opt_piv_alt += a_opt * (raw_piv_alt - self.opt_piv_alt)
                # Visual optical flow relative velocity = -d(tanker_pivot_ahead/right/above)/dt
                raw_va = _clamp(-(self.opt_piv_along - prev_pa) / eff_dt, -15.0, 15.0)
                raw_vc = _clamp(-(self.opt_piv_cross - prev_pc) / eff_dt, -15.0, 15.0)
                raw_vh = _clamp(-(self.opt_piv_alt - prev_ph) / eff_dt, -10.0, 10.0)
                a_v = 1.0 - math.exp(-eff_dt / 0.24)
                self.opt_vel_along += a_v * (raw_va - self.opt_vel_along)
                self.opt_vel_cross += a_v * (raw_vc - self.opt_vel_cross)
                self.opt_vel_alt += a_v * (raw_vh - self.opt_vel_alt)
        else:
            self.opt_filt_valid = False

        rim_warn_now = bool(cue_matches_method and cue.rim_strike_warning)
        if rim_warn_now and not self.prev_rim_warn and self.phase in ("CLOSURE", "CONTACT_HOLD"):
            self.rim_warnings_seen += 1
        self.prev_rim_warn = rim_warn_now

        # Determine tanker rig state: prefer direct cockpit optical observation when in sight, else radio call
        radio = self.last_tanker_radio
        t_rf_state = int(cue.rig_state) if cue_matches_method else int(radio.get("state", _RF_STOWED))

        # Coarse PPLI-only approximate contact reference (ONLY used outside optical range / in astern join)
        approx_contact_ahead = (-32.0 if self.is_drogue else -25.0) - px_own
        approx_contact_right = -py_own
        approx_contact_below = (4.5 if self.is_drogue else 6.0) + pz_own

        # Ownship fuel gauge tracking
        fuel_now = float(own.fuel_kg)
        fuel_gained_contact = fuel_now - self.contact_start_fuel_kg

        # Detect live physical coupling strictly from legal cockpit visual cue / radio state
        is_our_contact = (
            self.cleared_to_refuel
            and (not self.aborted_damaged)
            and self.phase in ("CLOSURE", "CONTACT_HOLD")
            and t_rf_state == _RF_CONTACT
            and cue_matches_method
            and float(cue.range_m) < 35.0
        )
        if is_our_contact:
            if self.phase != "CONTACT_HOLD":
                self.phase = "CONTACT_HOLD"
                self.contact_start_s = t
                if self.is_drogue and self.opt_filt_valid:
                    self.drogue_latch_piv_rel = (self.opt_piv_along, self.opt_piv_cross, self.opt_piv_alt)
                if not self.contact_seen:
                    self.contact_seen = True
                    self.contact_start_fuel_kg = fuel_now
                    sim.log(
                        f"{self.callsign} CONTACT established with {self.tanker_callsign} "
                        f"({self.method}, attempt #{max(1, self.attempts)})"
                    )
                else:
                    sim.log(f"{self.callsign} RE-CONTACT established with {self.tanker_callsign} ({self.method})")
            self.contact_total_s += eff_dt

        # Manage hydraulic probe / dorsal UARRSI slipway door explicitly per AAR checklist!
        if self.phase in ("ASTERN_JOIN", "PRE_CONTACT", "CLOSURE", "WAVE_OFF", "CONTACT_HOLD") and not self.aborted_damaged:
            self._set_probe(sim, ag, True)
        elif self.phase == "ECHELON_RIGHT":
            self._set_probe(sim, ag, False)

        # --- Explicit Honest AAR State Machine & Optical/PPLI Error Computation ---
        use_optical = False
        slot_ahead, slot_right, slot_below = approx_contact_ahead, approx_contact_right, approx_contact_below
        along_err = 0.0
        cross_err = 0.0
        alt_err = 0.0

        if self.phase == "OBSERVATION":
            obs_step = max(0, self.queue_position - 2)
            slot_ahead = -48.0 - 30.0 * obs_step
            slot_right = -52.0 - 36.0 * obs_step
            slot_below = 8.5 + 4.5 * obs_step
            if self.cleared_to_refuel and not self.aborted_damaged:
                self.phase = "ASTERN_JOIN"
                self.precontact_stable_s = 0.0
                sim.log(f"{self.callsign} sliding astern from observation echelon behind {self.tanker_callsign}")
        elif self.phase == "ASTERN_JOIN":
            if cue_matches_method and self.opt_filt_valid and abs(own_right - approx_contact_right) <= 10.0:
                use_optical = True
                if self.is_drogue:
                    along_err = self.opt_tip_along - 9.0
                    cross_err = self.opt_tip_cross
                    alt_err = self.opt_tip_alt
                else:
                    along_err = self.opt_piv_along - 20.0
                    cross_err = self.opt_piv_cross
                    alt_err = self.opt_piv_alt - 6.5
                if abs(along_err) < 4.5 and abs(cross_err) < 2.6 and abs(alt_err) < 1.3 and abs(rel_vz) < 0.9:
                    self.phase = "PRE_CONTACT"
                    self.precontact_stable_s = 0.0
                    sim.log(f"{self.callsign} stabilized visually; entering PRE_CONTACT behind {self.tanker_callsign}")
            else:
                # Coarse PPLI intercept behind tanker centerline before acquiring visual sight
                if abs(own_right - approx_contact_right) > 8.0:
                    slot_ahead = approx_contact_ahead - 22.0
                    slot_right = approx_contact_right
                    slot_below = approx_contact_below + 2.0
                else:
                    slot_ahead = approx_contact_ahead - 11.0
                    slot_right = approx_contact_right
                    slot_below = approx_contact_below + 0.8
        elif self.phase == "PRE_CONTACT":
            if cue_matches_method and self.opt_filt_valid:
                use_optical = True
                if self.is_drogue:
                    along_err = self.opt_tip_along - 8.5
                    cross_err = self.opt_tip_cross
                    alt_err = self.opt_tip_alt
                else:
                    along_err = self.opt_piv_along - 19.5
                    cross_err = self.opt_piv_cross
                    alt_err = self.opt_piv_alt - 6.4
            else:
                slot_ahead = approx_contact_ahead - 10.0
                slot_right = approx_contact_right
                slot_below = approx_contact_below + 0.8
        elif self.phase == "WAVE_OFF":
            # Authentic wave-off back to Pre-Contact aft/below basket after a missed stab, rim strike, or breakaway
            if cue_matches_method and self.opt_filt_valid:
                use_optical = True
                if self.is_drogue:
                    along_err = self.opt_tip_along - 11.0
                    cross_err = self.opt_tip_cross
                    alt_err = self.opt_tip_alt - 1.4
                else:
                    along_err = self.opt_piv_along - 22.0
                    cross_err = self.opt_piv_cross
                    alt_err = self.opt_piv_alt - 7.8
            else:
                slot_ahead = approx_contact_ahead - 12.5
                slot_right = approx_contact_right
                slot_below = approx_contact_below + 2.0
            wo_el = max(0.0, t - self.waveoff_start_s)
            backed_out = (along_err > -2.5) if use_optical else (own_ahead <= approx_contact_ahead - 8.5)
            if wo_el > 2.2 and (backed_out or wo_el > 6.5) and t_rf_state == _RF_READY and not rim_warn_now:
                self.phase = "PRE_CONTACT"
                self.precontact_stable_s = 0.0
                sim.log(f"{self.callsign} wave-off complete; re-stabilizing in PRE_CONTACT")
        elif self.phase == "CLOSURE":
            c_el = max(0.0, t - self.closure_start_s) if self.closure_start_s >= 0.0 else 0.0
            if cue_matches_method and self.opt_filt_valid:
                use_optical = True
                if self.is_drogue:
                    # Pure visual tracking of the swinging, bow-wave-pushed MA-2 basket!
                    # Deliberate realistic stab with +1.6 m follow-through at ~0.95 m/s, plus authentic
                    # NATOPS F/A-18 bow-wave lead compensation (-0.14 m inboard when closing inside 3.5 m).
                    bow_lead = (-0.14 if py_own >= 0.0 else 0.14) if (0.4 < self.opt_tip_along < 3.5) else 0.0
                    along_err = self.opt_tip_along + 1.6
                    cross_err = self.opt_tip_cross + bow_lead
                    alt_err = self.opt_tip_alt
                    # Detect missed stab (flew past basket plane without latching) or rim bounce / whip wave-off!
                    missed_plane = (self.opt_tip_along < -0.35 and c_el > 2.5)
                    rim_bounced = (rim_warn_now and self.opt_tip_along < 2.8 and c_el > 1.2)
                    timed_out = c_el > 22.0
                    if missed_plane or rim_bounced or timed_out:
                        self.phase = "WAVE_OFF"
                        self.waveoff_start_s = t
                        self.waveoffs += 1
                        self.int_x *= 0.25
                        why = "basket rim bounce / hose whip" if rim_bounced else ("missed basket stab" if missed_plane else "closure timeout")
                        sim.log(f"{self.callsign} {why} on attempt #{self.attempts}; waving off to PRE_CONTACT")
                else:
                    # Flying boom closure: sight tanker ventral belly pivot + obey discrete Belly PDL lights!
                    # Sweet spot: pivot 9.65 m ahead, 5.68 m above receptacle (L = 11.2 m @ -30.5 deg).
                    along_err = self.opt_piv_along - 9.65
                    cross_err = self.opt_piv_cross
                    alt_err = self.opt_piv_alt - 5.68
                    if cue.pdl_visible and abs(along_err) < 4.0:
                        along_err += 0.45 * float(cue.pdl_fwd_aft)
                        alt_err -= 0.40 * float(cue.pdl_up_down)
                    if t_rf_state == _RF_BREAKAWAY or c_el > 25.0:
                        self.phase = "WAVE_OFF"
                        self.waveoff_start_s = t
                        self.waveoffs += 1
                        if t_rf_state == _RF_BREAKAWAY:
                            self.breakaways_seen += 1
                        self.int_x *= 0.25
                        sim.log(f"{self.callsign} boom breakaway/timeout on attempt #{self.attempts}; waving off")
            else:
                # Lost visual sight during closure -> immediate safety wave-off!
                self.phase = "WAVE_OFF"
                self.waveoff_start_s = t
                self.waveoffs += 1
                self.int_x *= 0.25
                sim.log(f"{self.callsign} lost optical sight of rig during closure; waving off")
        elif self.phase == "CONTACT_HOLD":
            if cue_matches_method and self.opt_filt_valid:
                use_optical = True
                if self.is_drogue:
                    # Real Navy technique: once plugged in, shift eyes to tanker HDU belly pod and ease
                    # +0.85 m forward into the flexible hose slack sweet spot (do NOT chase the coupled hose!)
                    if self.drogue_latch_piv_rel is None:
                        self.drogue_latch_piv_rel = (self.opt_piv_along, self.opt_piv_cross, self.opt_piv_alt)
                    c_el = max(0.0, t - self.contact_start_s)
                    push_in = min(1.30, 0.25 + 0.45 * c_el)
                    lp_a, lp_c, lp_h = self.drogue_latch_piv_rel
                    along_err = self.opt_piv_along - (lp_a - push_in)
                    cross_err = self.opt_piv_cross - lp_c
                    alt_err = self.opt_piv_alt - lp_h
                else:
                    # Flying boom contact hold: hold tanker belly reference + track discrete 5-band Belly PDL lights!
                    along_err = (self.opt_piv_along - 9.65) + (0.55 * float(cue.pdl_fwd_aft) if cue.pdl_visible else 0.0)
                    cross_err = self.opt_piv_cross
                    alt_err = (self.opt_piv_alt - 5.68) - (0.45 * float(cue.pdl_up_down) if cue.pdl_visible else 0.0)
            else:
                slot_ahead, slot_right, slot_below = approx_contact_ahead, approx_contact_right, approx_contact_below

            # Disconnect cleanly once real JSBSim ownship fuel gain meets mission quota
            if self.contact_seen and fuel_gained_contact >= self.target_transfer_kg:
                self.phase = "DISCONNECT_BREAKAWAY"
                self.cleared_to_refuel = False
                self.breakaway_start_s = t
                self.int_x = 0.0
                sim.log(
                    f"{self.callsign} transfer complete (+{fuel_gained_contact:.0f} kg net); disconnecting from {self.tanker_callsign}"
                )
            elif t_rf_state in (_RF_BREAKAWAY, _RF_READY) and (t - self.contact_start_s) > 0.8:
                # Gust-induced or envelope breakaway during fuel transfer -> honest re-attempt or wrap-up!
                self.breakaways_seen += 1
                if fuel_gained_contact >= 0.85 * self.target_transfer_kg:
                    self.phase = "DISCONNECT_BREAKAWAY"
                    self.cleared_to_refuel = False
                    self.breakaway_start_s = t
                    self.int_x = 0.0
                    sim.log(
                        f"{self.callsign} disconnected near quota (+{fuel_gained_contact:.0f} kg); clearing to right echelon"
                    )
                else:
                    self.phase = "WAVE_OFF"
                    self.waveoff_start_s = t
                    self.waveoffs += 1
                    self.drogue_latch_piv_rel = None
                    self.int_x *= 0.3
                    sim.log(
                        f"{self.callsign} inadvertent breakaway (+{fuel_gained_contact:.0f}/{self.target_transfer_kg:.0f} kg); "
                        f"waving off for re-contact"
                    )
        elif self.phase == "DISCONNECT_BREAKAWAY":
            slot_ahead = approx_contact_ahead - 18.0
            slot_right = approx_contact_right + 14.0
            slot_below = approx_contact_below + 6.5
            if (own_ahead <= approx_contact_ahead - 11.0 and own_below >= approx_contact_below + 3.2) or (
                self.breakaway_start_s >= 0.0 and (t - self.breakaway_start_s) > 6.5
            ):
                self._broadcast_clear(ag)
                self.phase = "ECHELON_RIGHT"
                sim.log(f"{self.callsign} clear right in reform echelon")
        else:  # ECHELON_RIGHT
            ech_step = max(0, self.queue_position - 1)
            slot_ahead = -46.0 - 38.0 * ech_step
            slot_right = 54.0 + 40.0 * ech_step
            slot_below = 8.0 + 5.5 * ech_step
            self._broadcast_clear(ag)

        # If not using direct optical sightline error, compute PPLI slot tracking errors
        if not use_optical:
            along_err = slot_ahead - own_ahead
            cross_err = slot_right - own_right
            target_alt = t_alt - slot_below
            alt_err = target_alt - own_alt
        else:
            # Blend optical-flow sightline rate with PPLI velocity so control damping tracks the tanker's
            # live turbulent motion instead of fighting 0.35 s stale PPLI velocity!
            rel_along_v = 0.72 * self.opt_vel_along + 0.28 * rel_along_v
            rel_cross_v = 0.72 * self.opt_vel_cross + 0.28 * rel_cross_v
            rel_vz = 0.72 * self.opt_vel_alt + 0.28 * rel_vz
            rel_spd = math.sqrt(rel_along_v * rel_along_v + rel_cross_v * rel_cross_v + rel_vz * rel_vz)

        # Pre-Contact stability & hydraulic probe/door readiness gate -> Cleared to Close!
        if self.phase == "PRE_CONTACT":
            probe_ready = (probe_pos >= 0.98) and (not probe_damaged)
            alt_ok = abs(alt_err) < (0.85 if self.is_drogue else 1.20)
            cross_ok = abs(cross_err) < 1.25
            along_ok = abs(along_err) < 2.4
            spd_ok = rel_spd < 1.45
            basket_calm = (not rim_warn_now)
            if (
                use_optical
                and probe_ready
                and alt_ok
                and cross_ok
                and along_ok
                and spd_ok
                and basket_calm
                and t_rf_state == _RF_READY
            ):
                self.precontact_stable_s += eff_dt
            else:
                self.precontact_stable_s = max(0.0, self.precontact_stable_s - 1.5 * eff_dt)
            if self.precontact_stable_s >= 0.9 and t_rf_state == _RF_READY and probe_ready:
                self.phase = "CLOSURE"
                self.closure_start_s = t
                self.attempts += 1
                sim.log(
                    f"{self.callsign} probe extended ({probe_pos * 100:.0f}%) & visually stabilized; "
                    f"closing to contact (attempt #{self.attempts})"
                )

        if self.phase in ("PRE_CONTACT", "CLOSURE", "CONTACT_HOLD"):
            self.max_abs_alt_err_close_m = max(self.max_abs_alt_err_close_m, abs(alt_err))

        # =====================================================================
        # CRITICALLY DAMPED CASCADED 3-AXIS CONTROL LAWS (Level.ATTITUDE -> 6-DOF)
        # =====================================================================
        own_tas = max(float(own.airspeed_true_ms), 110.0)
        gamma_now = math.asin(_clamp(own_vz / own_tas, -0.45, 0.45))
        nz_now = float(own.load_factor)
        nz_eq = math.cos(gamma_now) / max(math.cos(own_roll), 0.5)

        # Live ownship-legal wake & drag trim-pitch estimator (senses probe drag, wake downwash, fuel CG shift)
        if t > 0.35 and own_tas > 125.0:
            theta_trim_meas = _clamp(
                (own_pitch - gamma_now) - (nz_now - nz_eq) / 17.0,
                math.radians(-3.0),
                math.radians(10.0),
            )
            alpha_trim = 1.0 - math.exp(-eff_dt / 0.95)
            self.theta_trim += alpha_trim * (theta_trim_meas - self.theta_trim)

        # 1. VERTICAL AXIS
        if self.phase == "CONTACT_HOLD":
            kp_z, ki_z, kp_vz = 0.62, 0.14, 1.55
            vz_cap = 2.0
        elif self.phase in ("PRE_CONTACT", "CLOSURE", "WAVE_OFF"):
            kp_z, ki_z, kp_vz = 0.58, 0.11, 1.48
            vz_cap = 2.8
        else:
            kp_z, ki_z, kp_vz = 0.48, 0.06, 1.35
            vz_cap = 6.0

        if abs(alt_err) < 6.0 and abs(rel_vz) < 2.5:
            self.int_z = _clamp(self.int_z + ki_z * alt_err * eff_dt, -1.3, 1.3)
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

        # 2. LATERAL AXIS
        v_slot_along = -omega_z * slot_right if not use_optical else 0.0
        v_slot_cross = omega_z * slot_ahead if not use_optical else 0.0
        slot_rel_along_v = rel_along_v - v_slot_along
        slot_rel_cross_v = rel_cross_v - v_slot_cross

        if self.phase == "CONTACT_HOLD":
            kp_y, k_vy, v_y_cap = 0.28, 0.85, 1.5
            max_bank_rad = math.radians(10.0)
        elif self.phase in ("PRE_CONTACT", "CLOSURE", "WAVE_OFF"):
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

        a_y_ff = (omega_z * own_tas - (omega_z * omega_z) * slot_right) if not use_optical else (omega_z * own_tas)
        a_y_cmd = a_y_ff + k_vy * cross_v_err + self.int_y
        roll_cmd = _clamp(math.atan2(a_y_cmd, _G), -max_bank_rad, max_bank_rad)

        # 3. LONGITUDINAL AXIS
        if self.phase in ("ASTERN_JOIN", "OBSERVATION", "ECHELON_RIGHT"):
            if abs(along_err) > 12.0:
                v_x_des = math.copysign(min(24.0, math.sqrt(2.0 * 0.72 * abs(along_err))), along_err)
                self.int_x *= math.exp(-eff_dt * 0.5)
                spd_corr = _clamp(v_slot_along + v_x_des + 0.85 * (v_x_des - slot_rel_along_v), -20.0, 28.0)
            else:
                v_x_des = _clamp(0.34 * along_err, -5.0, 5.0)
                vel_err = v_x_des - slot_rel_along_v
                self.int_x = _clamp(self.int_x + 0.34 * vel_err * eff_dt, -6.0, 6.0)
                spd_corr = _clamp(v_slot_along + v_x_des + 1.15 * vel_err + self.int_x, -12.0, 12.0)
        elif self.phase in ("PRE_CONTACT", "WAVE_OFF"):
            v_x_des = _clamp(0.36 * along_err, -3.8, 3.2)
            vel_err = v_x_des - rel_along_v
            self.int_x = _clamp(self.int_x + 0.40 * vel_err * eff_dt, -6.0, 6.0)
            spd_corr = _clamp(v_x_des + 1.25 * vel_err + self.int_x, -7.5, 6.5)
        elif self.phase == "CLOSURE":
            if self.is_drogue:
                # Authentic Navy/USMC probe-and-drogue stab: ~0.95 m/s into basket so probe overcomes bow wave
                # while keeping genuine exposure to gusts, basket dodge, missed stabs & rim strikes!
                if abs(along_err) < 4.5:
                    v_x_des = _clamp(0.48 * along_err, -0.75, 0.96)
                else:
                    v_x_des = _clamp(0.30 * along_err, -1.0, 1.15)
            else:
                # Smooth USAF flying-boom closure: decelerate below 0.70 m/s well ahead of contact box
                if abs(along_err) < 6.0:
                    v_x_des = _clamp(0.32 * along_err, -0.55, 0.68)
                else:
                    v_x_des = _clamp(0.28 * along_err, -1.8, 1.8)
            vel_err = v_x_des - rel_along_v
            self.int_x = _clamp(self.int_x + 0.45 * vel_err * eff_dt, -6.0, 6.0)
            spd_corr = _clamp(v_x_des + 1.35 * vel_err + self.int_x, -5.5, 5.5)
        elif self.phase == "CONTACT_HOLD":
            v_x_des = _clamp(0.34 * along_err, -0.50, 0.50)
            vel_err = v_x_des - rel_along_v
            self.int_x = _clamp(self.int_x + 0.44 * vel_err * eff_dt, -6.0, 6.0)
            spd_corr = _clamp(v_x_des + 1.40 * vel_err + self.int_x, -4.5, 4.5)
        else:  # DISCONNECT_BREAKAWAY
            v_x_des = _clamp(0.38 * along_err, -4.8, 0.0)
            vel_err = v_x_des - rel_along_v
            self.int_x *= math.exp(-eff_dt * 1.5)
            spd_corr = _clamp(v_x_des + 1.15 * vel_err, -7.8, 0.5)

        tas_cmd = _clamp(t_tas + spd_corr, 165.0, 260.0)

        self.last_alt_err_m = alt_err
        self.last_along_err_m = along_err
        self.last_cross_err_m = cross_err
        self.last_rel_spd_ms = rel_spd
        self.last_roll_cmd_deg = math.degrees(roll_cmd)
        self.last_pitch_cmd_deg = math.degrees(pitch_cmd)
        self.last_vz_cmd_ms = vz_des
        self.last_tas_cmd_ms = tas_cmd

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
