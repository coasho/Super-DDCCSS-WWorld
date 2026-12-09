"""Authentic modern BVR fighter tactics (Lead/Wingman sort, high-Mach loft, F-pole crank, MAR notch & recommit).

100% Agent-legal: operates exclusively on ownship INS/airdata, own AESA TWS tracks, Link-16 peer PPLI
& link tracks, and passive RWR/ESM warnings (`truth == 0`). Zero referee/truth peeks.
"""

from __future__ import annotations

import math
from typing import Any

from fsim.fusion import FusionSourceKindV1
from fsim.weapon_link import WeaponLinksV1
from fsim.world import AltitudeReference, AmtiMode, AmtiTask, EmitterMode, Level, PayloadState, SpeedReference

_EARTH_R = 6371000.0


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _wrap_pi(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _wrap_2pi(rad: float) -> float:
    return rad % (2.0 * math.pi)


def _ne_offset_m(lat1: float, lon1: float, lat2: float, lon2: float) -> tuple[float, float]:
    dn = (lat2 - lat1) * _EARTH_R
    de = (lon2 - lon1) * _EARTH_R * max(math.cos(0.5 * (lat1 + lat2)), 1e-6)
    return dn, de


class BvrFighterController:
    """Single-ship BVR tactical controller implementing real-world Shooter/Cover doctrine."""

    def __init__(
        self,
        *,
        callsign: str,
        side: str,
        element_role: str = "lead",  # "lead" (northern/nearest sort) or "wingman" (southern/second sort)
        patrol_heading_deg: float = 90.0,
        patrol_altitude_m: float = 12200.0,
        patrol_speed_ms: float = 365.0,
        weapon_store: str = "aim-120d",
        wvr_weapon_store: str = "aim-9x",
        r_pi_m: float = 56000.0,
        r_tr_m: float = 36000.0,
        mar_m: float = 25000.0,
        crank_deg: float = 48.0,
        max_shots: int = 4,
        shot_interval_s: float = 14.0,
    ) -> None:
        self.callsign = str(callsign)
        self.side = str(side)
        self.element_role = str(element_role)
        self.patrol_heading_rad = math.radians(float(patrol_heading_deg))
        self.patrol_altitude_m = float(patrol_altitude_m)
        self.patrol_speed_ms = float(patrol_speed_ms)
        self.weapon_store = str(weapon_store)
        self.wvr_weapon_store = str(wvr_weapon_store)
        self.r_pi_m = float(r_pi_m)
        self.r_tr_m = float(r_tr_m)
        self.mar_m = float(mar_m)
        self.crank_sign = 1.0 if float(crank_deg) >= 0.0 else -1.0
        self.crank_rad = math.radians(abs(float(crank_deg)))
        self.max_shots = int(max_shots)
        self.shot_interval_s = float(shot_interval_s)

        # Hardware payload indices
        self.radar_idx: int | None = None
        self.stores_idx: int | None = None
        self.gun_name: str | None = None
        self.esm_indices: list[int] = []
        self.radar_ready = False
        self.last_radar_az = 0.0

        # Tactical state machine: COMMIT -> CRANK -> NOTCH -> RECOMMIT -> WVR
        self.phase = "commit"
        self.phase_until_s = 0.0
        self.rail_hold_until_s = -1.0
        self.guided_track_id = 0
        self.guide_until_s = -1.0
        self._track_seen: dict[tuple[str, int], tuple[float, float, int]] = {}
        self.shots = 0
        self.wvr_shots = 0
        self.crank_count = 0
        self.notch_count = 0
        self.chaff_count = 0
        self.flare_count = 0
        self.last_shot_s = -99.0
        self.last_cm_s = -99.0
        self.last_gun_s = -99.0
        self._last_step_s = -1e9
        self._override_crank_until = -1.0

    def start(self, sim: Any) -> None:
        if not sim.is_alive(self.callsign):
            return
        ag = sim.agent(self.callsign)
        for p in ag.payloads:
            try:
                if p.family == "air_radar" and self.radar_idx is None:
                    self.radar_idx = p.index
                    if p.state not in (PayloadState.OPERATE, PayloadState.STARTING):
                        ag.set_payload_state(p.index, PayloadState.OPERATE)
                elif p.family == "store_station" and self.stores_idx is None:
                    self.stores_idx = p.index
                    if p.state not in (PayloadState.OPERATE, PayloadState.STARTING):
                        ag.set_payload_state(p.index, PayloadState.OPERATE)
                elif p.family == "gun" and self.gun_name is None:
                    self.gun_name = p.name
                    if p.state not in (PayloadState.OPERATE, PayloadState.STARTING):
                        ag.set_payload_state(p.index, PayloadState.OPERATE)
                elif p.family == "esm":
                    self.esm_indices.append(p.index)
                    if p.state not in (PayloadState.OPERATE, PayloadState.STARTING):
                        ag.set_payload_state(p.index, PayloadState.OPERATE)
                elif p.family == "countermeasures":
                    if p.state not in (PayloadState.OPERATE, PayloadState.STARTING):
                        ag.set_payload_state(p.index, PayloadState.OPERATE)
            except Exception:
                pass

        ag.submit_hsa(
            heading_rad=_wrap_2pi(self.patrol_heading_rad),
            speed=self.patrol_speed_ms,
            speed_reference=SpeedReference.TRUE_AIRSPEED,
            altitude_m=self.patrol_altitude_m,
            altitude_reference=AltitudeReference.MSL,
        )

    def _build_friendlies(self, ag: Any, own: Any, t: float) -> list[tuple[float, float, float]]:
        pts = [(float(own.latitude_rad), float(own.longitude_rad), float(own.altitude_msl_m))]
        for peer in ag.peers():
            if not getattr(peer, "has_position", False):
                continue
            dt_p = _clamp(t - float(peer.time_s), 0.0, 5.0)
            plat = float(peer.latitude_rad)
            plon = float(peer.longitude_rad)
            clat = max(math.cos(plat), 1e-6)
            vn, ve, vd = float(peer.velocity_ned_ms[0]), float(peer.velocity_ned_ms[1]), float(peer.velocity_ned_ms[2])
            pts.append((
                plat + (vn * dt_p) / _EARTH_R,
                plon + (ve * dt_p) / (_EARTH_R * clat),
                float(peer.altitude_msl_m) - vd * dt_p,
            ))
        return pts

    @staticmethod
    def _near_friendly(lat: float, lon: float, alt: float, friendlies: list[tuple[float, float, float]], radius_m: float) -> bool:
        for fla, flo, falt in friendlies:
            dn, de = _ne_offset_m(fla, flo, lat, lon)
            dz = alt - falt
            if math.sqrt(dn * dn + de * de + dz * dz) < radius_m:
                return True
        return False

    def _gather_hostile_tracks(self, ag: Any, own: Any, t: float) -> list[dict[str, Any]]:
        """Fuse own AESA TWS tracks & Link-16 tracks, filtering out friendly PPLI."""
        friendlies = self._build_friendlies(ag, own, t)
        psi = float(own.euler_rad[2])
        olat, olon, oalt = float(own.latitude_rad), float(own.longitude_rad), float(own.altitude_msl_m)
        candidates: list[dict[str, Any]] = []

        def _add_candidate(kind: str, obj: Any, lat: float, lon: float, alt: float, vel: Any) -> None:
            if self._near_friendly(lat, lon, alt, friendlies, 3200.0):
                return
            dn, de = _ne_offset_m(olat, olon, lat, lon)
            dz = alt - oalt
            rng = math.sqrt(dn * dn + de * de + dz * dz)
            if rng < 100.0 or rng > 180000.0:
                return
            brg = math.atan2(de, dn)
            ata = _wrap_pi(brg - psi)
            # Deduplicate radar vs Link-16 tracks within 2.5 km (prefer own radar track)
            for ex in candidates:
                edn, ede = _ne_offset_m(ex["lat"], ex["lon"], lat, lon)
                if math.hypot(edn, ede) < 2500.0 and abs(ex["alt"] - alt) < 1500.0:
                    return
            vn = float(vel[0]) if vel is not None else 0.0
            ve = float(vel[1]) if vel is not None else 0.0
            spd = math.hypot(vn, ve)
            # Ignore in-flight supersonic AAM tracks (> 520 m/s = > Mach 1.75) when sorting aircraft targets
            if spd > 520.0:
                return
            # Closing rate (positive when closing)
            own_vn, own_ve = float(own.velocity_ned_ms[0]), float(own.velocity_ned_ms[1])
            horiz = max(math.hypot(dn, de), 1.0)
            vc = ((own_vn - vn) * dn + (own_ve - ve) * de) / horiz
            candidates.append({
                "kind": kind,
                "obj": obj,
                "lat": lat,
                "lon": lon,
                "alt": alt,
                "dn": dn,
                "de": de,
                "dz": dz,
                "range_m": rng,
                "brg": brg,
                "ata": ata,
                "vn": vn,
                "ve": ve,
                "spd": spd,
                "vc": vc,
            })

        if self.radar_idx is not None:
            try:
                for trk in ag.amti_tracks(self.radar_idx):
                    obs_t = float(getattr(trk, "last_update_s", getattr(trk, "time_s", t)))
                    if (t - obs_t) > 8.0:
                        continue
                    _add_candidate("radar", trk, float(trk.latitude_rad), float(trk.longitude_rad),
                                   float(trk.height_m), trk.velocity_ned_ms)
            except Exception:
                pass
        try:
            for lt in ag.link_tracks():
                if (t - float(lt.time_s)) > 8.0:
                    continue
                _add_candidate("link", lt, float(lt.latitude_rad), float(lt.longitude_rad),
                               float(lt.height_m), lt.velocity_ned_ms)
        except Exception:
            pass
        return candidates

    def _sort_target(self, candidates: list[dict[str, Any]]) -> dict[str, Any] | None:
        """Lead/Wingman tactical target sorting: Lead takes closest northern threat, Wingman sorts distinct threat."""
        if not candidates:
            return None
        by_range = sorted(candidates, key=lambda c: c["range_m"])
        if len(by_range) == 1:
            return by_range[0]
        # Top 2 nearest threats sorted north-to-south (descending dn) for clean Shooter/Cover division
        top_pair = sorted(by_range[: min(3, len(by_range))], key=lambda c: -c["dn"])
        if self.element_role == "wingman":
            return top_pair[-1]
        return top_pair[0]

    def _scan_rwr(self, ag: Any, psi: float) -> tuple[bool, bool, float | None]:
        """Inspect passive RWR/ESM for active missile seeker (MWS/pitbull) or radar STT lock."""
        missile_warn = False
        stt_lock = False
        threat_brg: float | None = None
        for e_idx in self.esm_indices:
            try:
                for c in ag.contacts(e_idx):
                    if c.mode == EmitterMode.MISSILE or bool(c.warning):
                        missile_warn = True
                        threat_brg = _wrap_pi(psi + float(c.azimuth_rad))
                        return True, True, threat_brg
                    if c.mode in (EmitterMode.TRACK, EmitterMode.ILLUMINATE):
                        stt_lock = True
                        threat_brg = _wrap_pi(psi + float(c.azimuth_rad))
            except Exception:
                pass
        return missile_warn, stt_lock, threat_brg

    def _record_track_obs(self, kind: str, obj: Any, obs_t: float) -> tuple[float, int]:
        key = (kind, int(obj.id if kind == "radar" else obj.track))
        rec = self._track_seen.get(key)
        if rec is None:
            self._track_seen[key] = (obs_t, obs_t, 1)
            return 0.0, 1
        first_t, last_t, count = rec
        if obs_t > last_t + 1e-4:
            count += 1
            self._track_seen[key] = (first_t, obs_t, count)
        return max(0.0, obs_t - first_t), count

    def _designate_for_weapon(self, ag: Any, target: dict[str, Any]) -> int:
        try:
            fused = ag.fused_tracks_v1()
            if fused:
                want_kind = FusionSourceKindV1.LOCAL_RADAR if target["kind"] == "radar" else FusionSourceKindV1.DELIVERED_LINK
                want_trk = int(target["obj"].id if target["kind"] == "radar" else target["obj"].track)
                want_pld = int(self.radar_idx if target["kind"] == "radar" else target["obj"].payload)
                want_sys = 0 if target["kind"] == "radar" else int(target["obj"].source)
                for fe in fused:
                    for src in fe.sources:
                        if src.kind == want_kind and int(src.payload) == want_pld and int(src.track) == want_trk:
                            if want_kind == FusionSourceKindV1.LOCAL_RADAR or int(src.system) == want_sys:
                                tid = int(WeaponLinksV1(ag).designate_fused(fe.id))
                                if tid:
                                    return tid
        except Exception:
            pass
        try:
            if target["kind"] == "radar" and self.radar_idx is not None:
                return int(ag.designate(self.radar_idx, target["obj"].id))
            lt = target["obj"]
            return int(ag.designate_link(lt.source, lt.payload, lt.track))
        except Exception:
            return 0

    def _steer_radar(
        self,
        ag: Any,
        az_center_rad: float,
        half_width_deg: float = 36.0,
        range_scale_m: float = 160000.0,
        bars: int = 3,
    ) -> None:
        if self.radar_idx is None or not self.radar_ready:
            return
        if self.guided_track_id:
            try:
                rs = ag.radar_status(self.radar_idx)
                if rs is not None and rs.searching and rs.task == AmtiTask.TRACK and rs.designated_track == self.guided_track_id:
                    return
            except Exception:
                pass
        az = _clamp(az_center_rad, -math.radians(52.0), math.radians(52.0))
        prev_hw = getattr(self, "_last_radar_hw", None)
        if abs(az - self.last_radar_az) < math.radians(14.0) and prev_hw == (half_width_deg, bars):
            return
        try:
            ag.amti_search(
                self.radar_idx,
                AmtiMode.TRACK_WHILE_SCAN,
                azimuth_centre_rad=az,
                azimuth_half_width_rad=math.radians(half_width_deg),
                bars=bars,
                range_scale_m=range_scale_m,
            )
            self.last_radar_az = az
            self._last_radar_hw = (half_width_deg, bars)
        except Exception:
            pass

    def step(self, sim: Any, t: float, dt: float) -> None:
        cadence = 0.15 if self.phase == "wvr" else 0.40
        if t - self._last_step_s < cadence or not sim.is_alive(self.callsign):
            return
        self._last_step_s = t
        ag = sim.agent(self.callsign)
        own = ag.ownship()
        psi = float(own.euler_rad[2])
        alt_m = float(own.altitude_msl_m)
        tas = float(own.airspeed_true_ms)

        # Ensure AESA TWS radar is operating
        if self.radar_idx is not None and not self.radar_ready:
            try:
                if ag.payloads[self.radar_idx].state == PayloadState.OPERATE:
                    ag.amti_search(
                        self.radar_idx,
                        AmtiMode.TRACK_WHILE_SCAN,
                        azimuth_centre_rad=0.0,
                        azimuth_half_width_rad=math.radians(38.0),
                        bars=3,
                        range_scale_m=160000.0,
                    )
                    self.radar_ready = True
                    self.last_radar_az = 0.0
            except Exception:
                pass

        if self.guided_track_id and self.radar_idx is not None:
            still_ok = False
            if t < self.guide_until_s:
                try:
                    rs = ag.radar_status(self.radar_idx)
                    if rs is not None and rs.searching and rs.task == AmtiTask.TRACK and rs.designated_track == self.guided_track_id:
                        still_ok = True
                except Exception:
                    pass
            if not still_ok:
                self.guided_track_id = 0
                self.guide_until_s = -1.0
                self._last_radar_hw = None

        candidates = self._gather_hostile_tracks(ag, own, t)
        for c in candidates:
            obs_t = float(getattr(c["obj"], "last_update_s", getattr(c["obj"], "time_s", t)))
            age_s, cnt = self._record_track_obs(c["kind"], c["obj"], obs_t)
            c["track_age_s"] = age_s
            c["track_obs"] = cnt
        target = self._sort_target(candidates)
        if self.guided_track_id:
            for c in candidates:
                if c["kind"] == "radar" and int(c["obj"].id) == self.guided_track_id:
                    target = c
                    break
        missile_warn, stt_lock, rwr_brg = self._scan_rwr(ag, psi)

        # --- Close-In WVR Transition (< 10.5 km) ---
        if target is not None and target["range_m"] < 10500.0:
            self.phase = "wvr"
            self._step_wvr_merge(sim, ag, own, target, missile_warn, t)
            return

        # --- Defensive MAR Skate / Active-Seeker Descending Beam Notch ---
        in_mar = target is not None and target["range_m"] <= self.mar_m and self.shots > 0
        if (missile_warn or in_mar) and self.phase != "notch":
            self.phase = "notch"
            self.phase_until_s = t + (11.0 if missile_warn else 8.5)
            self.notch_count += 1
            sim.log(
                f"{self.callsign} {'MWS active-seeker' if missile_warn else 'MAR'} defensive beam notch & dive"
            )

        if self.phase == "notch":
            threat_ref = rwr_brg if rwr_brg is not None else (target["brg"] if target is not None else self.patrol_heading_rad)
            # Beam 98 deg off threat bearing + dive 2.8 km into denser air to bleed enemy missile energy!
            notch_hdg = _wrap_2pi(threat_ref + self.crank_sign * math.radians(98.0))
            notch_alt = _clamp(alt_m - 2600.0, 4200.0, 11500.0)
            ag.submit_hsa(
                heading_rad=notch_hdg,
                speed=345.0,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=notch_alt,
                altitude_reference=AltitudeReference.MSL,
            )
            if (t - self.last_cm_s) >= (1.1 if missile_warn else 2.2):
                if sim.dispense(self.callsign, "chaff"):
                    self.last_cm_s = t
                    self.chaff_count += 1
            if t >= self.phase_until_s and not missile_warn:
                self.phase = "recommit"
                self.crank_sign = -self.crank_sign
                sim.log(f"{self.callsign} clear of threat — recommitting BVR")
            return

        # --- Rail Hold (1.8 s nose-hot) -> F-Pole Crank (maintains focused TWS midcourse datalink) ---
        if self.phase == "crank" and t < self.phase_until_s and target is not None:
            if t < self.rail_hold_until_s:
                cmd_hdg = _wrap_2pi(target["brg"])
            else:
                safe_crank = min(self.crank_rad, math.radians(40.0))
                cmd_hdg = _wrap_2pi(target["brg"] + self.crank_sign * safe_crank)
            crank_alt = _clamp(max(self.patrol_altitude_m - 600.0, target["alt"] + 300.0), 8500.0, 13800.0)
            ag.submit_hsa(
                heading_rad=cmd_hdg,
                speed=350.0,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=crank_alt,
                altitude_reference=AltitudeReference.MSL,
            )
            # If we fired on a Link-16 track and own radar later picks up the bandit, lock focused TWS for continuous uplink!
            if not self.guided_track_id and target["kind"] == "radar" and self.radar_idx is not None and t < self.guide_until_s:
                try:
                    trk_id = int(target["obj"].id)
                    ag.amti_track(trk_id, self.radar_idx, mode=AmtiMode.TRACK_WHILE_SCAN, illuminate=False, range_scale_m=160000.0)
                    self.guided_track_id = trk_id
                    self._last_radar_hw = None
                except Exception:
                    pass
            elif not self.guided_track_id and (t - self.last_shot_s) >= 2.2:
                self._steer_radar(ag, _wrap_pi(target["brg"] - psi), half_width_deg=26.0, bars=2)
            if stt_lock and (t - self.last_cm_s) >= 3.5:
                if sim.dispense(self.callsign, "chaff"):
                    self.last_cm_s = t
                    self.chaff_count += 1
            return
        elif self.phase == "crank" and t >= self.phase_until_s:
            self.phase = "recommit"

        # --- Offensive Commit / High-Mach Supersonic Loft ---
        if target is not None:
            # Climb above bandit for kinematic loft energy advantage prior to Fox-3 launch
            des_alt = _clamp(max(self.patrol_altitude_m, target["alt"] + 900.0), 10500.0, 13800.0)
            ag.submit_hsa(
                heading_rad=_wrap_2pi(target["brg"]),
                speed=375.0,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=des_alt,
                altitude_reference=AltitudeReference.MSL,
            )
            self._steer_radar(ag, _wrap_pi(target["brg"] - psi), half_width_deg=34.0, bars=3)

            # Disciplined Fox-3 WEZ release: opening shot <= R_pi (56 km), follow-up <= R_tr (36 km)
            eff_max_rng = self.r_pi_m if self.shots == 0 else self.r_tr_m
            if (
                self.weapon_store
                and self.shots < self.max_shots
                and (t - self.last_shot_s) >= self.shot_interval_s
                and 11000.0 < target["range_m"] <= eff_max_rng
                and abs(target["ata"]) <= math.radians(32.0)
                and self.stores_idx is not None
                and ag.payloads[self.stores_idx].state == PayloadState.OPERATE
            ):
                if target["kind"] == "radar" and self.radar_idx is not None:
                    try:
                        trk_id = int(target["obj"].id)
                        ag.amti_track(trk_id, self.radar_idx, mode=AmtiMode.TRACK_WHILE_SCAN, illuminate=False, range_scale_m=160000.0)
                        self.guided_track_id = trk_id
                        self._last_radar_hw = None
                    except Exception:
                        pass
                tid = self._designate_for_weapon(ag, target)
                if tid:
                    try:
                        ag.strike(store=self.weapon_store, quantity=1, target=tid, consent=False)
                        self.shots += 1
                        self.last_shot_s = t
                        self.rail_hold_until_s = t + 1.8
                        est_pitbull = _clamp((target["range_m"] - 18000.0) / 880.0 + 10.0, 14.0, 48.0)
                        self.guide_until_s = max(self.guide_until_s, t + est_pitbull)
                        self.phase = "crank"
                        self.phase_until_s = t + 18.0
                        self.crank_count += 1
                        self.crank_sign = -self.crank_sign
                        sim.log(
                            f"{self.callsign} Fox-3 ({self.weapon_store}) [{self.element_role}] via "
                            f"{target['kind']} at {target['range_m']/1000.0:.1f} km (Mach {tas/295.0:.2f})"
                        )
                    except Exception:
                        pass
        else:
            # No contacts yet: push smoothly along CAP/intercept azimuth at high supersonic cruise
            ag.submit_hsa(
                heading_rad=_wrap_2pi(self.patrol_heading_rad),
                speed=self.patrol_speed_ms,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=self.patrol_altitude_m,
                altitude_reference=AltitudeReference.MSL,
            )
            self._steer_radar(ag, 0.0, half_width_deg=50.0)

    def _step_wvr_merge(self, sim: Any, ag: Any, own: Any, target: dict[str, Any], missile_warn: bool, t: float) -> None:
        """Close-in 3-D lift-vector WVR transition when a BVR fight collapses inside 10.5 km."""
        phi = float(own.euler_rad[0])
        theta = float(own.euler_rad[1])
        psi = float(own.euler_rad[2])
        alt_m = float(own.altitude_msl_m)
        tas = float(own.airspeed_true_ms)
        ata = target["ata"]
        rng = target["range_m"]

        if alt_m < 2200.0:
            roll_rate_cmd = _clamp(3.0 * _wrap_pi(0.0 - phi), -3.0, 3.0)
            g_cmd = 5.0 if abs(phi) < math.radians(45.0) else 1.5
            thr_cmd = 1.0
        else:
            # Body-frame 3-D lift-vector placement onto target
            cp, sp = math.cos(phi), math.sin(phi)
            ct, st = math.cos(theta), math.sin(theta)
            cy, sy = math.cos(psi), math.sin(psi)
            x1 = cy * target["dn"] + sy * target["de"]
            y1 = -sy * target["dn"] + cy * target["de"]
            bx = ct * x1 + st * target["dz"]
            bz1 = st * x1 - ct * target["dz"]
            by = cp * y1 + sp * bz1
            bz = -sp * y1 + cp * bz1
            mag = max(math.sqrt(bx * bx + by * by + bz * bz), 1.0)
            off_nose = math.acos(_clamp(bx / mag, -1.0, 1.0))
            lift_err = math.atan2(by, -bz)
            roll_rate_cmd = _clamp(3.0 * lift_err, -3.2, 3.2)
            lift_align = max(0.0, math.cos(lift_err)) if off_nose > math.radians(10.0) else 1.0
            max_g = 7.0 if tas > 200.0 else 4.5
            raw_g = 1.0 + (max_g - 1.0) * _clamp(off_nose / math.radians(32.0), 0.0, 1.0)
            g_cmd = _clamp(1.0 + (raw_g - 1.0) * (0.35 + 0.65 * lift_align), 0.8, max_g)
            thr_cmd = 1.0 if tas < 260.0 else 0.72

        ag.submit(
            Level.ACCELERATION,
            load_factor_g=g_cmd,
            roll_rate_rad_s=roll_rate_cmd,
            throttle=thr_cmd,
        )

        if missile_warn and (t - self.last_cm_s) >= 1.2:
            if sim.dispense(self.callsign, "flare") or sim.dispense(self.callsign, "chaff"):
                self.last_cm_s = t
                self.flare_count += 1

        # HOBS Fox-2 launch inside 4.2 km (true 3-D off-boresight)
        wvr_ob = off_nose if alt_m >= 2200.0 else abs(ata)
        if (
            self.wvr_weapon_store
            and self.wvr_shots < 2
            and (t - self.last_shot_s) >= 7.0
            and 750.0 <= rng <= 4200.0
            and wvr_ob <= math.radians(45.0)
            and self.stores_idx is not None
            and ag.payloads[self.stores_idx].state == PayloadState.OPERATE
        ):
            tid = 0
            try:
                if target["kind"] == "radar" and self.radar_idx is not None:
                    tid = ag.designate(self.radar_idx, target["obj"].id)
                else:
                    lt = target["obj"]
                    tid = ag.designate_link(lt.source, lt.payload, lt.track)
            except Exception:
                tid = 0
            if tid:
                try:
                    ag.strike(store=self.wvr_weapon_store, quantity=1, target=tid, consent=False)
                    self.wvr_shots += 1
                    self.last_shot_s = t
                    sim.log(f"{self.callsign} Fox-2 ({self.wvr_weapon_store}) at {rng:.0f} m")
                except Exception:
                    pass

    def telemetry(self) -> dict[str, Any]:
        return {
            "phase": self.phase,
            "shots": self.shots,
            "wvr_shots": self.wvr_shots,
            "cranks": self.crank_count,
            "notches": self.notch_count,
            "chaff": self.chaff_count,
            "flares": self.flare_count,
        }
