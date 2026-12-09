"""4.5-Gen BVR fighter controller for randomized Ramjet (Meteor) vs Dual-Pulse (PL-15/R-77M) vs MRAAM (PL-12/MICA) engagements.

100% Agent-legal: operates exclusively on ownship INS/airdata, own radar TWS tracks,
datalink PPLI/tracks, and passive RWR/ESM warnings (`truth == 0`). Zero referee truth access.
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


class BvrCombatController:
    """Randomized-doctrine BVR fighter controller supporting long-range ARH/ramjet, medium IR, and WVR fallback."""

    def __init__(
        self,
        *,
        callsign: str,
        side: str,
        element_role: str = "lead",
        patrol_heading_deg: float = 90.0,
        patrol_altitude_m: float = 11500.0,
        patrol_speed_ms: float = 340.0,
        weapon_store: str = "meteor",
        wvr_weapon_store: str = "iris-t",
        r_pi_m: float = 82000.0,
        r_tr_m: float = 48000.0,
        mar_m: float = 28000.0,
        crank_deg: float = 46.0,
        crank_duration_s: float = 14.0,
        max_shots: int = 4,
        shot_interval_s: float = 15.0,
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
        self.crank_duration_s = float(crank_duration_s)
        self.max_shots = int(max_shots)
        self.shot_interval_s = float(shot_interval_s)

        self.radar_idx: int | None = None
        self.stores_idx: int | None = None
        self.esm_indices: list[int] = []
        self.radar_ready = False
        self.last_radar_az = 0.0
        self._last_radar_hw: tuple[float, int] | None = None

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
        self.cm_count = 0
        self.last_shot_s = -99.0
        self.last_cm_s = -99.0
        self._last_step_s = -1e9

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
        friendlies = self._build_friendlies(ag, own, t)
        psi = float(own.euler_rad[2])
        olat, olon, oalt = float(own.latitude_rad), float(own.longitude_rad), float(own.altitude_msl_m)
        candidates: list[dict[str, Any]] = []

        def _add(kind: str, obj: Any, lat: float, lon: float, alt: float, vel: Any) -> None:
            if self._near_friendly(lat, lon, alt, friendlies, 3200.0):
                return
            vn = float(vel[0]) if vel is not None else 0.0
            ve = float(vel[1]) if vel is not None else 0.0
            if math.hypot(vn, ve) > 540.0:
                return
            dn, de = _ne_offset_m(olat, olon, lat, lon)
            dz = alt - oalt
            rng = math.sqrt(dn * dn + de * de + dz * dz)
            if rng < 150.0 or rng > 220000.0:
                return
            for ex in candidates:
                edn, ede = _ne_offset_m(ex["lat"], ex["lon"], lat, lon)
                if math.hypot(edn, ede) < 2500.0 and abs(ex["alt"] - alt) < 1500.0:
                    return
            brg = math.atan2(de, dn)
            ata = _wrap_pi(brg - psi)
            candidates.append({
                "kind": kind, "obj": obj, "lat": lat, "lon": lon, "alt": alt,
                "dn": dn, "de": de, "dz": dz, "range_m": rng, "brg": brg, "ata": ata,
            })

        if self.radar_idx is not None:
            try:
                for trk in ag.amti_tracks(self.radar_idx):
                    obs_t = float(getattr(trk, "last_update_s", getattr(trk, "time_s", t)))
                    if (t - obs_t) > 8.0:
                        continue
                    _add("radar", trk, float(trk.latitude_rad), float(trk.longitude_rad),
                         float(trk.height_m), trk.velocity_ned_ms)
            except Exception:
                pass
        try:
            for lt in ag.link_tracks():
                if (t - float(lt.time_s)) > 8.0:
                    continue
                _add("link", lt, float(lt.latitude_rad), float(lt.longitude_rad),
                     float(lt.height_m), lt.velocity_ned_ms)
        except Exception:
            pass
        return candidates

    def _sort_target(self, candidates: list[dict[str, Any]]) -> dict[str, Any] | None:
        if not candidates:
            return None
        by_range = sorted(candidates, key=lambda c: c["range_m"])
        if len(by_range) == 1:
            return by_range[0]
        top_pair = sorted(by_range[: min(3, len(by_range))], key=lambda c: -c["dn"])
        return top_pair[-1] if self.element_role == "wingman" else top_pair[0]

    def _scan_rwr(self, ag: Any, psi: float) -> tuple[bool, bool, float | None]:
        missile_warn = False
        stt_lock = False
        threat_brg: float | None = None
        for e_idx in self.esm_indices:
            try:
                for c in ag.contacts(e_idx):
                    if c.mode == EmitterMode.MISSILE or bool(c.warning):
                        return True, True, _wrap_pi(psi + float(c.azimuth_rad))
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
        # Prefer platform-fused designation so midcourse datalink seamlessly spans radar + Link-16 handoffs.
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

    def _steer_radar(self, ag: Any, az_center_rad: float, half_width_deg: float = 40.0,
                     range_scale_m: float = 180000.0, bars: int = 3) -> None:
        if self.radar_idx is None or not self.radar_ready:
            return
        # Never clobber an active focused TWS midcourse guidance track with a wide volume scan!
        if self.guided_track_id:
            try:
                rs = ag.radar_status(self.radar_idx)
                if rs is not None and rs.searching and rs.task == AmtiTask.TRACK and rs.designated_track == self.guided_track_id:
                    return
            except Exception:
                pass
        az = _clamp(az_center_rad, -math.radians(52.0), math.radians(52.0))
        if abs(az - self.last_radar_az) < math.radians(16.0) and self._last_radar_hw == (half_width_deg, bars):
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

    def _fire_weapon(self, sim: Any, ag: Any, target: dict[str, Any], store: str, t: float, is_wvr: bool = False) -> bool:
        if self.stores_idx is None or ag.payloads[self.stores_idx].state != PayloadState.OPERATE:
            return False
        # Engage focused TWS track mode BEFORE firing BVR Fox-3 so midcourse RF datalink stays fresh (< 1.2 s gap < 2.0 s max age)
        if not is_wvr and target["kind"] == "radar" and self.radar_idx is not None:
            try:
                trk_id = int(target["obj"].id)
                ag.amti_track(
                    trk_id,
                    self.radar_idx,
                    mode=AmtiMode.TRACK_WHILE_SCAN,
                    illuminate=False,
                    range_scale_m=max(160000.0, target["range_m"] * 1.4),
                )
                self.guided_track_id = trk_id
                est_pitbull = _clamp((target["range_m"] - 22000.0) / 900.0 + 10.0, 14.0, 58.0)
                self.guide_until_s = max(self.guide_until_s, t + est_pitbull)
                self._last_radar_hw = None
            except Exception:
                pass
        tid = self._designate_for_weapon(ag, target)
        if not tid:
            return False
        try:
            ag.strike(store=store, quantity=1, target=tid, consent=False)
            self.last_shot_s = t
            if is_wvr:
                self.wvr_shots += 1
            else:
                self.shots += 1
                # Hold nose hot for 1.8 s while missile completes 1.0 s power-up and leaves the rail cleanly
                self.rail_hold_until_s = t + 1.8
            sim.log(f"{self.callsign} {'Fox-2' if is_wvr else 'Fox-3'} ({store}) at {target['range_m']/1000.0:.1f} km")
            return True
        except Exception:
            return False

    def step(self, sim: Any, t: float, dt: float) -> None:
        cadence = 0.18 if self.phase == "wvr" else 0.40
        if t - self._last_step_s < cadence or not sim.is_alive(self.callsign):
            return
        self._last_step_s = t
        ag = sim.agent(self.callsign)
        own = ag.ownship()
        psi = float(own.euler_rad[2])
        alt_m = float(own.altitude_msl_m)

        if self.radar_idx is not None and not self.radar_ready:
            try:
                if ag.payloads[self.radar_idx].state == PayloadState.OPERATE:
                    ag.amti_search(
                        self.radar_idx,
                        AmtiMode.TRACK_WHILE_SCAN,
                        azimuth_centre_rad=0.0,
                        azimuth_half_width_rad=math.radians(40.0),
                        bars=3,
                        range_scale_m=180000.0,
                    )
                    self.radar_ready = True
            except Exception:
                pass

        # Release focused TWS guidance track once missile reaches pitbull or track drops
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

        # WVR Transition (< 11 km)
        if target is not None and target["range_m"] < 11000.0:
            self.phase = "wvr"
            ag.submit_hsa(
                heading_rad=_wrap_2pi(target["brg"]),
                speed=275.0,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=_clamp(target["alt"], 2500.0, 13000.0),
                altitude_reference=AltitudeReference.MSL,
            )
            if missile_warn and (t - self.last_cm_s) >= 1.2:
                if sim.dispense(self.callsign, "flare") or sim.dispense(self.callsign, "chaff"):
                    self.last_cm_s = t
                    self.cm_count += 1
            if (
                self.wvr_weapon_store
                and self.wvr_shots < 2
                and (t - self.last_shot_s) >= 6.0
                and 900.0 <= target["range_m"] <= 8500.0
                and abs(target["ata"]) <= math.radians(38.0)
            ):
                self._fire_weapon(sim, ag, target, self.wvr_weapon_store, t, is_wvr=True)
            return

        # Defensive MAR / MWS Notch
        in_mar = target is not None and target["range_m"] <= self.mar_m and self.shots > 0
        if (missile_warn or in_mar) and self.phase != "notch":
            self.phase = "notch"
            self.phase_until_s = t + (10.5 if missile_warn else 8.0)
            self.notch_count += 1

        if self.phase == "notch":
            threat_ref = rwr_brg if rwr_brg is not None else (target["brg"] if target is not None else self.patrol_heading_rad)
            notch_hdg = _wrap_2pi(threat_ref + self.crank_sign * math.radians(95.0))
            notch_alt = _clamp(alt_m - 2200.0, 4200.0, 12000.0)
            ag.submit_hsa(
                heading_rad=notch_hdg,
                speed=340.0,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=notch_alt,
                altitude_reference=AltitudeReference.MSL,
            )
            if (t - self.last_cm_s) >= (1.2 if missile_warn else 2.4):
                if sim.dispense(self.callsign, "chaff"):
                    self.last_cm_s = t
                    self.cm_count += 1
            if t >= self.phase_until_s and not missile_warn:
                self.phase = "recommit"
                self.crank_sign = -self.crank_sign
            return

        # Post-launch Rail Hold (1.8 s nose-hot for 1.0 s power-up) -> F-Pole Crank (maintains focused TWS midcourse datalink)
        if self.phase == "crank" and t < self.phase_until_s and target is not None:
            if t < self.rail_hold_until_s:
                cmd_hdg = _wrap_2pi(target["brg"])
            else:
                safe_crank = min(self.crank_rad, math.radians(40.0))
                cmd_hdg = _wrap_2pi(target["brg"] + self.crank_sign * safe_crank)
            crank_alt = _clamp(max(self.patrol_altitude_m - 400.0, target["alt"] + 200.0), 7500.0, 13800.0)
            ag.submit_hsa(
                heading_rad=cmd_hdg,
                speed=max(325.0, self.patrol_speed_ms - 10.0),
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=crank_alt,
                altitude_reference=AltitudeReference.MSL,
            )
            if not self.guided_track_id and (t - self.last_shot_s) >= 2.2:
                self._steer_radar(ag, _wrap_pi(target["brg"] - psi), half_width_deg=28.0, bars=2)
            return
        elif self.phase == "crank" and t >= self.phase_until_s:
            self.phase = "recommit"

        # Commit & WEZ Release
        if target is not None:
            des_alt = _clamp(max(self.patrol_altitude_m, target["alt"] + 700.0), 8000.0, 13800.0)
            ag.submit_hsa(
                heading_rad=_wrap_2pi(target["brg"]),
                speed=max(345.0, self.patrol_speed_ms + 15.0),
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=des_alt,
                altitude_reference=AltitudeReference.MSL,
            )
            self._steer_radar(ag, _wrap_pi(target["brg"] - psi), half_width_deg=36.0, bars=3)

            eff_max_rng = self.r_pi_m if self.shots == 0 else self.r_tr_m
            track_converged = target.get("track_obs", 1) >= 2 or target.get("track_age_s", 0.0) >= 1.5 or target["range_m"] < 45000.0
            if (
                self.weapon_store
                and self.shots < self.max_shots
                and track_converged
                and (t - self.last_shot_s) >= self.shot_interval_s
                and 11500.0 < target["range_m"] <= eff_max_rng
                and abs(target["ata"]) <= math.radians(32.0)
            ):
                if self._fire_weapon(sim, ag, target, self.weapon_store, t, is_wvr=False):
                    self.phase = "crank"
                    self.phase_until_s = t + max(self.crank_duration_s, 18.0)
                    self.crank_count += 1
                    self.crank_sign = -self.crank_sign
        else:
            ag.submit_hsa(
                heading_rad=_wrap_2pi(self.patrol_heading_rad),
                speed=self.patrol_speed_ms,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=self.patrol_altitude_m,
                altitude_reference=AltitudeReference.MSL,
            )
            self._steer_radar(ag, 0.0, half_width_deg=50.0)

    def telemetry(self) -> dict[str, Any]:
        return {
            "phase": self.phase,
            "weapon": self.weapon_store,
            "shots": self.shots,
            "wvr_shots": self.wvr_shots,
            "cranks": self.crank_count,
            "notches": self.notch_count,
            "cm": self.cm_count,
        }
