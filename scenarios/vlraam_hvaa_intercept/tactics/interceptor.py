"""High-speed high-altitude VLRAAM (R-37M) interceptor & Blue BVR escort controller.

100% Agent-legal: uses exclusively own radar TWS tracks, datalink tracks, and RWR warnings (`truth == 0`).
"""

from __future__ import annotations

import math
from typing import Any

from fsim.fusion import FusionSourceKindV1
from fsim.weapon_link import WeaponLinksV1
from fsim.world import AltitudeReference, AmtiMode, AmtiTask, EmitterMode, PayloadState, SpeedReference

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


class VlraamFighterController:
    """High-Mach VLRAAM interceptor (prioritizing slow high-value targets) or escorting BVR defender."""

    def __init__(
        self,
        *,
        callsign: str,
        side: str,
        role: str = "hvaa_hunter",  # "hvaa_hunter" (prefer slow/distant HVAA for R-37M) or "escort" (prefer nearest fighter)
        patrol_heading_deg: float = 270.0,
        patrol_altitude_m: float = 14500.0,
        patrol_speed_ms: float = 470.0,
        weapon_store: str = "r-37m",
        secondary_store: str = "r-77m",
        r_launch_m: float = 175000.0,
        r_secondary_m: float = 65000.0,
        mar_m: float = 35000.0,
        crank_deg: float = 46.0,
        max_primary_shots: int = 2,
    ) -> None:
        self.callsign = str(callsign)
        self.side = str(side)
        self.role = str(role)
        self.patrol_heading_rad = math.radians(float(patrol_heading_deg))
        self.patrol_altitude_m = float(patrol_altitude_m)
        self.patrol_speed_ms = float(patrol_speed_ms)
        self.weapon_store = str(weapon_store)
        self.secondary_store = str(secondary_store)
        self.r_launch_m = float(r_launch_m)
        self.r_secondary_m = float(r_secondary_m)
        self.mar_m = float(mar_m)
        self.crank_sign = 1.0 if float(crank_deg) >= 0.0 else -1.0
        self.crank_rad = math.radians(abs(float(crank_deg)))
        self.max_primary_shots = int(max_primary_shots)

        self.radar_idx: int | None = None
        self.stores_idx: int | None = None
        self.esm_indices: list[int] = []
        self.radar_ready = False
        self.last_radar_az = 0.0

        self.phase = "commit"
        self.phase_until_s = -1.0
        self.rail_hold_until_s = -1.0
        self.guided_track_id = 0
        self.guide_until_s = -1.0
        self._track_seen: dict[tuple[str, int], tuple[float, float, int]] = {}
        self.shots = 0
        self.sec_shots = 0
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
            plat, plon = float(peer.latitude_rad), float(peer.longitude_rad)
            clat = max(math.cos(plat), 1e-6)
            vn, ve, vd = float(peer.velocity_ned_ms[0]), float(peer.velocity_ned_ms[1]), float(peer.velocity_ned_ms[2])
            pts.append((plat + (vn * dt_p) / _EARTH_R, plon + (ve * dt_p) / (_EARTH_R * clat), float(peer.altitude_msl_m) - vd * dt_p))
        return pts

    @staticmethod
    def _near_friendly(lat: float, lon: float, alt: float, friendlies: list[tuple[float, float, float]], radius_m: float) -> bool:
        for fla, flo, falt in friendlies:
            dn, de = _ne_offset_m(fla, flo, lat, lon)
            if math.sqrt(dn * dn + de * de + (alt - falt) ** 2) < radius_m:
                return True
        return False

    def _gather_tracks(self, ag: Any, own: Any, t: float) -> list[dict[str, Any]]:
        friendlies = self._build_friendlies(ag, own, t)
        psi = float(own.euler_rad[2])
        olat, olon, oalt = float(own.latitude_rad), float(own.longitude_rad), float(own.altitude_msl_m)
        out: list[dict[str, Any]] = []

        def _add(kind: str, obj: Any, lat: float, lon: float, alt: float, vel: Any) -> None:
            if self._near_friendly(lat, lon, alt, friendlies, 3500.0):
                return
            vn = float(vel[0]) if vel is not None else 0.0
            ve = float(vel[1]) if vel is not None else 0.0
            spd = math.hypot(vn, ve)
            # Reject unconverged 1-dwell velocity estimates (< 85 m/s) or supersonic AAMs (> 620 m/s)
            if spd < 85.0 or spd > 620.0:
                return
            dn, de = _ne_offset_m(olat, olon, lat, lon)
            dz = alt - oalt
            rng = math.sqrt(dn * dn + de * de + dz * dz)
            if rng < 200.0 or rng > 320000.0:
                return
            for ex in out:
                edn, ede = _ne_offset_m(ex["lat"], ex["lon"], lat, lon)
                if math.hypot(edn, ede) < 3000.0 and abs(ex["alt"] - alt) < 1800.0:
                    return
            brg = math.atan2(de, dn)
            out.append({
                "kind": kind, "obj": obj, "lat": lat, "lon": lon, "alt": alt,
                "range_m": rng, "brg": brg, "ata": _wrap_pi(brg - psi), "spd": spd,
            })

        if self.radar_idx is not None:
            try:
                for trk in ag.amti_tracks(self.radar_idx):
                    obs_t = float(getattr(trk, "last_update_s", getattr(trk, "time_s", t)))
                    if (t - obs_t) > 12.0:
                        continue
                    _add("radar", trk, float(trk.latitude_rad), float(trk.longitude_rad), float(trk.height_m), trk.velocity_ned_ms)
            except Exception:
                pass
        try:
            for lt in ag.link_tracks():
                if (t - float(lt.time_s)) > 12.0:
                    continue
                _add("link", lt, float(lt.latitude_rad), float(lt.longitude_rad), float(lt.height_m), lt.velocity_ned_ms)
        except Exception:
            pass
        return out

    def _select_target(self, tracks: list[dict[str, Any]]) -> dict[str, Any] | None:
        if not tracks:
            return None
        radar_only = [tr for tr in tracks if tr["kind"] == "radar"]
        pool = radar_only if radar_only else tracks
        if self.role == "hvaa_hunter" and self.shots < self.max_primary_shots:
            # Legally classify converged slow large HVAA tracks (105..265 m/s) for R-37M strike
            slow = [tr for tr in pool if 105.0 <= tr["spd"] <= 265.0]
            if slow:
                return min(slow, key=lambda tr: tr["range_m"])
        return min(pool, key=lambda tr: tr["range_m"])

    def _scan_rwr(self, ag: Any, psi: float) -> tuple[bool, float | None]:
        for e_idx in self.esm_indices:
            try:
                for c in ag.contacts(e_idx):
                    if c.mode == EmitterMode.MISSILE or bool(c.warning):
                        return True, _wrap_pi(psi + float(c.azimuth_rad))
            except Exception:
                pass
        return False, None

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

    def _steer_radar(self, ag: Any, az_center_rad: float, range_scale_m: float = 260000.0) -> None:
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
        if abs(az - self.last_radar_az) < math.radians(16.0):
            return
        try:
            hw = math.radians(32.0) if self.role == "hvaa_hunter" else math.radians(38.0)
            el_c = math.radians(-1.5) if self.role == "hvaa_hunter" else math.radians(1.0)
            ag.amti_search(
                self.radar_idx,
                AmtiMode.TRACK_WHILE_SCAN,
                azimuth_centre_rad=az,
                azimuth_half_width_rad=hw,
                elevation_centre_rad=el_c,
                bars=3,
                range_scale_m=range_scale_m,
            )
            self.last_radar_az = az
        except Exception:
            pass

    def step(self, sim: Any, t: float, dt: float) -> None:
        if t - self._last_step_s < 0.45 or not sim.is_alive(self.callsign):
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
                        azimuth_half_width_rad=math.radians(34.0 if self.role == "hvaa_hunter" else 38.0),
                        elevation_centre_rad=math.radians(-1.5 if self.role == "hvaa_hunter" else 1.0),
                        bars=3,
                        range_scale_m=260000.0 if self.role == "hvaa_hunter" else 180000.0,
                    )
                    self.radar_ready = True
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

        tracks = self._gather_tracks(ag, own, t)
        for tr in tracks:
            obs_t = float(getattr(tr["obj"], "last_update_s", getattr(tr["obj"], "time_s", t)))
            age_s, cnt = self._record_track_obs(tr["kind"], tr["obj"], obs_t)
            tr["track_age_s"] = age_s
            tr["track_obs"] = cnt
        target = self._select_target(tracks)
        if self.guided_track_id:
            for tr in tracks:
                if tr["kind"] == "radar" and int(tr["obj"].id) == self.guided_track_id:
                    target = tr
                    break
        nearest = min(tracks, key=lambda tr: tr["range_m"]) if tracks else None
        mws, rwr_brg = self._scan_rwr(ag, psi)

        in_mar = nearest is not None and nearest["range_m"] <= self.mar_m and (self.shots + self.sec_shots) > 0
        if (mws or in_mar) and self.phase != "notch":
            self.phase = "notch"
            self.phase_until_s = t + (11.0 if mws else 9.0)

        if self.phase == "notch":
            ref = rwr_brg if rwr_brg is not None else (nearest["brg"] if nearest else self.patrol_heading_rad)
            ag.submit_hsa(
                heading_rad=_wrap_2pi(ref + self.crank_sign * math.radians(98.0)),
                speed=360.0,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=_clamp(alt_m - 2400.0, 5000.0, 13000.0),
                altitude_reference=AltitudeReference.MSL,
            )
            if (t - self.last_cm_s) >= 1.4:
                if sim.dispense(self.callsign, "chaff"):
                    self.last_cm_s = t
            if t >= self.phase_until_s and not mws:
                self.phase = "commit"
                self.crank_sign = -self.crank_sign
            return

        if self.phase == "crank" and t < self.phase_until_s and target is not None:
            if t < self.rail_hold_until_s:
                cmd_hdg = _wrap_2pi(target["brg"])
            else:
                safe_crank = min(self.crank_rad, math.radians(34.0 if self.role == "hvaa_hunter" else 40.0))
                cmd_hdg = _wrap_2pi(target["brg"] + self.crank_sign * safe_crank)
            ag.submit_hsa(
                heading_rad=cmd_hdg,
                speed=max(350.0, self.patrol_speed_ms - 30.0),
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=self.patrol_altitude_m,
                altitude_reference=AltitudeReference.MSL,
            )
            if not self.guided_track_id and (t - self.last_shot_s) >= 2.2:
                self._steer_radar(ag, _wrap_pi(target["brg"] - psi))
            return
        elif self.phase == "crank":
            self.phase = "commit"

        if target is not None:
            ag.submit_hsa(
                heading_rad=_wrap_2pi(target["brg"]),
                speed=self.patrol_speed_ms,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=self.patrol_altitude_m,
                altitude_reference=AltitudeReference.MSL,
            )
            self._steer_radar(ag, _wrap_pi(target["brg"] - psi))

            use_store = ""
            # Require converged velocity estimate (>= 2 updates or >= 2.0 s) before launching VLRAAM > 60 km!
            trk_conv = target.get("track_obs", 1) >= 2 or target.get("track_age_s", 0.0) >= 2.0
            if (
                t >= 6.0
                and trk_conv
                and self.weapon_store
                and self.shots < self.max_primary_shots
                and 20000.0 <= target["range_m"] <= self.r_launch_m
                and abs(target["ata"]) <= math.radians(32.0)
            ):
                use_store = self.weapon_store
            elif (
                t >= 6.0
                and self.secondary_store
                and self.sec_shots < 2
                and nearest is not None
                and 10000.0 <= nearest["range_m"] <= self.r_secondary_m
                and abs(nearest["ata"]) <= math.radians(34.0)
            ):
                target = nearest
                use_store = self.secondary_store

            if (
                use_store
                and (t - self.last_shot_s) >= 16.0
                and self.stores_idx is not None
                and ag.payloads[self.stores_idx].state == PayloadState.OPERATE
            ):
                if target["kind"] == "radar" and self.radar_idx is not None:
                    try:
                        trk_id = int(target["obj"].id)
                        ag.amti_track(
                            trk_id,
                            self.radar_idx,
                            mode=AmtiMode.TRACK_WHILE_SCAN,
                            illuminate=False,
                            range_scale_m=max(180000.0, target["range_m"] * 1.4),
                        )
                        self.guided_track_id = trk_id
                    except Exception:
                        pass
                tid = self._designate_for_weapon(ag, target)
                if tid:
                    try:
                        ag.strike(store=use_store, quantity=1, target=tid, consent=False)
                        if use_store == self.weapon_store:
                            self.shots += 1
                            est_pitbull = _clamp((target["range_m"] - 40000.0) / 1050.0 + 18.0, 22.0, 95.0)
                        else:
                            self.sec_shots += 1
                            est_pitbull = _clamp((target["range_m"] - 18000.0) / 880.0 + 12.0, 16.0, 48.0)
                        self.last_shot_s = t
                        self.rail_hold_until_s = t + 1.8
                        self.guide_until_s = max(self.guide_until_s, t + est_pitbull)
                        self.phase = "crank"
                        self.phase_until_s = t + min(est_pitbull, 42.0 if use_store == self.weapon_store else 22.0)
                        self.crank_sign = -self.crank_sign
                        sim.log(f"{self.callsign} Fox-3 ({use_store}) at {target['range_m']/1000.0:.1f} km")
                    except Exception:
                        pass
        else:
            ag.submit_hsa(
                heading_rad=_wrap_2pi(self.patrol_heading_rad),
                speed=self.patrol_speed_ms,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=self.patrol_altitude_m,
                altitude_reference=AltitudeReference.MSL,
            )

    def telemetry(self) -> dict[str, Any]:
        return {"role": self.role, "phase": self.phase, "shots": self.shots, "sec_shots": self.sec_shots}
