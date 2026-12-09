"""Classic 4th-gen SARH (Fox-1) + IR (Fox-2) BVR/WVR controller using native STT illumination.

100% Agent-legal: operates exclusively on ownship INS, own radar RWS/TWS/STT (`illuminate=True`),
datalink PPLI, and passive RWR/ESM warnings (`truth == 0`).
"""

from __future__ import annotations

import math
from typing import Any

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


class SarhFighterController:
    """4th-gen fighter executing SARH STT illumination F-pole crank, defensive notch, and WVR Fox-2 transition."""

    def __init__(
        self,
        *,
        callsign: str,
        side: str,
        element_role: str = "lead",
        patrol_heading_deg: float = 90.0,
        patrol_altitude_m: float = 8500.0,
        patrol_speed_ms: float = 310.0,
        sarh_store: str = "aim-7m",
        medium_ir_store: str = "",
        wvr_store: str = "aim-9m",
        r_launch_m: float = 36000.0,
        r_ir_launch_m: float = 16000.0,
        crank_deg: float = 42.0,
        max_sarh_shots: int = 2,
    ) -> None:
        self.callsign = str(callsign)
        self.side = str(side)
        self.element_role = str(element_role)
        self.patrol_heading_rad = math.radians(float(patrol_heading_deg))
        self.patrol_altitude_m = float(patrol_altitude_m)
        self.patrol_speed_ms = float(patrol_speed_ms)
        self.sarh_store = str(sarh_store)
        self.medium_ir_store = str(medium_ir_store)
        self.wvr_store = str(wvr_store)
        self.r_launch_m = float(r_launch_m)
        self.r_ir_launch_m = float(r_ir_launch_m)
        self.crank_sign = 1.0 if float(crank_deg) >= 0.0 else -1.0
        self.crank_rad = math.radians(abs(float(crank_deg)))
        self.max_sarh_shots = int(max_sarh_shots)

        self.radar_idx: int | None = None
        self.stores_idx: int | None = None
        self.esm_indices: list[int] = []
        self.radar_ready = False

        self.phase = "commit"
        self.illuminating_until_s = -1.0
        self.illuminated_track_id = 0
        self.rail_hold_until_s = -1.0
        self.notch_until_s = -1.0
        self.sarh_shots = 0
        self.ir_shots = 0
        self.wvr_shots = 0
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
            if self._near_friendly(lat, lon, alt, friendlies, 2400.0):
                return
            vn = float(vel[0]) if vel is not None else 0.0
            ve = float(vel[1]) if vel is not None else 0.0
            if math.hypot(vn, ve) > 480.0:
                return
            dn, de = _ne_offset_m(olat, olon, lat, lon)
            dz = alt - oalt
            rng = math.sqrt(dn * dn + de * de + dz * dz)
            if rng < 150.0 or rng > 130000.0:
                return
            for ex in out:
                edn, ede = _ne_offset_m(ex["lat"], ex["lon"], lat, lon)
                if math.hypot(edn, ede) < 2000.0 and abs(ex["alt"] - alt) < 1500.0:
                    return
            brg = math.atan2(de, dn)
            out.append({
                "kind": kind, "obj": obj, "lat": lat, "lon": lon, "alt": alt,
                "dn": dn, "de": de, "dz": dz, "range_m": rng, "brg": brg, "ata": _wrap_pi(brg - psi),
            })

        if self.radar_idx is not None:
            try:
                for trk in ag.amti_tracks(self.radar_idx):
                    obs_t = float(getattr(trk, "last_update_s", getattr(trk, "time_s", t)))
                    if (t - obs_t) > 6.5:
                        continue
                    _add("radar", trk, float(trk.latitude_rad), float(trk.longitude_rad), float(trk.height_m), trk.velocity_ned_ms)
            except Exception:
                pass
        try:
            for lt in ag.link_tracks():
                if (t - float(lt.time_s)) > 6.0:
                    continue
                _add("link", lt, float(lt.latitude_rad), float(lt.longitude_rad), float(lt.height_m), lt.velocity_ned_ms)
        except Exception:
            pass
        return out

    def _scan_rwr(self, ag: Any, psi: float) -> tuple[bool, float | None]:
        for e_idx in self.esm_indices:
            try:
                for c in ag.contacts(e_idx):
                    if c.mode in (EmitterMode.ILLUMINATE, EmitterMode.MISSILE) or bool(c.warning):
                        return True, _wrap_pi(psi + float(c.azimuth_rad))
            except Exception:
                pass
        return False, None

    def _ensure_search(self, ag: Any) -> None:
        if self.radar_idx is None:
            return
        try:
            rs = ag.radar_status(self.radar_idx)
            if rs is None or not rs.searching or rs.task != AmtiTask.VOLUME:
                ag.amti_search(
                    self.radar_idx,
                    AmtiMode.RANGE_WHILE_SEARCH,
                    azimuth_centre_rad=0.0,
                    azimuth_half_width_rad=math.radians(52.0),
                    bars=4,
                    range_scale_m=110000.0,
                )
                self.radar_ready = True
        except Exception:
            pass

    def step(self, sim: Any, t: float, dt: float) -> None:
        cadence = 0.20 if self.phase == "wvr" else 0.35
        if t - self._last_step_s < cadence or not sim.is_alive(self.callsign):
            return
        self._last_step_s = t
        ag = sim.agent(self.callsign)
        own = ag.ownship()
        psi = float(own.euler_rad[2])
        alt_m = float(own.altitude_msl_m)

        if self.radar_idx is not None and not self.radar_ready:
            if ag.payloads[self.radar_idx].state == PayloadState.OPERATE:
                self._ensure_search(ag)

        tracks = self._gather_tracks(ag, own, t)
        radar_tracks = [c for c in tracks if c["kind"] == "radar"]
        illum_warn, rwr_brg = self._scan_rwr(ag, psi)

        # Pick target (prefer own radar track for SARH illumination!)
        pool = radar_tracks if radar_tracks else tracks
        target = None
        if pool:
            if self.illuminated_track_id and t < self.illuminating_until_s:
                for c in radar_tracks:
                    if c["obj"].id == self.illuminated_track_id:
                        target = c
                        break
            if target is None:
                by_rng = sorted(pool, key=lambda c: c["range_m"])
                if len(by_rng) > 1 and self.element_role == "wingman":
                    target = by_rng[1]
                else:
                    target = by_rng[0]

        # Maintain STT illumination while our Fox-1 missile is in flight!
        holding_illumination = False
        if self.radar_idx is not None and t < self.illuminating_until_s and self.illuminated_track_id:
            try:
                rs = ag.radar_status(self.radar_idx)
                if rs is not None and rs.searching and rs.task == AmtiTask.TRACK and rs.illuminating:
                    holding_illumination = True
            except Exception:
                pass
            if not holding_illumination:
                # Lost STT lock — revert to search
                self.illuminated_track_id = 0
                self.illuminating_until_s = -1.0
                self._ensure_search(ag)

        # WVR Transition (< 8.5 km) when not actively illuminating a BVR Fox-1
        if target is not None and target["range_m"] < 8500.0 and not holding_illumination:
            self.phase = "wvr"
            ag.submit_hsa(
                heading_rad=_wrap_2pi(target["brg"]),
                speed=260.0,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=_clamp(target["alt"], 2000.0, 11500.0),
                altitude_reference=AltitudeReference.MSL,
            )
            if illum_warn and (t - self.last_cm_s) >= 1.4:
                if sim.dispense(self.callsign, "flare") or sim.dispense(self.callsign, "chaff"):
                    self.last_cm_s = t
            wvr_max_ob = math.radians(34.0 if self.wvr_store == "r-73" else 22.0)
            if (
                self.wvr_store
                and self.wvr_shots < 2
                and (t - self.last_shot_s) >= 5.5
                and 900.0 <= target["range_m"] <= 6200.0
                and abs(target["ata"]) <= wvr_max_ob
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
                        ag.strike(store=self.wvr_store, quantity=1, target=tid, consent=False)
                        self.wvr_shots += 1
                        self.last_shot_s = t
                        sim.log(f"{self.callsign} Fox-2 ({self.wvr_store}) at {target['range_m']/1000.0:.1f} km")
                    except Exception:
                        pass
            return

        # While illuminating our own Fox-1: hold nose hot during 1.8 s power-up, then smooth <= 34 deg F-Pole crank inside gimbal!
        if holding_illumination and target is not None:
            self.phase = "illuminate_crank"
            if t < self.rail_hold_until_s:
                cmd_hdg = _wrap_2pi(target["brg"])
            else:
                safe_crank = min(self.crank_rad, math.radians(34.0))
                cmd_hdg = _wrap_2pi(target["brg"] + self.crank_sign * safe_crank)
            ag.submit_hsa(
                heading_rad=cmd_hdg,
                speed=max(295.0, self.patrol_speed_ms - 15.0),
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=_clamp(alt_m, 5000.0, 11800.0),
                altitude_reference=AltitudeReference.MSL,
            )
            if illum_warn and (t - self.last_cm_s) >= 2.2:
                if sim.dispense(self.callsign, "chaff"):
                    self.last_cm_s = t
            return

        # Defensive Notch against enemy SARH illumination (when not guiding our own missile!)
        if illum_warn and t >= self.notch_until_s and (target is None or target["range_m"] < 32000.0):
            self.phase = "notch"
            self.notch_until_s = t + 7.5
        if self.phase == "notch":
            ref = rwr_brg if rwr_brg is not None else (target["brg"] if target is not None else self.patrol_heading_rad)
            ag.submit_hsa(
                heading_rad=_wrap_2pi(ref + self.crank_sign * math.radians(92.0)),
                speed=315.0,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=_clamp(alt_m - 1600.0, 3200.0, 10500.0),
                altitude_reference=AltitudeReference.MSL,
            )
            if (t - self.last_cm_s) >= 1.5:
                if sim.dispense(self.callsign, "chaff"):
                    self.last_cm_s = t
            if t >= self.notch_until_s and not illum_warn:
                self.phase = "commit"
                self.crank_sign = -self.crank_sign
                self._ensure_search(ag)
            return

        # Offensive Commit: lock STT + illuminate for SARH Fox-1 (or fire medium-range IR R-27ET/T!)
        self._ensure_search(ag)
        if target is not None:
            self.phase = "commit"
            ag.submit_hsa(
                heading_rad=_wrap_2pi(target["brg"]),
                speed=max(315.0, self.patrol_speed_ms + 10.0),
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=_clamp(max(self.patrol_altitude_m, target["alt"] + 500.0), 5500.0, 12000.0),
                altitude_reference=AltitudeReference.MSL,
            )

            # 1) SARH Fox-1 launch (requires own radar track -> STT illuminate=True held until full flight time!)
            if (
                self.sarh_store
                and self.sarh_shots < self.max_sarh_shots
                and target["kind"] == "radar"
                and self.radar_idx is not None
                and (t - self.last_shot_s) >= 14.0
                and 9000.0 <= target["range_m"] <= self.r_launch_m
                and abs(target["ata"]) <= math.radians(30.0)
                and self.stores_idx is not None
                and ag.payloads[self.stores_idx].state == PayloadState.OPERATE
            ):
                try:
                    trk_id = target["obj"].id
                    ag.amti_track(
                        trk_id, self.radar_idx,
                        mode=AmtiMode.SINGLE_TARGET_TRACK,
                        illuminate=True,
                        range_scale_m=110000.0,
                    )
                    tid = ag.designate(self.radar_idx, trk_id)
                    if tid:
                        ag.strike(store=self.sarh_store, quantity=1, target=tid, consent=False)
                        self.sarh_shots += 1
                        self.last_shot_s = t
                        self.rail_hold_until_s = t + 1.8
                        est_tof = _clamp(target["range_m"] / 580.0 + 16.0, 18.0, 72.0)
                        self.illuminated_track_id = trk_id
                        self.illuminating_until_s = t + est_tof
                        self.crank_sign = -self.crank_sign
                        sim.log(f"{self.callsign} Fox-1 ({self.sarh_store}) STT-ILLUM at {target['range_m']/1000.0:.1f} km")
                        return
                except Exception:
                    pass

            # 2) Medium-range IR (R-27ET / R-27T) when SARH expended or inside IR lock envelope
            if (
                self.medium_ir_store
                and self.ir_shots < 2
                and (t - self.last_shot_s) >= 8.0
                and 3500.0 <= target["range_m"] <= self.r_ir_launch_m
                and abs(target["ata"]) <= math.radians(30.0)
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
                        ag.strike(store=self.medium_ir_store, quantity=1, target=tid, consent=False)
                        self.ir_shots += 1
                        self.last_shot_s = t
                        sim.log(f"{self.callsign} Fox-2M ({self.medium_ir_store}) at {target['range_m']/1000.0:.1f} km")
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
        return {
            "phase": self.phase,
            "sarh_shots": self.sarh_shots,
            "ir_shots": self.ir_shots,
            "wvr_shots": self.wvr_shots,
        }
