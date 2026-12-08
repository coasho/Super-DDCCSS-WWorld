"""Multi-generation randomized WVR IR ACM/BFM controller (100% Agent-legal, ACM Vertical Scan + Wide ACM)."""

from __future__ import annotations

import math
from typing import Any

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


def _ned_to_body(phi: float, theta: float, psi: float, vn: float, ve: float, vd: float) -> tuple[float, float, float]:
    cp, sp = math.cos(phi), math.sin(phi)
    ct, st = math.cos(theta), math.sin(theta)
    cy, sy = math.cos(psi), math.sin(psi)
    x1 = cy * vn + sy * ve
    y1 = -sy * vn + cy * ve
    bx = ct * x1 - st * vd
    bz1 = st * x1 + ct * vd
    by = cp * y1 + sp * bz1
    bz = -sp * y1 + cp * bz1
    return bx, by, bz


class MultiGenWvrController:
    """Randomized-geometry WVR ACM controller supporting all 10 short/medium IR missiles (HOBS & classic rear/all-aspect)."""

    # Authentic launch off-boresight envelopes per missile generation
    MAX_OB_DEG = {
        "aim-9x": 55.0, "iris-t": 55.0, "asraam": 55.0, "pl-10": 55.0, "mica-ir": 48.0,
        "r-73": 45.0, "pl-8": 38.0, "magic-2": 32.0, "aim-9m": 28.0, "r-60m": 24.0,
    }

    def __init__(
        self,
        *,
        callsign: str,
        side: str,
        role: str = "engaged",
        turn_direction: str = "left",
        initial_heading_deg: float = 90.0,
        combat_altitude_m: float = 4500.0,
        corner_speed_ms: float = 235.0,
        weapon_store: str = "aim-9x",
        max_shots: int = 2,
        flare_interval_s: float = 1.2,
        start_merged: bool = False,
    ) -> None:
        self.callsign = str(callsign)
        self.side = str(side)
        self.role = str(role)
        self.turn_sign = -1.0 if str(turn_direction).lower() == "left" else 1.0
        self.commit_turn_sign = self.turn_sign
        self.initial_heading_rad = math.radians(float(initial_heading_deg))
        self.combat_altitude_m = float(combat_altitude_m)
        self.corner_speed_ms = float(corner_speed_ms)
        self.weapon_store = str(weapon_store)
        self.max_shots = int(max_shots)
        self.flare_interval_s = float(flare_interval_s)

        self.radar_idx: int | None = None
        self.irst_idx: int | None = None
        self.stores_idx: int | None = None
        self.esm_indices: list[int] = []
        self.radar_ready = False
        self.irst_started = False
        self.acm_mode_active = False
        self.last_acm_cmd_s = -99.0
        self.acm_wide_toggle = False

        self.merged = bool(start_merged)
        self.merge_time_s: float | None = 0.0 if start_merged else None
        self.max_g = 0.0
        self.shots = 0
        self.flares = 0
        self.last_shot_s = -99.0
        self.last_flare_s = -99.0
        self.last_bandit: dict[str, Any] | None = None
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
                elif p.family == "passive_optical" and self.irst_idx is None:
                    self.irst_idx = p.index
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
            heading_rad=_wrap_2pi(self.initial_heading_rad),
            speed=self.corner_speed_ms,
            speed_reference=SpeedReference.TRUE_AIRSPEED,
            altitude_m=self.combat_altitude_m,
            altitude_reference=AltitudeReference.MSL,
        )

    def _build_friendlies(self, ag: Any, own: Any, t: float) -> list[tuple[float, float, float]]:
        pts = [(float(own.latitude_rad), float(own.longitude_rad), float(own.altitude_msl_m))]
        for peer in ag.peers():
            if not getattr(peer, "has_position", False):
                continue
            dt_p = _clamp(t - float(peer.time_s), 0.0, 3.0)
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

    def _friendly_in_cone(self, own: Any, friendlies: list[tuple[float, float, float]], tgt_brg: float, tgt_rng: float) -> bool:
        olat, olon, oalt = float(own.latitude_rad), float(own.longitude_rad), float(own.altitude_msl_m)
        for fla, flo, falt in friendlies[1:]:
            dn, de = _ne_offset_m(olat, olon, fla, flo)
            frng = math.sqrt(dn * dn + de * de + (falt - oalt) ** 2)
            if 50.0 < frng <= tgt_rng + 900.0 and abs(_wrap_pi(math.atan2(de, dn) - tgt_brg)) < math.radians(14.0):
                return True
        return False

    def _gather_bandits(self, ag: Any, own: Any, friendlies: list[tuple[float, float, float]], t: float) -> list[dict[str, Any]]:
        psi = float(own.euler_rad[2])
        olat, olon, oalt = float(own.latitude_rad), float(own.longitude_rad), float(own.altitude_msl_m)
        own_vn, own_ve = float(own.velocity_ned_ms[0]), float(own.velocity_ned_ms[1])
        bandits: list[dict[str, Any]] = []

        def _add(kind: str, obj: Any, lat: float, lon: float, alt: float, vel: Any, obs_t: float) -> None:
            if self._near_friendly(lat, lon, alt, friendlies, 380.0):
                return
            vn = float(vel[0]) if vel is not None else 0.0
            ve = float(vel[1]) if vel is not None else 0.0
            vd = float(vel[2]) if vel is not None else 0.0
            if math.sqrt(vn * vn + ve * ve + vd * vd) > 395.0 or abs(vd) > 140.0:
                return
            dn, de = _ne_offset_m(olat, olon, lat, lon)
            dz = alt - oalt
            rng = math.sqrt(dn * dn + de * de + dz * dz)
            if rng < 40.0 or rng > 25000.0:
                return
            for ex in bandits:
                edn, ede = _ne_offset_m(ex["lat"], ex["lon"], lat, lon)
                if math.hypot(edn, ede) < 350.0 and abs(ex["alt"] - alt) < 350.0:
                    return
            brg = math.atan2(de, dn)
            ata = _wrap_pi(brg - psi)
            b_hdg = math.atan2(ve, vn) if math.hypot(vn, ve) > 15.0 else _wrap_pi(brg + math.pi)
            aspect = abs(_wrap_pi(brg - b_hdg))
            horiz = max(math.hypot(dn, de), 1.0)
            vc = ((own_vn - vn) * dn + (own_ve - ve) * de) / horiz
            bandits.append({
                "kind": kind, "obj": obj, "lat": lat, "lon": lon, "alt": alt,
                "dn": dn, "de": de, "dz": dz, "range_m": rng, "brg": brg, "ata": ata,
                "aspect": aspect, "vn": vn, "ve": ve, "vd": vd, "vc": vc, "seen_s": obs_t,
            })

        if self.radar_idx is not None:
            try:
                for trk in ag.amti_tracks(self.radar_idx):
                    obs_t = float(getattr(trk, "last_update_s", getattr(trk, "time_s", t)))
                    if self.merged and (t - obs_t) > 4.5:
                        continue
                    _add("radar", trk, float(trk.latitude_rad), float(trk.longitude_rad), float(trk.height_m), trk.velocity_ned_ms, obs_t)
            except Exception:
                pass
        try:
            for lt in ag.link_tracks():
                obs_t = float(getattr(lt, "time_s", t))
                if (t - obs_t) > 5.0:
                    continue
                _add("link", lt, float(lt.latitude_rad), float(lt.longitude_rad), float(lt.height_m), lt.velocity_ned_ms, obs_t)
        except Exception:
            pass
        return bandits

    def step(self, sim: Any, t: float, dt: float) -> None:
        if t - self._last_step_s < 0.12 or not sim.is_alive(self.callsign):
            return
        self._last_step_s = t
        ag = sim.agent(self.callsign)
        own = ag.ownship()
        phi, theta, psi = float(own.euler_rad[0]), float(own.euler_rad[1]), float(own.euler_rad[2])
        alt_m = float(own.altitude_msl_m)
        tas = float(own.airspeed_true_ms)
        self.max_g = max(self.max_g, abs(float(getattr(own, "load_factor", 1.0))))

        friendlies = self._build_friendlies(ag, own, t)
        bandits = self._gather_bandits(ag, own, friendlies, t)
        by_rng = sorted(bandits, key=lambda b: b["range_m"])
        bandit = by_rng[1] if (len(by_rng) > 1 and self.role == "support" and by_rng[0]["range_m"] > 1500.0) else (by_rng[0] if by_rng else None)

        if self.radar_idx is not None:
            try:
                if ag.payloads[self.radar_idx].state == PayloadState.OPERATE:
                    if not self.merged:
                        if not self.radar_ready:
                            ag.amti_search(self.radar_idx, AmtiMode.RANGE_WHILE_SEARCH, azimuth_half_width_rad=math.radians(54.0), bars=3, range_scale_m=22000.0)
                            self.radar_ready = True
                    else:
                        rs = ag.radar_status(self.radar_idx)
                        valid_stt = False
                        if rs is not None and rs.searching and rs.task == AmtiTask.TRACK and rs.designated_track:
                            for b in bandits:
                                if b["kind"] == "radar" and b["obj"].id == rs.designated_track and (t - b["seen_s"]) <= 2.0:
                                    valid_stt = True
                                    break
                        searching_acm = rs is not None and rs.searching and rs.task == AmtiTask.CUED
                        if not valid_stt and (t - self.last_shot_s) >= 2.0 and (not self.acm_mode_active or not searching_acm or (t - self.last_acm_cmd_s) >= 2.6):
                            if not self.acm_wide_toggle:
                                ag.amti_acquire(self.radar_idx, pattern="vertical_scan")
                            else:
                                ag.amti_acquire(self.radar_idx, azimuth_half_width_rad=math.radians(32.0), elevation_centre_rad=math.radians(24.0), elevation_half_width_rad=math.radians(32.0), range_scale_m=18520.0)
                            self.acm_wide_toggle = not self.acm_wide_toggle
                            self.acm_mode_active = True
                            self.last_acm_cmd_s = t
            except Exception:
                pass

        if self.irst_idx is not None and not self.irst_started:
            try:
                if ag.payloads[self.irst_idx].state == PayloadState.OPERATE:
                    ag.search_optical(self.irst_idx, azimuth_half_width_rad=math.radians(55.0), elevation_half_width_rad=math.radians(25.0))
                    self.irst_started = True
            except Exception:
                pass

        if bandit is not None:
            self.last_bandit = bandit
            if not self.merged and (bandit["range_m"] < 1800.0 or abs(bandit["ata"]) > math.radians(78.0)):
                self.merged = True
                self.merge_time_s = t
            if self.merged and abs(bandit["ata"]) > math.radians(18.0):
                self.commit_turn_sign = 1.0 if bandit["ata"] > 0.0 else -1.0
        elif self.last_bandit is not None and (t - self.last_bandit["seen_s"]) < 4.5:
            bandit = self.last_bandit

        rwr_threat = False
        for e_idx in self.esm_indices:
            try:
                for c in ag.contacts(e_idx):
                    if c.mode in (EmitterMode.MISSILE, EmitterMode.TRACK) or bool(c.warning):
                        rwr_threat = True
                        break
            except Exception:
                pass

        if bandit is None:
            if not self.merged:
                ag.submit_hsa(heading_rad=_wrap_2pi(self.initial_heading_rad), speed=self.corner_speed_ms, speed_reference=SpeedReference.TRUE_AIRSPEED, altitude_m=self.combat_altitude_m, altitude_reference=AltitudeReference.MSL)
                return
            tsign = self.commit_turn_sign
            if tas < 168.0 or alt_m < 1400.0:
                ag.submit_hsa(heading_rad=_wrap_2pi(psi + tsign * math.radians(75.0)), speed=self.corner_speed_ms, speed_reference=SpeedReference.TRUE_AIRSPEED, altitude_m=max(2200.0, self.combat_altitude_m), altitude_reference=AltitudeReference.MSL)
                return
            scan_g = 6.0 if tas > 205.0 else (4.8 if tas > 180.0 else 3.4)
            base_bank = math.acos(_clamp(1.0 / scan_g, 0.12, 0.96))
            pitch_trim = _clamp(2.4 * theta + 0.0004 * (alt_m - self.combat_altitude_m), -math.radians(24.0), math.radians(28.0))
            des_bank = tsign * _clamp(base_bank + pitch_trim, math.radians(35.0), math.radians(110.0))
            ag.submit(Level.ACCELERATION, load_factor_g=scan_g, roll_rate_rad_s=_clamp(3.4 * _wrap_pi(des_bank - phi), -3.4, 3.4), throttle=1.0)
            return

        if not self.merged:
            ag.submit_hsa(heading_rad=_wrap_2pi(bandit["brg"]), speed=self.corner_speed_ms, speed_reference=SpeedReference.TRUE_AIRSPEED, altitude_m=self.combat_altitude_m, altitude_reference=AltitudeReference.MSL)
            return

        defensive_bandit = next((b for b in bandits if (t - b["seen_s"]) <= 3.5 and abs(b["ata"]) > math.radians(115.0) and b["range_m"] < 2600.0), None)
        if alt_m < 1300.0 or (alt_m < 1900.0 and theta < math.radians(-20.0)):
            roll_rate_cmd = _clamp(3.2 * _wrap_pi(0.0 - phi), -3.0, 3.0)
            g_cmd = 5.5 if abs(phi) < math.radians(45.0) else 1.5
            thr_cmd = 1.0
        elif defensive_bandit is not None or rwr_threat:
            brk_sign = 1.0 if (defensive_bandit is not None and defensive_bandit["ata"] > 0.0) else self.commit_turn_sign
            g_cmd = 6.2 if tas > 205.0 else (4.8 if tas > 180.0 else (2.8 if tas > 158.0 else 1.4))
            base_bank = math.acos(_clamp(1.0 / max(g_cmd, 1.05), 0.12, 0.96))
            des_roll = brk_sign * _clamp(base_bank + _clamp(2.0 * theta, -0.32, 0.35), 0.6, 1.75)
            roll_rate_cmd = _clamp(3.5 * _wrap_pi(des_roll - phi), -3.5, 3.5)
            thr_cmd = 1.0
            if (t - self.last_flare_s) >= self.flare_interval_s:
                if sim.dispense(self.callsign, "flare"):
                    self.last_flare_s = t
                    self.flares += 1
        else:
            dt_lead = 0.45
            pred_dn = bandit["dn"] + bandit["vn"] * dt_lead
            pred_de = bandit["de"] + bandit["ve"] * dt_lead
            pred_dd = -(bandit["dz"] - bandit["vd"] * dt_lead)
            bx, by, bz = _ned_to_body(phi, theta, psi, pred_dn, pred_de, pred_dd)
            mag = max(math.sqrt(bx * bx + by * by + bz * bz), 1.0)
            off_nose = math.acos(_clamp(bx / mag, -1.0, 1.0))
            if off_nose < math.radians(6.0):
                roll_rate_cmd = _clamp(2.2 * _wrap_pi(math.atan2(by, max(-bz, 0.3 * mag))), -2.0, 2.0)
            elif off_nose > math.radians(150.0):
                roll_rate_cmd = _clamp(3.4 * _wrap_pi(self.commit_turn_sign * math.radians(82.0) - phi), -3.4, 3.4)
            else:
                roll_rate_cmd = _clamp(3.2 * math.atan2(by, -bz), -3.4, 3.4)
            lift_align = max(0.0, math.cos(math.atan2(by, -bz))) if off_nose > math.radians(10.0) else 1.0
            max_g_avail = 7.2 if tas > 225.0 else (5.4 if tas > 195.0 else (3.5 if tas > 170.0 else (1.8 if tas > 150.0 else 1.3)))
            raw_g = 1.0 + (max_g_avail - 1.0) * _clamp(off_nose / math.radians(32.0), 0.0, 1.0)
            g_cmd = _clamp(1.0 + (raw_g - 1.0) * (0.35 + 0.65 * lift_align), 0.8, max_g_avail)
            thr_cmd = 1.0 if (tas < self.corner_speed_ms - 8.0 or g_cmd > 3.5) else 0.88

        ag.submit(Level.ACCELERATION, load_factor_g=g_cmd, roll_rate_rad_s=roll_rate_cmd, throttle=thr_cmd)

        post_merge_elapsed = t - (self.merge_time_s or t)
        if post_merge_elapsed < 0.8:
            return
        fresh_track = (t - bandit["seen_s"]) <= 2.5
        tbx, tby, tbz = _ned_to_body(phi, theta, psi, bandit["dn"], bandit["de"], -bandit["dz"])
        tmag = max(math.sqrt(tbx * tbx + tby * tby + tbz * tbz), 1.0)
        true_ob = math.acos(_clamp(tbx / tmag, -1.0, 1.0))
        rng = bandit["range_m"]
        max_ob = math.radians(self.MAX_OB_DEG.get(self.weapon_store, 40.0))
        min_rng = max(680.0, 480.0 + 1.0 * max(0.0, bandit["vc"]))
        max_rng = 7500.0 if self.weapon_store in ("mica-ir", "asraam", "iris-t", "pl-10") else 4800.0

        if (
            fresh_track
            and not self._friendly_in_cone(own, friendlies, bandit["brg"], rng)
            and self.weapon_store
            and self.shots < self.max_shots
            and (t - self.last_shot_s) >= 6.0
            and tas >= 145.0
            and min_rng <= rng <= max_rng
            and true_ob <= max_ob
            and bandit["aspect"] <= math.radians(155.0)
            and self.stores_idx is not None
            and ag.payloads[self.stores_idx].state == PayloadState.OPERATE
        ):
            tid = 0
            try:
                if bandit["kind"] == "radar" and self.radar_idx is not None:
                    tid = ag.designate(self.radar_idx, bandit["obj"].id)
                else:
                    lt = bandit["obj"]
                    tid = ag.designate_link(lt.source, lt.payload, lt.track)
            except Exception:
                tid = 0
            if tid:
                try:
                    ag.strike(store=self.weapon_store, quantity=1, target=tid, consent=False)
                    self.shots += 1
                    self.last_shot_s = t
                    sim.log(f"{self.callsign} Fox-2 ({self.weapon_store}) at {rng:.0f} m (OB {math.degrees(true_ob):.0f} deg)")
                except Exception:
                    pass

    def telemetry(self) -> dict[str, Any]:
        return {"weapon": self.weapon_store, "merged": self.merged, "max_g": round(self.max_g, 2), "shots": self.shots, "flares": self.flares}
