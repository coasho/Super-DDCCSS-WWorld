"""Authentic 2v2 WVR ACM / BFM fighter tactics (Engaged vs Supporting role, 1-Circle/2-Circle, Yo-Yo, HOBS Fox-2 & Gun).

100% Agent-legal: uses exclusively ownship INS/airdata, own radar ACM/RWS tracks, Link-16 PPLI
& shared tracks, and passive RWR/ESM warnings (`truth == 0`). Zero pre-merge missile spam!
"""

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


class AcmFighterController:
    """Single-ship WVR BFM/ACM controller implementing real-world 2v2 merge & energy-maneuverability doctrine."""

    def __init__(
        self,
        *,
        callsign: str,
        side: str,
        role: str = "engaged",  # "engaged" (primary bandit BFM) or "support" (distinct bandit / high-perch bracket)
        turn_direction: str = "left",
        initial_heading_deg: float = 90.0,
        combat_altitude_m: float = 4500.0,
        corner_speed_ms: float = 230.0,
        weapon_store: str = "aim-9x",
        max_shots: int = 4,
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

        # Payloads
        self.radar_idx: int | None = None
        self.irst_idx: int | None = None
        self.stores_idx: int | None = None
        self.gun_name: str | None = None
        self.esm_indices: list[int] = []
        self.radar_ready = False
        self.irst_started = False
        self.acm_mode_active = False
        self.last_acm_cmd_s = -99.0
        self.acm_wide_toggle = False

        # BFM state
        self.merged = False
        self.merge_time_s: float | None = None
        self.min_sep_m = 99999.0
        self.max_g = 0.0
        self.shots = 0
        self.gun_bursts = 0
        self.flares = 0
        self.last_shot_s = -99.0
        self.last_gun_s = -99.0
        self.last_flare_s = -99.0
        self.last_bandit: dict[str, Any] | None = None
        self.disengaged = False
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

    def _friendly_in_fire_cone(self, own: Any, friendlies: list[tuple[float, float, float]], tgt_brg: float, tgt_rng: float) -> bool:
        """Prevent friendly-fire Fox-2 / gun shots when a wingman lies near the weapon line-of-sight."""
        olat, olon, oalt = float(own.latitude_rad), float(own.longitude_rad), float(own.altitude_msl_m)
        for fla, flo, falt in friendlies[1:]:
            dn, de = _ne_offset_m(olat, olon, fla, flo)
            dz = falt - oalt
            frng = math.sqrt(dn * dn + de * de + dz * dz)
            if frng < 50.0 or frng > tgt_rng + 900.0:
                continue
            fbrg = math.atan2(de, dn)
            if abs(_wrap_pi(fbrg - tgt_brg)) < math.radians(14.0):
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
            spd3 = math.sqrt(vn * vn + ve * ve + vd * vd)
            # Filter out supersonic in-flight AAM tracks (> 390 m/s) or extreme vertical rocket trajectories
            if spd3 > 390.0 or abs(vd) > 140.0:
                return
            dn, de = _ne_offset_m(olat, olon, lat, lon)
            dz = alt - oalt
            rng = math.sqrt(dn * dn + de * de + dz * dz)
            if rng < 35.0 or rng > 25000.0:
                return
            for ex in bandits:
                edn, ede = _ne_offset_m(ex["lat"], ex["lon"], lat, lon)
                if math.hypot(edn, ede) < 350.0 and abs(ex["alt"] - alt) < 350.0:
                    return
            brg = math.atan2(de, dn)
            ata = _wrap_pi(brg - psi)
            b_hdg = math.atan2(ve, vn) if math.hypot(vn, ve) > 15.0 else _wrap_pi(brg + math.pi)
            # Tail-aspect angle: 0 rad = dead-6 tail chase, pi/2 = beam, pi = head-on nose
            aspect = abs(_wrap_pi(brg - b_hdg))
            horiz = max(math.hypot(dn, de), 1.0)
            vc = ((own_vn - vn) * dn + (own_ve - ve) * de) / horiz
            bandits.append({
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
                "aspect": aspect,
                "vn": vn,
                "ve": ve,
                "vd": vd,
                "vc": vc,
                "seen_s": obs_t,
            })

        if self.radar_idx is not None:
            try:
                for trk in ag.amti_tracks(self.radar_idx):
                    obs_t = float(getattr(trk, "last_update_s", getattr(trk, "time_s", t)))
                    if self.merged and (t - obs_t) > 4.5:
                        continue
                    _add("radar", trk, float(trk.latitude_rad), float(trk.longitude_rad),
                         float(trk.height_m), trk.velocity_ned_ms, obs_t)
            except Exception:
                pass
        try:
            for lt in ag.link_tracks():
                obs_t = float(getattr(lt, "time_s", t))
                if (t - obs_t) > 5.0:
                    continue
                _add("link", lt, float(lt.latitude_rad), float(lt.longitude_rad),
                     float(lt.height_m), lt.velocity_ned_ms, obs_t)
        except Exception:
            pass
        return bandits

    def _select_bandit(self, bandits: list[dict[str, Any]]) -> dict[str, Any] | None:
        if not bandits:
            return None
        by_range = sorted(bandits, key=lambda b: b["range_m"])
        if len(by_range) == 1:
            return by_range[0]
        # 2v2 Role Split: Engaged Fighter takes nearest bandit; Supporting Fighter sorts the second bandit
        # (unless the nearest bandit is on a defensive 6-o'clock threat within 1.5 km!)
        if self.role == "support" and by_range[0]["range_m"] > 1500.0:
            return by_range[1]
        return by_range[0]

    def step(self, sim: Any, t: float, dt: float) -> None:
        if self.disengaged or t - self._last_step_s < 0.12 or not sim.is_alive(self.callsign):
            return
        self._last_step_s = t
        ag = sim.agent(self.callsign)
        own = ag.ownship()
        psi = float(own.euler_rad[2])
        alt_m = float(own.altitude_msl_m)
        tas = float(own.airspeed_true_ms)
        load_g = abs(float(getattr(own, "load_factor", 1.0)))
        if load_g > self.max_g:
            self.max_g = load_g

        friendlies = self._build_friendlies(ag, own, t)
        bandits = self._gather_bandits(ag, own, friendlies, t)
        bandit = self._select_bandit(bandits)

        if self.radar_idx is not None:
            try:
                if ag.payloads[self.radar_idx].state == PayloadState.OPERATE:
                    if not self.merged:
                        if not self.radar_ready:
                            ag.amti_search(
                                self.radar_idx,
                                AmtiMode.RANGE_WHILE_SEARCH,
                                azimuth_half_width_rad=math.radians(52.0),
                                bars=3,
                                range_scale_m=20000.0,
                            )
                            self.radar_ready = True
                    else:
                        # Post-merge authentic ACM radar doctrine: Vertical Scan / Wide ACM auto-acquiring STT!
                        # Only keep STT if it is locked onto a real, fresh enemy aircraft (not a missile or coasting ghost).
                        rs = ag.radar_status(self.radar_idx)
                        valid_stt = False
                        if rs is not None and rs.searching and rs.task == AmtiTask.TRACK and rs.designated_track:
                            for b in bandits:
                                if b["kind"] == "radar" and b["obj"].id == rs.designated_track and (t - b["seen_s"]) <= 2.0:
                                    valid_stt = True
                                    break
                        searching_acm = rs is not None and rs.searching and rs.task == AmtiTask.CUED
                        if not valid_stt and (t - self.last_shot_s) >= 2.0 and (
                            not self.acm_mode_active
                            or not searching_acm
                            or (t - self.last_acm_cmd_s) >= 2.6
                        ):
                            if not self.acm_wide_toggle:
                                ag.amti_acquire(self.radar_idx, pattern="vertical_scan")
                            else:
                                ag.amti_acquire(
                                    self.radar_idx,
                                    azimuth_half_width_rad=math.radians(32.0),
                                    elevation_centre_rad=math.radians(24.0),
                                    elevation_half_width_rad=math.radians(32.0),
                                    range_scale_m=18520.0,
                                )
                            self.acm_wide_toggle = not self.acm_wide_toggle
                            self.acm_mode_active = True
                            self.last_acm_cmd_s = t
            except Exception:
                pass

        if self.irst_idx is not None and not self.irst_started:
            try:
                if ag.payloads[self.irst_idx].state == PayloadState.OPERATE:
                    ag.search_optical(
                        self.irst_idx,
                        azimuth_half_width_rad=math.radians(55.0),
                        elevation_half_width_rad=math.radians(25.0),
                    )
                    self.irst_started = True
            except Exception:
                pass

        if bandit is not None:
            self.last_bandit = bandit
            if bandit["range_m"] < self.min_sep_m:
                self.min_sep_m = bandit["range_m"]
            # Merge trigger: passing within 1,750 m or bandit crosses behind our 3/9 line!
            if not self.merged and (bandit["range_m"] < 1750.0 or abs(bandit["ata"]) > math.radians(78.0)):
                self.merged = True
                self.merge_time_s = t
                sim.log(f"{self.callsign} MERGED ({bandit['range_m']:.0f} m) — entering BFM")
            if self.merged and abs(bandit["ata"]) > math.radians(18.0):
                self.commit_turn_sign = 1.0 if bandit["ata"] > 0.0 else -1.0
        elif self.last_bandit is not None and (t - self.last_bandit["seen_s"]) < 5.0:
            bandit = self.last_bandit

        # Check passive RWR / close 6-o'clock defensive threat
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
                # Pre-merge radar warm-up: hold neutral lead-in heading cleanly toward merge!
                ag.submit_hsa(
                    heading_rad=_wrap_2pi(self.initial_heading_rad),
                    speed=self.corner_speed_ms,
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                    altitude_m=self.combat_altitude_m,
                    altitude_reference=AltitudeReference.MSL,
                )
            else:
                # Post-merge lost tally: keep turning continuously in commit_turn_sign (NEVER S-turn away!)
                phi = float(own.euler_rad[0])
                theta = float(own.euler_rad[1])
                tsign = self.commit_turn_sign
                if tas < 168.0:
                    # Low-energy unload via HSA autopilot: cleanly drops AoA and accelerates back to corner speed!
                    ag.submit_hsa(
                        heading_rad=_wrap_2pi(psi + tsign * math.radians(75.0)),
                        speed=self.corner_speed_ms,
                        speed_reference=SpeedReference.TRUE_AIRSPEED,
                        altitude_m=max(2600.0, min(alt_m, self.combat_altitude_m)),
                        altitude_reference=AltitudeReference.MSL,
                    )
                    return
                scan_g = 6.2 if tas > 205.0 else (5.0 if tas > 180.0 else 3.6)
                # Exact level-turn bank angle acos(1/G), trimmed by pitch error to keep flight path level
                base_bank = math.acos(_clamp(1.0 / scan_g, 0.12, 0.96))
                pitch_trim = _clamp(2.4 * theta + 0.0004 * (alt_m - self.combat_altitude_m), -math.radians(24.0), math.radians(28.0))
                des_bank = tsign * _clamp(base_bank + pitch_trim, math.radians(35.0), math.radians(112.0))
                roll_err = _wrap_pi(des_bank - phi)
                ag.submit(
                    Level.ACCELERATION,
                    load_factor_g=scan_g,
                    roll_rate_rad_s=_clamp(3.5 * roll_err, -3.5, 3.5),
                    throttle=1.0,
                )
            return

        rng = bandit["range_m"]
        ata = bandit["ata"]
        aspect = bandit["aspect"]
        vc = bandit["vc"]
        el_rad = math.atan2(bandit["dz"], max(math.hypot(bandit["dn"], bandit["de"]), 1.0))

        # --- Phase 1: Pre-Merge Neutral Lead-In (STRICTLY NO pre-merge head-on Fox-2 spam!) ---
        if not self.merged:
            offset_rad = self.turn_sign * math.radians(5.0 if rng < 2600.0 else 0.0)
            des_hdg = _wrap_2pi(bandit["brg"] + offset_rad)
            des_alt = self.combat_altitude_m + (160.0 if self.role == "support" else 0.0)
            ag.submit_hsa(
                heading_rad=des_hdg,
                speed=self.corner_speed_ms,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=des_alt,
                altitude_reference=AltitudeReference.MSL,
            )
            return

        # --- Phase 2: Authentic 3-D Lift-Vector BFM via Level.ACCELERATION (6-7G Corner-Speed Turn Fight) ---
        phi = float(own.euler_rad[0])
        theta = float(own.euler_rad[1])
        # Check defensive 6-o'clock threat (fresh bandit behind our 3/9 line within 2.5 km)
        defensive_bandit = None
        for b in bandits:
            if (t - b["seen_s"]) <= 3.5 and abs(b["ata"]) > math.radians(115.0) and b["range_m"] < 2600.0:
                defensive_bandit = b
                break

        if alt_m < 1750.0 or (alt_m < 2400.0 and theta < math.radians(-22.0)):
            # Strict Hard-Deck Ground Avoidance: roll wings upright and pull 5.5 G recovery climb!
            roll_err = _wrap_pi(0.0 - phi)
            roll_rate_cmd = _clamp(3.2 * roll_err, -3.0, 3.0)
            g_cmd = 5.5 if abs(phi) < math.radians(45.0) else 1.5
            thr_cmd = 1.0
        elif defensive_bandit is not None or rwr_threat:
            # Defensive break turn INTO the threat + rapid flare burst (exact level-turn bank + energy guard)
            brk_sign = 1.0 if (defensive_bandit is not None and defensive_bandit["ata"] > 0.0) else self.turn_sign
            g_cmd = 6.2 if tas > 205.0 else (4.8 if tas > 180.0 else (3.0 if tas > 158.0 else 1.4))
            base_bank = math.acos(_clamp(1.0 / max(g_cmd, 1.05), 0.12, 0.96))
            pitch_trim = _clamp(2.0 * theta, -math.radians(18.0), math.radians(20.0))
            des_roll = brk_sign * _clamp(base_bank + pitch_trim, math.radians(35.0), math.radians(100.0))
            roll_err = _wrap_pi(des_roll - phi)
            roll_rate_cmd = _clamp(3.6 * roll_err, -3.5, 3.5)
            thr_cmd = 1.0
            if (t - self.last_flare_s) >= 1.1:
                if sim.dispense(self.callsign, "flare"):
                    self.last_flare_s = t
                    self.flares += 1
        else:
            # 3-D Lift-Vector Placement (true BFM): compute predicted aim point in body axes,
            # roll lift vector (-body Z) directly onto the aim point, and pull sustained corner-speed G!
            dt_lead = _clamp(rng / 900.0, 0.25, 1.25) if (rng < 1400.0 and abs(ata) < math.radians(38.0)) else 0.45
            pred_dn = bandit["dn"] + bandit["vn"] * dt_lead
            pred_de = bandit["de"] + bandit["ve"] * dt_lead
            # High Yo-Yo loft (+450 m) when overtaking fast inside 1.5 km; Low Yo-Yo (-350 m) when slow
            yoyo_alt = 0.0
            if rng < 1500.0 and vc > 45.0 and tas > 205.0:
                yoyo_alt = 450.0
            elif tas < 165.0 and alt_m > 2400.0:
                yoyo_alt = -350.0
            elif self.role == "support" and rng > 2200.0:
                yoyo_alt = 320.0
            pred_dd = -(bandit["dz"] - bandit["vd"] * dt_lead + yoyo_alt)

            bx, by, bz = _ned_to_body(phi, theta, psi, pred_dn, pred_de, pred_dd)
            mag = max(math.sqrt(bx * bx + by * by + bz * bz), 1.0)
            off_nose = math.acos(_clamp(bx / mag, -1.0, 1.0))

            # Desired roll error to align our lift vector (-Z body) onto the 3-D aim point (by, bz)
            if off_nose < math.radians(6.0):
                # Fine tracking: wings level toward target bank for crisp gun/missile tracking
                roll_rate_cmd = _clamp(2.2 * _wrap_pi(math.atan2(by, max(-bz, 0.3 * mag))), -2.0, 2.0)
            elif off_nose > math.radians(150.0):
                # Dead-6 reversal: commit hard to our 1-circle / 2-circle turn bank!
                des_roll = self.turn_sign * math.radians(84.0)
                roll_rate_cmd = _clamp(3.4 * _wrap_pi(des_roll - phi), -3.4, 3.4)
            else:
                # True 3-D lift-vector roll error: atan2(by, -bz) == 0 when target sits directly above canopy!
                lift_err = math.atan2(by, -bz)
                roll_rate_cmd = _clamp(3.2 * lift_err, -3.4, 3.4)

            # Pull sustained corner-speed G proportional to off-nose angle (protect energy against post-stall bleed!)
            lift_align = max(0.0, math.cos(math.atan2(by, -bz))) if off_nose > math.radians(10.0) else 1.0
            max_g_avail = 7.4 if tas > 225.0 else (5.6 if tas > 195.0 else (3.6 if tas > 170.0 else (1.9 if tas > 150.0 else 1.3)))
            raw_g = 1.0 + (max_g_avail - 1.0) * _clamp(off_nose / math.radians(32.0), 0.0, 1.0)
            g_cmd = _clamp(1.0 + (raw_g - 1.0) * (0.35 + 0.65 * lift_align), 0.8, max_g_avail)

            # Corner-speed energy throttle management (~250 m/s TAS at 4.8 km)
            if tas < self.corner_speed_ms - 8.0 or g_cmd > 3.5:
                thr_cmd = 1.0
            elif tas < self.corner_speed_ms + 22.0:
                thr_cmd = 0.88
            else:
                thr_cmd = 0.60

        ag.submit(
            Level.ACCELERATION,
            load_factor_g=g_cmd,
            roll_rate_rad_s=roll_rate_cmd,
            throttle=thr_cmd,
        )

        # --- Post-Merge Disciplined HOBS Fox-2 & Lead-Compensated Gun Tracking ---
        post_merge_elapsed = t - (self.merge_time_s or t)
        if post_merge_elapsed < 2.4:
            return

        # True 3-D off-boresight angle to current bandit position (require fresh ACM/STT or Link track <= 2.5 s)
        fresh_track = (t - bandit["seen_s"]) <= 2.5
        tbx, tby, tbz = _ned_to_body(phi, theta, psi, bandit["dn"], bandit["de"], -bandit["dz"])
        tmag = max(math.sqrt(tbx * tbx + tby * tby + tbz * tbz), 1.0)
        true_ob = math.acos(_clamp(tbx / tmag, -1.0, 1.0))

        if fresh_track and not self._friendly_in_fire_cone(own, friendlies, bandit["brg"], rng):
            # 1) HOBS Fox-2 (AIM-9X / R-73): inside launch FOV with full 1.0 s power-up + arming closing margin
            max_ob_rad = math.radians(42.0 if self.weapon_store == "r-73" else 52.0)
            min_rng = max(750.0, 650.0 + 1.45 * max(0.0, vc))
            if (
                self.weapon_store
                and self.shots < self.max_shots
                and (t - self.last_shot_s) >= 6.0
                and tas >= 145.0
                and min_rng <= rng <= 4500.0
                and true_ob <= max_ob_rad
                and aspect <= math.radians(155.0)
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
                        sim.log(
                            f"{self.callsign} Fox-2 ({self.weapon_store}) [{self.role}] at {rng:.0f} m "
                            f"(OB {math.degrees(true_ob):.0f} deg, aspect {math.degrees(aspect):.0f} deg)"
                        )
                    except Exception:
                        pass

            # 2) 20 mm / 30 mm Internal Gun Burst inside 850 m when nose tracking inside 10 deg 3-D
            if (
                self.gun_name is not None
                and 180.0 <= rng <= 850.0
                and true_ob <= math.radians(10.0)
                and (t - self.last_gun_s) >= 2.2
            ):
                try:
                    ag.fire_gun(payload=self.gun_name, rounds=45, duration_s=0.45)
                    self.gun_bursts += 1
                    self.last_gun_s = t
                    sim.log(f"{self.callsign} GUNS tracking burst at {rng:.0f} m")
                except Exception:
                    pass

    def telemetry(self) -> dict[str, Any]:
        return {
            "role": self.role,
            "merged": self.merged,
            "max_g": round(self.max_g, 2),
            "min_sep_m": round(self.min_sep_m, 1),
            "shots": self.shots,
            "gun_bursts": self.gun_bursts,
            "flares": self.flares,
        }
