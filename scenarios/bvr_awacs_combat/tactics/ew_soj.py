"""EA-18G Growler stand-off jamming (SOJ) orbit with dynamic threat-azimuth steering."""

from __future__ import annotations

import math
from typing import Any

from fsim.world import AmtiMode, EmitterMode, PayloadState

_EARTH_R = 6371000.0


def _wrap_pi(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


class StandoffJammerController:
    """Legal Agent controller for EA-18G Growler stand-off electronic attack escort."""

    def __init__(
        self,
        *,
        callsign: str,
        orbit_lat_deg: float,
        orbit_lon_deg: float,
        orbit_altitude_m: float = 9800.0,
        orbit_radius_m: float = 12000.0,
        orbit_speed_ms: float = 245.0,
        threat_sector_deg: float = 90.0,
    ) -> None:
        self.callsign = str(callsign)
        self.orbit_lat_deg = float(orbit_lat_deg)
        self.orbit_lon_deg = float(orbit_lon_deg)
        self.orbit_altitude_m = float(orbit_altitude_m)
        self.orbit_radius_m = float(orbit_radius_m)
        self.orbit_speed_ms = float(orbit_speed_ms)
        self.threat_sector_rad = math.radians(float(threat_sector_deg))

        self.radar_idx: int | None = None
        self.jammer_idx: int | None = None
        self.esm_indices: list[int] = []
        self.radar_ready = False
        self.jam_active = False
        self._last_jam_az = 999.0
        self._last_step_s = -1e9
        self._last_cm_s = -99.0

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
                elif p.family == "electronic_attack" and self.jammer_idx is None:
                    self.jammer_idx = p.index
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
        if self.jammer_idx is None:
            for p in ag.payloads:
                if p.family != "esm" and ("jam" in p.name or "jam" in p.card):
                    self.jammer_idx = p.index
                    try:
                        if p.state not in (PayloadState.OPERATE, PayloadState.STARTING):
                            ag.set_payload_state(p.index, PayloadState.OPERATE)
                    except Exception:
                        pass
                    break
        sim.command_orbit(
            self.callsign,
            latitude_deg=self.orbit_lat_deg,
            longitude_deg=self.orbit_lon_deg,
            altitude_m=self.orbit_altitude_m,
            radius_m=self.orbit_radius_m,
            speed_ms=self.orbit_speed_ms,
            clockwise=True,
        )

    def step(self, sim: Any, t: float, dt: float) -> None:
        if t - self._last_step_s < 0.6 or not sim.is_alive(self.callsign):
            return
        self._last_step_s = t
        ag = sim.agent(self.callsign)
        own = ag.ownship()
        psi = float(own.euler_rad[2])

        if self.radar_idx is not None and not self.radar_ready:
            try:
                if ag.payloads[self.radar_idx].state == PayloadState.OPERATE:
                    ag.amti_search(
                        self.radar_idx,
                        AmtiMode.RANGE_WHILE_SEARCH,
                        azimuth_half_width_rad=math.radians(50.0),
                        bars=4,
                        range_scale_m=180000.0,
                    )
                    self.radar_ready = True
            except Exception:
                pass

        # Steer stand-off jamming beam dynamically toward enemy ESM / Link-16 threat centroid
        jam_world_brg = self.threat_sector_rad
        lock_warning = False
        for e_idx in self.esm_indices:
            try:
                for c in ag.contacts(e_idx):
                    if c.mode in (EmitterMode.TRACK, EmitterMode.MISSILE, EmitterMode.ILLUMINATE) or bool(c.warning):
                        lock_warning = True
                        jam_world_brg = _wrap_pi(psi + float(c.azimuth_rad))
                        break
            except Exception:
                pass

        if not lock_warning:
            # Estimate threat centroid from Link-16 hostile tracks (excluding friendly PPLI)
            try:
                c_lat = max(math.cos(float(own.latitude_rad)), 1e-6)
                sum_dn, sum_de, n_t = 0.0, 0.0, 0
                for lt in ag.link_tracks():
                    dn = (float(lt.latitude_rad) - float(own.latitude_rad)) * _EARTH_R
                    de = (float(lt.longitude_rad) - float(own.longitude_rad)) * _EARTH_R * c_lat
                    if de > 5000.0:  # Eastward hostile package relative to Growler SOJ track
                        sum_dn += dn
                        sum_de += de
                        n_t += 1
                if n_t > 0:
                    jam_world_brg = math.atan2(sum_de / n_t, sum_dn / n_t)
            except Exception:
                pass

        if self.jammer_idx is not None:
            try:
                if ag.payloads[self.jammer_idx].state == PayloadState.OPERATE:
                    rel_az = max(-math.radians(75.0), min(math.radians(75.0), _wrap_pi(jam_world_brg - psi)))
                    if (not self.jam_active) or abs(rel_az - self._last_jam_az) > math.radians(10.0):
                        ag.jam(self.jammer_idx, azimuth_centre_rad=rel_az, azimuth_half_width_rad=math.radians(38.0))
                        self._last_jam_az = rel_az
                        if not self.jam_active:
                            self.jam_active = True
                            sim.log(f"{self.callsign} ALQ-99 stand-off jamming active toward threat sector")
            except Exception:
                pass

        if lock_warning and (t - self._last_cm_s) >= 2.5:
            if sim.dispense(self.callsign, "chaff"):
                self._last_cm_s = t
