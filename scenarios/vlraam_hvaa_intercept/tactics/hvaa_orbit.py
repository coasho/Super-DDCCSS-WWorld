"""HVAA orbit & defensive break controller for VLRAAM intercept scenarios (E-3G / E-7A / KC-46A)."""

from __future__ import annotations

import math
from typing import Any

from fsim.world import AltitudeReference, AmtiMode, EmitterMode, PayloadState, SpeedReference

_EARTH_R = 6371000.0


def _wrap_2pi(rad: float) -> float:
    return rad % (2.0 * math.pi)


class HvaaOrbitController:
    """High-value airborne asset running racetrack surveillance orbit and retrograding on RWR threat."""

    def __init__(
        self,
        *,
        callsign: str,
        orbit_lat_deg: float,
        orbit_lon_deg: float,
        orbit_altitude_m: float = 10200.0,
        orbit_speed_ms: float = 215.0,
        orbit_radius_m: float = 22000.0,
    ) -> None:
        self.callsign = str(callsign)
        self.orbit_lat = math.radians(float(orbit_lat_deg))
        self.orbit_lon = math.radians(float(orbit_lon_deg))
        self.orbit_altitude_m = float(orbit_altitude_m)
        self.orbit_speed_ms = float(orbit_speed_ms)
        self.orbit_radius_m = float(orbit_radius_m)
        self.radar_idx: int | None = None
        self.esm_indices: list[int] = []
        self.radar_ready = False
        self.evading = False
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
            heading_rad=0.0,
            speed=self.orbit_speed_ms,
            speed_reference=SpeedReference.TRUE_AIRSPEED,
            altitude_m=self.orbit_altitude_m,
            altitude_reference=AltitudeReference.MSL,
        )

    def step(self, sim: Any, t: float, dt: float) -> None:
        if t - self._last_step_s < 0.8 or not sim.is_alive(self.callsign):
            return
        self._last_step_s = t
        ag = sim.agent(self.callsign)
        own = ag.ownship()

        if self.radar_idx is not None and not self.radar_ready:
            try:
                if ag.payloads[self.radar_idx].state == PayloadState.OPERATE:
                    ag.amti_search(
                        self.radar_idx,
                        AmtiMode.SURVEILLANCE,
                        azimuth_half_width_rad=math.pi,
                        bars=2,
                        range_scale_m=380000.0,
                    )
                    self.radar_ready = True
            except Exception:
                pass

        warn = False
        for e_idx in self.esm_indices:
            try:
                for c in ag.contacts(e_idx):
                    if c.mode == EmitterMode.MISSILE or bool(c.warning):
                        warn = True
                        break
            except Exception:
                pass

        if warn:
            self.evading = True
            ag.submit_hsa(
                heading_rad=math.radians(270.0),
                speed=self.orbit_speed_ms + 25.0,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=max(7200.0, self.orbit_altitude_m - 1500.0),
                altitude_reference=AltitudeReference.MSL,
            )
            if (t - self._last_cm_s) >= 2.0:
                if sim.dispense(self.callsign, "chaff"):
                    self._last_cm_s = t
            return

        # Smooth circular orbit around center point
        dn = (float(own.latitude_rad) - self.orbit_lat) * _EARTH_R
        de = (float(own.longitude_rad) - self.orbit_lon) * _EARTH_R * max(math.cos(self.orbit_lat), 1e-6)
        r = max(math.hypot(dn, de), 1.0)
        radial_brg = math.atan2(de, dn)
        tangent = radial_brg + 0.5 * math.pi
        corr = max(-0.5, min(0.5, (r - self.orbit_radius_m) / max(self.orbit_radius_m, 1000.0)))
        hdg = _wrap_2pi(tangent + corr)
        ag.submit_hsa(
            heading_rad=hdg,
            speed=self.orbit_speed_ms,
            speed_reference=SpeedReference.TRUE_AIRSPEED,
            altitude_m=self.orbit_altitude_m,
            altitude_reference=AltitudeReference.MSL,
        )
