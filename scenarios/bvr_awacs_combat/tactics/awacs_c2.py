"""E-3G AWACS rotodome surveillance orbit, Link-16 picture, and C2 QB controller."""

from __future__ import annotations

from typing import Any

from fsim.world import AmtiMode, PayloadState


class AwacsC2Controller:
    """Legal Agent controller for an airborne early-warning & C2 platform (E-3G)."""

    def __init__(
        self,
        *,
        callsign: str,
        orbit_lat_deg: float,
        orbit_lon_deg: float,
        orbit_altitude_m: float = 10200.0,
        orbit_radius_m: float = 18000.0,
        orbit_speed_ms: float = 215.0,
    ) -> None:
        self.callsign = str(callsign)
        self.orbit_lat_deg = float(orbit_lat_deg)
        self.orbit_lon_deg = float(orbit_lon_deg)
        self.orbit_altitude_m = float(orbit_altitude_m)
        self.orbit_radius_m = float(orbit_radius_m)
        self.orbit_speed_ms = float(orbit_speed_ms)
        self.radar_idx: int | None = None
        self.radar_searching = False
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
                elif p.family in ("esm", "comm_relay") or "relay" in p.name or "relay" in p.card:
                    if p.state not in (PayloadState.OPERATE, PayloadState.STARTING):
                        ag.set_payload_state(p.index, PayloadState.OPERATE)
            except Exception:
                pass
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
        if t - self._last_step_s < 0.5 or not sim.is_alive(self.callsign):
            return
        self._last_step_s = t
        ag = sim.agent(self.callsign)
        if self.radar_idx is not None and not self.radar_searching:
            try:
                if ag.payloads[self.radar_idx].state == PayloadState.OPERATE:
                    ag.amti_search(self.radar_idx, AmtiMode.SURVEILLANCE, range_scale_m=320000.0)
                    self.radar_searching = True
                    sim.log(f"{self.callsign} AWACS AN/APY-2 surveillance radar active (320 km)")
            except Exception:
                pass
