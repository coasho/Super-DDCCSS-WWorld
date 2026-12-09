"""Isolated WVR IR/IIR flare-ECCM & HOBS test lane controller (100% Agent-legal)."""

from __future__ import annotations

import math
from typing import Any

from fsim.world import AltitudeReference, AmtiMode, PayloadState, SpeedReference

EARTH_R = 6371008.8


def offset_deg(lat_deg: float, lon_deg: float, north_m: float, east_m: float) -> tuple[float, float]:
    dlat = math.degrees(north_m / EARTH_R)
    dlon = math.degrees(east_m / (EARTH_R * max(math.cos(math.radians(lat_deg)), 1e-6)))
    return lat_deg + dlat, lon_deg + dlon


class WvrIrLane:
    def __init__(
        self,
        *,
        lane_id: int,
        label: str,
        shooter: str,
        target: str,
        store: str,
        alt_m: float,
        shooter_hdg_deg: float,
        target_hdg_deg: float,
        shooter_spd_ms: float,
        target_spd_ms: float,
        evade_and_flare: bool = True,
    ) -> None:
        self.lane_id = lane_id
        self.label = label
        self.shooter = shooter
        self.target = target
        self.store = store
        self.alt_m = alt_m
        self.shooter_hdg_deg = shooter_hdg_deg
        self.target_hdg_deg = target_hdg_deg
        self.shooter_spd_ms = shooter_spd_ms
        self.target_spd_ms = target_spd_ms
        self.evade_and_flare = evade_and_flare

        self.radar_idx: int | None = None
        self.stores_idx: int | None = None
        self.radar_ready = False
        self.fired = False
        self.fire_cmd_s = -1.0
        self.evading = False
        self.last_flare_s = -99.0
        self.flare_salvos = 0
        self._last_step_s = -1e9

    def start(self, sim: Any) -> None:
        sh = sim.agent(self.shooter)
        tg = sim.agent(self.target)
        sh.submit_hsa(
            heading_rad=math.radians(self.shooter_hdg_deg % 360.0),
            speed=self.shooter_spd_ms,
            speed_reference=SpeedReference.TRUE_AIRSPEED,
            altitude_m=self.alt_m,
            altitude_reference=AltitudeReference.MSL,
        )
        tg.submit_hsa(
            heading_rad=math.radians(self.target_hdg_deg % 360.0),
            speed=self.target_spd_ms,
            speed_reference=SpeedReference.TRUE_AIRSPEED,
            altitude_m=self.alt_m,
            altitude_reference=AltitudeReference.MSL,
        )
        for p in sh.payloads:
            try:
                if p.family == "air_radar" and self.radar_idx is None:
                    self.radar_idx = p.index
                    sh.set_payload_state(p.index, PayloadState.OPERATE)
                elif p.family == "store_station" and self.stores_idx is None:
                    self.stores_idx = p.index
                    sh.set_payload_state(p.index, PayloadState.OPERATE)
            except Exception:
                pass
        for p in tg.payloads:
            try:
                if p.family == "countermeasures":
                    tg.set_payload_state(p.index, PayloadState.OPERATE)
            except Exception:
                pass

    def step(self, sim: Any, t: float) -> None:
        if t - self._last_step_s < 0.15:
            return
        self._last_step_s = t

        if sim.is_alive(self.shooter):
            sh = sim.agent(self.shooter)
            ridx, sidx = self.radar_idx, self.stores_idx
            if ridx is not None and not self.radar_ready:
                if sh.payloads[ridx].state == PayloadState.OPERATE:
                    az_off = math.radians(90.0 - self.shooter_hdg_deg)
                    sh.amti_search(
                        ridx,
                        AmtiMode.TRACK_WHILE_SCAN,
                        azimuth_centre_rad=az_off,
                        azimuth_half_width_rad=math.radians(42.0),
                        bars=2,
                        range_scale_m=22000.0,
                    )
                    self.radar_ready = True

            stores_ok = sidx is not None and sh.payloads[sidx].state == PayloadState.OPERATE
            if not self.fired and stores_ok and t >= 3.2:
                tid = 0
                if ridx is not None and self.radar_ready:
                    own = sh.ownship()
                    olat, olon = float(own.latitude_rad), float(own.longitude_rad)
                    best_trk = None
                    best_d = 1e12
                    for trk in sh.amti_tracks(ridx):
                        dn = (float(trk.latitude_rad) - olat) * EARTH_R
                        de = (float(trk.longitude_rad) - olon) * EARTH_R * max(math.cos(olat), 1e-6)
                        d = math.hypot(dn, de)
                        if 500.0 < d < 7500.0 and d < best_d:
                            best_d = d
                            best_trk = trk
                    if best_trk is not None:
                        tid = int(sh.designate(ridx, int(best_trk.id)))
                if tid or (abs(self.shooter_hdg_deg - 90.0) < 5.0 and t >= 5.5):
                    try:
                        sh.strike(store=self.store, quantity=1, target=tid, consent=False)
                        self.fired = True
                        self.fire_cmd_s = t
                        hobs = abs(self.shooter_hdg_deg - 90.0)
                        sim.log(
                            f"[航道{self.lane_id}] {self.shooter} 发射 {self.store.upper()} Fox-2 "
                            f"(离轴角 {hobs:.0f}°, {'目标大机动+热焰弹' if self.evade_and_flare else '大离轴追踪'})"
                        )
                    except Exception:
                        pass

        if sim.is_alive(self.target) and self.fired and self.evade_and_flare and (t - self.fire_cmd_s) >= 1.4:
            tg = sim.agent(self.target)
            if not self.evading:
                self.evading = True
                tg.submit_hsa(
                    heading_rad=math.radians((self.target_hdg_deg + 110.0) % 360.0),
                    speed=self.target_spd_ms,
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                    altitude_m=self.alt_m - 650.0,
                    altitude_reference=AltitudeReference.MSL,
                )
            if self.flare_salvos < 10 and (t - self.last_flare_s) >= 0.70:
                if sim.dispense(self.target, "flare"):
                    self.last_flare_s = t
                    self.flare_salvos += 1
