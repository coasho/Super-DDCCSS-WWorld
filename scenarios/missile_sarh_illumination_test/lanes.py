"""Isolated SARH (Fox-1) STT continuous-illumination test lane controller (100% Agent-legal)."""

from __future__ import annotations

import math
from typing import Any

from fsim.world import AltitudeReference, AmtiMode, PayloadState, SpeedReference

EARTH_R = 6371008.8


def offset_deg(lat_deg: float, lon_deg: float, north_m: float, east_m: float) -> tuple[float, float]:
    dlat = math.degrees(north_m / EARTH_R)
    dlon = math.degrees(east_m / (EARTH_R * max(math.cos(math.radians(lat_deg)), 1e-6)))
    return lat_deg + dlat, lon_deg + dlon


class SarhTestLane:
    def __init__(
        self,
        *,
        lane_id: int,
        label: str,
        shooter: str,
        target: str,
        store: str,
        range_km: float,
        alt_m: float,
        shooter_spd_ms: float,
        target_spd_ms: float,
        drop_illumination: bool = False,
        f_pole_deg: float = 0.0,
        target_turn_deg: float = 30.0,
    ) -> None:
        self.lane_id = lane_id
        self.label = label
        self.shooter = shooter
        self.target = target
        self.store = store
        self.range_km = range_km
        self.alt_m = alt_m
        self.shooter_spd_ms = shooter_spd_ms
        self.target_spd_ms = target_spd_ms
        self.drop_illumination = drop_illumination
        self.f_pole_deg = f_pole_deg
        self.target_turn_deg = target_turn_deg

        self.radar_idx: int | None = None
        self.stores_idx: int | None = None
        self.radar_ready = False
        self.stt_locked_id = 0
        self.fired = False
        self.fire_cmd_s = -1.0
        self.illum_dropped = False
        self.target_turned = False
        self._last_step_s = -1e9

    def start(self, sim: Any) -> None:
        sh = sim.agent(self.shooter)
        tg = sim.agent(self.target)
        sh.submit_hsa(
            heading_rad=math.radians(90.0),
            speed=self.shooter_spd_ms,
            speed_reference=SpeedReference.TRUE_AIRSPEED,
            altitude_m=self.alt_m,
            altitude_reference=AltitudeReference.MSL,
        )
        tg.submit_hsa(
            heading_rad=math.radians(270.0),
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

    def step(self, sim: Any, t: float) -> None:
        if t - self._last_step_s < 0.25:
            return
        self._last_step_s = t

        if sim.is_alive(self.target) and self.fired and not self.target_turned and (t - self.fire_cmd_s) >= 3.5:
            self.target_turned = True
            tg = sim.agent(self.target)
            tg.submit_hsa(
                heading_rad=math.radians((270.0 + self.target_turn_deg) % 360.0),
                speed=self.target_spd_ms,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=self.alt_m - 400.0,
                altitude_reference=AltitudeReference.MSL,
            )

        if not sim.is_alive(self.shooter):
            return
        sh = sim.agent(self.shooter)
        ridx, sidx = self.radar_idx, self.stores_idx

        if ridx is not None and not self.radar_ready:
            if sh.payloads[ridx].state == PayloadState.OPERATE:
                sh.amti_search(
                    ridx,
                    AmtiMode.RANGE_WHILE_SEARCH,
                    azimuth_centre_rad=0.0,
                    azimuth_half_width_rad=math.radians(20.0),
                    bars=2,
                    range_scale_m=90000.0,
                )
                self.radar_ready = True
                return

        if ridx is None or not self.radar_ready:
            return

        if self.drop_illumination and self.fired and not self.illum_dropped and (t - self.fire_cmd_s) >= 5.0:
            self.illum_dropped = True
            try:
                sh.set_payload_state(ridx, PayloadState.STANDBY)
            except Exception:
                pass
            sh.submit_hsa(
                heading_rad=math.radians(210.0),
                speed=self.shooter_spd_ms,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=self.alt_m,
                altitude_reference=AltitudeReference.MSL,
            )
            sim.log(f"[航道{self.lane_id}] {self.shooter} 主动关停雷达中断 STT 照射 -> 观察半主动弹失锁脱靶！")
            return

        if self.illum_dropped:
            return

        own = sh.ownship()
        olat, olon = float(own.latitude_rad), float(own.longitude_rad)
        best_trk = None
        best_abs_dn = 1e12
        for trk in sh.amti_tracks(ridx):
            dn = (float(trk.latitude_rad) - olat) * EARTH_R
            de = (float(trk.longitude_rad) - olon) * EARTH_R * max(math.cos(olat), 1e-6)
            if de < 5000.0:
                continue
            if abs(dn) < best_abs_dn and abs(dn) < 9000.0:
                best_abs_dn = abs(dn)
                best_trk = trk

        if best_trk is None:
            return

        if self.stt_locked_id != int(best_trk.id):
            try:
                sh.amti_track(
                    int(best_trk.id),
                    ridx,
                    mode=AmtiMode.SINGLE_TARGET_TRACK,
                    illuminate=True,
                    range_scale_m=90000.0,
                )
                self.stt_locked_id = int(best_trk.id)
                sim.log(f"[航道{self.lane_id}] {self.shooter} 已切入 STT 连续波照射锁定")
            except Exception:
                return

        stores_ok = sidx is not None and sh.payloads[sidx].state == PayloadState.OPERATE
        if not self.fired and stores_ok and t >= 5.0:
            rs = sh.radar_status(ridx)
            if rs is not None and rs.illuminating:
                tid = int(sh.designate(ridx, int(best_trk.id)))
                if tid:
                    try:
                        sh.strike(store=self.store, quantity=1, target=tid, consent=False)
                        self.fired = True
                        self.fire_cmd_s = t
                        sim.log(
                            f"[航道{self.lane_id}] {self.shooter} 发射 {self.store.upper()} Fox-1 "
                            f"({'4s后断锁对照组' if self.drop_illumination else '全程持续照射'})"
                        )
                    except Exception:
                        pass
        elif self.fired and not self.drop_illumination and self.f_pole_deg != 0.0 and (t - self.fire_cmd_s) >= 2.2:
            sh.submit_hsa(
                heading_rad=math.radians(90.0 + self.f_pole_deg),
                speed=self.shooter_spd_ms,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=self.alt_m,
                altitude_reference=AltitudeReference.MSL,
            )
