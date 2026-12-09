"""Isolated BVR ARH midcourse-datalink & loft lane controller (100% Agent-legal)."""

from __future__ import annotations

import math
from typing import Any

from fsim.fusion import FusionSourceKindV1
from fsim.weapon_link import WeaponLinksV1
from fsim.world import AltitudeReference, AmtiMode, PayloadState, SpeedReference

EARTH_R = 6371008.8


def offset_deg(lat_deg: float, lon_deg: float, north_m: float, east_m: float) -> tuple[float, float]:
    dlat = math.degrees(north_m / EARTH_R)
    dlon = math.degrees(east_m / (EARTH_R * max(math.cos(math.radians(lat_deg)), 1e-6)))
    return lat_deg + dlat, lon_deg + dlon


def designate_fused_or_radar(ag: Any, radar_idx: int, trk_id: int) -> int:
    try:
        for fe in ag.fused_tracks_v1():
            for src in fe.sources:
                if src.kind == FusionSourceKindV1.LOCAL_RADAR and int(src.payload) == radar_idx and int(src.track) == trk_id:
                    tid = int(WeaponLinksV1(ag).designate_fused(fe.id))
                    if tid:
                        return tid
    except Exception:
        pass
    return int(ag.designate(radar_idx, trk_id))


class BvrRangeLane:
    """One strictly isolated shooter-vs-target test lane (100% Agent-legal)."""

    def __init__(
        self,
        *,
        lane_id: int,
        label: str,
        shooter: str,
        target: str,
        store: str,
        range_km: float,
        shooter_alt_m: float,
        target_alt_m: float,
        shooter_spd_ms: float,
        target_spd_ms: float,
        drop_datalink: bool = False,
        target_crank_deg: float = 60.0,
        target_dive_m: float = 0.0,
        target_crank_at_s: float = 13.0,
    ) -> None:
        self.lane_id = lane_id
        self.label = label
        self.shooter = shooter
        self.target = target
        self.store = store
        self.range_km = range_km
        self.shooter_alt_m = shooter_alt_m
        self.target_alt_m = target_alt_m
        self.shooter_spd_ms = shooter_spd_ms
        self.target_spd_ms = target_spd_ms
        self.drop_datalink = drop_datalink
        self.target_crank_deg = target_crank_deg
        self.target_dive_m = target_dive_m
        self.target_crank_at_s = target_crank_at_s

        self.radar_idx: int | None = None
        self.stores_idx: int | None = None
        self.radar_ready = False
        self.locked_trk_id = 0
        self.track_updates = 0
        self.last_trk_update_s = -1.0
        self.fired = False
        self.fire_cmd_s = -1.0
        self.dl_dropped = False
        self.target_cranked = False
        self._last_step_s = -1e9

    def start(self, sim: Any) -> None:
        sh = sim.agent(self.shooter)
        tg = sim.agent(self.target)
        sh.submit_hsa(
            heading_rad=math.radians(90.0),
            speed=self.shooter_spd_ms,
            speed_reference=SpeedReference.TRUE_AIRSPEED,
            altitude_m=self.shooter_alt_m,
            altitude_reference=AltitudeReference.MSL,
        )
        tg.submit_hsa(
            heading_rad=math.radians(270.0),
            speed=self.target_spd_ms,
            speed_reference=SpeedReference.TRUE_AIRSPEED,
            altitude_m=self.target_alt_m,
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

        if sim.is_alive(self.target) and self.target_crank_deg != 0.0 and not self.target_cranked and t >= self.target_crank_at_s:
            self.target_cranked = True
            tg = sim.agent(self.target)
            new_hdg = (270.0 + self.target_crank_deg) % 360.0
            new_alt = max(4500.0, self.target_alt_m - self.target_dive_m)
            tg.submit_hsa(
                heading_rad=math.radians(new_hdg),
                speed=self.target_spd_ms,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=new_alt,
                altitude_reference=AltitudeReference.MSL,
            )
            dive_txt = f" + 俯冲 {self.target_dive_m:.0f} m" if self.target_dive_m > 100.0 else ""
            sim.log(f"[航道{self.lane_id}] 靶机 {self.target} 开始 {self.target_crank_deg:+.0f}° 侧滑规避{dive_txt}")

        if not sim.is_alive(self.shooter):
            return
        sh = sim.agent(self.shooter)
        ridx = self.radar_idx
        sidx = self.stores_idx

        if ridx is not None and not self.radar_ready:
            if sh.payloads[ridx].state == PayloadState.OPERATE:
                el_c = math.radians(-1.2 if self.shooter_alt_m > self.target_alt_m + 500.0 else 0.0)
                sh.amti_search(
                    ridx,
                    AmtiMode.TRACK_WHILE_SCAN,
                    azimuth_centre_rad=0.0,
                    azimuth_half_width_rad=math.radians(18.0),
                    elevation_centre_rad=el_c,
                    bars=2,
                    range_scale_m=max(140000.0, self.range_km * 1350.0),
                )
                self.radar_ready = True
                return

        if ridx is None or not self.radar_ready:
            return

        if self.drop_datalink and self.fired and not self.dl_dropped and (t - self.fire_cmd_s) >= 3.2:
            self.dl_dropped = True
            try:
                sh.set_payload_state(ridx, PayloadState.STANDBY)
            except Exception:
                pass
            sh.submit_hsa(
                heading_rad=math.radians(270.0),
                speed=self.shooter_spd_ms,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=self.shooter_alt_m,
                altitude_reference=AltitudeReference.MSL,
            )
            sim.log(f"[航道{self.lane_id}] {self.shooter} 主动关闭雷达并掉头脱离 -> 断开中制导数据链（对照验证）")
            return

        if self.dl_dropped:
            return

        own = sh.ownship()
        olat, olon = float(own.latitude_rad), float(own.longitude_rad)
        best_trk = None
        best_abs_dn = 1e12
        for trk in sh.amti_tracks(ridx):
            dn = (float(trk.latitude_rad) - olat) * EARTH_R
            de = (float(trk.longitude_rad) - olon) * EARTH_R * max(math.cos(olat), 1e-6)
            if de < 15000.0:
                continue
            if abs(dn) < best_abs_dn and abs(dn) < 12000.0:
                best_abs_dn = abs(dn)
                best_trk = trk

        if best_trk is None:
            return

        lu = float(best_trk.last_update_s)
        if lu > self.last_trk_update_s + 1e-5:
            self.last_trk_update_s = lu
            self.track_updates += 1

        if self.locked_trk_id != int(best_trk.id):
            try:
                sh.amti_track(
                    int(best_trk.id),
                    ridx,
                    mode=AmtiMode.TRACK_WHILE_SCAN,
                    illuminate=False,
                    range_scale_m=max(140000.0, self.range_km * 1350.0),
                )
                self.locked_trk_id = int(best_trk.id)
            except Exception:
                pass

        stores_ok = sidx is not None and sh.payloads[sidx].state == PayloadState.OPERATE
        if not self.fired and stores_ok and t >= 5.5 and self.track_updates >= 3:
            tid = designate_fused_or_radar(sh, ridx, int(best_trk.id))
            if tid:
                try:
                    sh.strike(store=self.store, quantity=1, target=tid, consent=False)
                    self.fired = True
                    self.fire_cmd_s = t
                    sim.log(
                        f"[航道{self.lane_id}] {self.shooter} 发射 {self.store.upper()} "
                        f"({'断链对照组' if self.drop_datalink else '持续数据链实验组'}, 初始距 {self.range_km:.0f} km)"
                    )
                except Exception:
                    pass
        elif self.fired and not self.drop_datalink and (t - self.fire_cmd_s) >= 3.0:
            crank_dir = 16.0 if self.target_crank_deg >= 0.0 else -16.0
            sh.submit_hsa(
                heading_rad=math.radians(90.0 + crank_dir),
                speed=self.shooter_spd_ms,
                speed_reference=SpeedReference.TRUE_AIRSPEED,
                altitude_m=self.shooter_alt_m,
                altitude_reference=AltitudeReference.MSL,
            )
