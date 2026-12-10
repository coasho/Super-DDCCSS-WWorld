"""海空反舰突防: 超音速/亚音速掠海反舰导弹 (YJ-12 / AGM-84) 突防阿利·伯克驱逐舰防空网 (100% 原生物理)."""

from __future__ import annotations

import math

SCENARIO_META = {
    "title": "海空反舰突防 (YJ-12 / AGM-84 掠海突防宙斯盾驱逐舰)",
    "description": "海空一体攻防真实闭环：红方 H-6K 轰炸机与 F/A-18C 打击编队齐射 YJ-12 超音速与 AGM-84 亚音速反舰导弹，导弹依靠真实雷达高度表俯冲至 15 m 掠海飞行并隐蔽在地球曲率雷达视界下方；蓝方阿利·伯克级驱逐舰以 24 节航速航行并由 AN/SPY-1D 四面阵雷达在导弹跃出视界后捕获、冷发射 SM-6 防空导弹拦截，漏网反舰弹命中 155 米舰体后引发真实船体起火、失速、进水横倾与沉没。",
    "tags": ["naval", "ashm", "yj12", "agm84", "ddg", "sm6", "sea-skimming", "live"],
    "origin_lat": 24.50,
    "origin_lon": 124.20,
    "local_solar_hour": 14.5,
    "weather": "clear",
    "sea_state": 3,
    "default_view": "realistic",
    "duration_s": 180.0,
}

_ORIGIN_LAT = 24.50
_ORIGIN_LON = 124.20


def _offset_deg(lat_deg: float, lon_deg: float, north_m: float, east_m: float) -> tuple[float, float]:
    dlat = north_m / 111320.0
    dlon = east_m / (111320.0 * max(math.cos(math.radians(lat_deg)), 1e-4))
    return lat_deg + dlat, lon_deg + dlon


def _payload_idx(agent, family_substr: str) -> int:
    for p in agent.payloads:
        if family_substr in str(p.family).lower():
            return int(p.index)
    return -1


def _payload_state(agent, idx: int):
    for p in agent.payloads:
        if int(p.index) == idx:
            return p.state
    return None


def setup(sim):
    sim.set_environment(
        weather="clear",
        sea_state=3,
        wind_direction_deg=45.0,
        wind_speed_ms=9.5,
        local_solar_hour=14.5,
    )

    # Blue 2-ship Aegis Surface Action Group steaming east at 24 kt (12.3 m/s)
    sim.add_aircraft(
        "blue-ddg51", "surface:ddg_burke", side="blue",
        latitude_deg=_ORIGIN_LAT, longitude_deg=_ORIGIN_LON, altitude_msl_m=0.0,
        heading_deg=90.0, airspeed_ms=12.3, loadout="standard", behavior="none",
    )
    esc_lat, esc_lon = _offset_deg(_ORIGIN_LAT, _ORIGIN_LON, -1800.0, 2600.0)
    sim.add_aircraft(
        "blue-ddg52", "surface:ddg_burke", side="blue",
        latitude_deg=esc_lat, longitude_deg=esc_lon, altitude_msl_m=0.0,
        heading_deg=90.0, airspeed_ms=12.3, loadout="standard", behavior="none",
    )

    # Red Strike-1 (H-6K heavy bomber carrying 2x supersonic sea-skimming YJ-12)
    s1_lat, s1_lon = _offset_deg(_ORIGIN_LAT, _ORIGIN_LON, 28000.0, -800.0)
    sim.add_aircraft(
        "red-strike-1", "jsbsim:h6k", side="red",
        latitude_deg=s1_lat, longitude_deg=s1_lon, altitude_msl_m=2200.0,
        heading_deg=177.0, airspeed_ms=215.0,
        loadout="",
        stores={3: "yj-12", 4: "yj-12"},
        fuel_fraction=0.75, behavior="none",
    )

    # Red Strike-2 (F/A-18C carrying 2x subsonic sea-skimming AGM-84 on 1,500 kg inboard pylons)
    s2_lat, s2_lon = _offset_deg(_ORIGIN_LAT, _ORIGIN_LON, 26000.0, 2800.0)
    sim.add_aircraft(
        "red-strike-2", "jsbsim:fa18c", side="red",
        latitude_deg=s2_lat, longitude_deg=s2_lon, altitude_msl_m=1600.0,
        heading_deg=184.0, airspeed_ms=245.0,
        loadout="",
        stores={3: "agm-84", 7: "agm-84"},
        fuel_fraction=0.78, behavior="none",
    )

    sim.add_datalink("blue-aegis-net", ["blue-ddg51", "blue-ddg52"], range_m=250000.0, position_period_s=0.5, tracks_period_s=1.0)
    sim.add_datalink("red-strike-net", ["red-strike-1", "red-strike-2"], range_m=250000.0, position_period_s=0.5, tracks_period_s=1.0)
    sim.assign_c2_role("blue-ddg52", role="QB", subordinates=["blue-ddg51"], strike_policy="auto_approve")
    sim.assign_c2_role("red-strike-1", role="QB", subordinates=["red-strike-1", "red-strike-2"], strike_policy="auto_approve")
    sim.user_state.update({
        "yj12_fired": 0,
        "agm84_fired": 0,
        "sm6_fired": 0,
        "last_sm6_s": -100.0,
        "ddg_search_active": False,
        "s1_radar_active": False,
        "s2_radar_active": False,
        "engaged_tracks": set(),
    })
    sim.focus_camera("blue-ddg51")
    sim.log("海空反舰突防就绪：红方 H-6K / F/A-18C 编队将齐射 YJ-12 / AGM-84 掠海反舰弹，蓝方 DDG-51 宙斯盾严阵以待！")


def on_start(sim):
    import fsim

    ddg = sim.agent("blue-ddg51")
    if ddg is not None:
        for fam in ("air_radar", "store_station"):
            idx = _payload_idx(ddg, fam)
            if idx >= 0:
                try:
                    ddg.set_payload_state(idx, fsim.PayloadState.OPERATE)
                except Exception:
                    pass

    for cs, hdg, alt, spd in (("red-strike-1", 175.0, 2200.0, 215.0), ("red-strike-2", 187.0, 1600.0, 245.0)):
        ag = sim.agent(cs)
        if ag is None:
            continue
        for p in ag.payloads:
            fam = str(p.family).lower()
            if any(k in fam for k in ("store_station", "esm", "air_radar")):
                try:
                    ag.set_payload_state(p.index, fsim.PayloadState.OPERATE)
                except Exception:
                    pass
        sim.command_hsa(cs, heading_deg=hdg, altitude_m=alt, speed_ms=spd)


def on_step(sim, t, dt):
    import fsim

    ddg = sim.agent("blue-ddg51")
    s1 = sim.agent("red-strike-1")
    s2 = sim.agent("red-strike-2")
    if ddg is None:
        return

    # 1. Red standoff anti-ship salvo (bearing-only / radar-cued sea-skimming launch -> egress)
    if s1 is not None and sim.is_alive("red-strike-1"):
        sta1 = _payload_idx(s1, "store_station")
        rad1 = _payload_idx(s1, "air_radar")
        if rad1 >= 0 and not sim.user_state["s1_radar_active"] and _payload_state(s1, rad1) == fsim.PayloadState.OPERATE:
            try:
                s1.amti_search(rad1, range_scale_m=150000.0, elevation_centre_rad=math.radians(-4.0))
                sim.user_state["s1_radar_active"] = True
            except Exception:
                pass
        if (
            sta1 >= 0
            and _payload_state(s1, sta1) == fsim.PayloadState.OPERATE
            and sim.user_state["yj12_fired"] < 2
            and t >= 4.0 + sim.user_state["yj12_fired"] * 3.5
        ):
            avail = [st for st in s1.stores if st.store == "yj-12" and str(st.status).lower().endswith("loaded")]
            if avail:
                try:
                    tracks1 = s1.amti_tracks(rad1) if rad1 >= 0 else []
                    desig1 = s1.designate(rad1, tracks1[0].id) if tracks1 else 0
                    s1.strike(stores=[avail[0].index], target=desig1, consent=False, payload=sta1)
                    sim.user_state["yj12_fired"] += 1
                    sim.log(f"[T+{t:5.1f}s] 红方 H-6K 齐射超音速掠海反舰导弹 YJ-12 (#{sim.user_state['yj12_fired']})！")
                    if sim.user_state["yj12_fired"] == 2:
                        sim.command_hsa("red-strike-1", heading_deg=320.0, altitude_m=4000.0, speed_ms=220.0)
                except Exception:
                    pass

    if s2 is not None and sim.is_alive("red-strike-2"):
        sta2 = _payload_idx(s2, "store_station")
        rad2 = _payload_idx(s2, "air_radar")
        if rad2 >= 0 and not sim.user_state["s2_radar_active"] and _payload_state(s2, rad2) == fsim.PayloadState.OPERATE:
            try:
                s2.amti_search(rad2, range_scale_m=150000.0, elevation_centre_rad=math.radians(-4.0))
                sim.user_state["s2_radar_active"] = True
            except Exception:
                pass
        if (
            sta2 >= 0
            and _payload_state(s2, sta2) == fsim.PayloadState.OPERATE
            and sim.user_state["agm84_fired"] < 2
            and t >= 6.0 + sim.user_state["agm84_fired"] * 4.0
        ):
            avail = [st for st in s2.stores if st.store == "agm-84" and str(st.status).lower().endswith("loaded")]
            if avail:
                try:
                    tracks2 = s2.amti_tracks(rad2) if rad2 >= 0 else []
                    desig2 = s2.designate(rad2, tracks2[0].id) if tracks2 else 0
                    s2.strike(stores=[avail[0].index], target=desig2, consent=False, payload=sta2)
                    sim.user_state["agm84_fired"] += 1
                    sim.log(f"[T+{t:5.1f}s] 红方 F/A-18C 齐射亚音速掠海反舰导弹 AGM-84 (#{sim.user_state['agm84_fired']})！")
                    if sim.user_state["agm84_fired"] == 2:
                        sim.command_hsa("red-strike-2", heading_deg=40.0, altitude_m=3500.0, speed_ms=250.0)
                except Exception:
                    pass

    # 2. Blue DDG-51 AN/SPY-1D air-defense loop: engage confirmed tracks with Mk 41 VLS SM-6
    ddg_alive = sim.is_alive("blue-ddg51")
    ddg_st = sim.state("blue-ddg51") if ddg_alive else None
    ddg_rad = _payload_idx(ddg, "air_radar") if ddg_alive else -1
    ddg_sta = _payload_idx(ddg, "store_station") if ddg_alive else -1
    if ddg_alive and ddg_st is not None and ddg_rad >= 0 and ddg_sta >= 0 and _payload_state(ddg, ddg_rad) == fsim.PayloadState.OPERATE:
        if not sim.user_state["ddg_search_active"]:
            try:
                # Ship heading east (090 deg); red strike approaches from north (~-90 deg relative az)
                ddg.amti_search(
                    ddg_rad,
                    azimuth_centre_rad=math.radians(-90.0),
                    azimuth_half_width_rad=math.radians(75.0),
                    elevation_centre_rad=math.radians(5.0),
                    elevation_half_width_rad=math.radians(8.0),
                    range_scale_m=250000.0,
                )
                sim.user_state["ddg_search_active"] = True
            except Exception:
                pass
        tracks = ddg.amti_tracks(ddg_rad)
        if (
            tracks
            and _payload_state(ddg, ddg_sta) == fsim.PayloadState.OPERATE
            and sim.user_state["sm6_fired"] < 4
            and (t - sim.user_state["last_sm6_s"]) >= 6.5
        ):
            chosen = None
            for tr in tracks:
                if tr.id not in sim.user_state["engaged_tracks"]:
                    chosen = tr
                    break
            if chosen is None:
                chosen = tracks[0]
            sm6s = [st for st in ddg.stores if st.store == "sm-6" and str(st.status).lower().endswith("loaded")]
            if sm6s:
                try:
                    desig = ddg.designate(ddg_rad, chosen.id)
                    if desig:
                        ddg.strike(stores=[sm6s[0].index], target=desig, consent=False, payload=ddg_sta)
                        sim.user_state["sm6_fired"] += 1
                        sim.user_state["last_sm6_s"] = t
                        sim.user_state["engaged_tracks"].add(chosen.id)
                        sim.log(f"[T+{t:5.1f}s] 蓝方 DDG-51 AN/SPY-1D 锁定来袭目标，Mk 41 VLS 冷发射 SM-6 (#{sim.user_state['sm6_fired']})！")
                except Exception:
                    pass
