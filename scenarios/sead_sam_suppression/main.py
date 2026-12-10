"""野鼬鼠防空压制 (SEAD/DEAD): F-16CJ + EA-18G 协同对抗 S-400 防空阵地 (100% 原生雷达/ESM/ARM/EMCON/JDAM 物理闭环)."""

from __future__ import annotations

import math

SCENARIO_META = {
    "title": "野鼬鼠防空压制 (SEAD/DEAD: F-16CJ + EA-18G vs S-400)",
    "description": "完整防空压制与摧毁实战闭环：红方 S-400 防空阵地开启 92N6E 相控阵雷达搜索并从垂直发射筒冷发射真实 6-DOF HQ-9B 防空导弹，同时在遭遇反辐射威胁时执行 EMCON 雷达关机规避；蓝方 EA-18G 咆哮者实施 X 波段有源压制干扰，F-16CJ 严格依据自身 RWR 告警方位发射 AGM-88E 被动反辐射导弹，并跟进 GBU-31 JDAM 精确制导炸弹摧毁阵地。",
    "tags": ["sead", "dead", "sam", "s400", "arm", "agm88e", "gbu31", "ea18g", "live"],
    "origin_lat": 36.10,
    "origin_lon": 120.80,
    "local_solar_hour": 10.5,
    "weather": "clear",
    "sea_state": 1,
    "default_view": "realistic",
    "duration_s": 180.0,
}

_ORIGIN_LAT = 36.10
_ORIGIN_LON = 120.80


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
        sea_state=1,
        wind_direction_deg=250.0,
        wind_speed_ms=4.0,
        local_solar_hour=10.5,
    )

    # Red 2-battery IADS (genuine SurfaceUnitModel + 92N6E radar + 4x HQ-9 TELAR each)
    sim.add_aircraft(
        "red-s400-1", "surface:sam_s400", side="red",
        latitude_deg=_ORIGIN_LAT, longitude_deg=_ORIGIN_LON, altitude_msl_m=0.0,
        heading_deg=0.0, airspeed_ms=0.0, loadout="standard", behavior="none",
    )
    s2_lat, s2_lon = _offset_deg(_ORIGIN_LAT, _ORIGIN_LON, -2200.0, 4800.0)
    sim.add_aircraft(
        "red-s400-2", "surface:sam_s400", side="red",
        latitude_deg=s2_lat, longitude_deg=s2_lon, altitude_msl_m=0.0,
        heading_deg=350.0, airspeed_ms=0.0, loadout="standard", behavior="none",
    )

    # Blue Wild Weasel F-16CJ (AGM-88E x2 + GBU-31 JDAM x2) approaching from north (~38 km)
    w_lat, w_lon = _offset_deg(_ORIGIN_LAT, _ORIGIN_LON, 38000.0, -1800.0)
    sim.add_aircraft(
        "blue-weasel-1", "jsbsim:f16c", side="blue",
        latitude_deg=w_lat, longitude_deg=w_lon, altitude_msl_m=6800.0,
        heading_deg=177.0, airspeed_ms=275.0,
        loadout="",
        stores={3: "agm-88e", 7: "agm-88e", 4: "gbu-31", 6: "gbu-31"},
        fuel_fraction=0.78, behavior="none",
    )

    # Blue EA-18G Growler standoff EW escort (ALQ-99 jamming pods + AGM-88E)
    g_lat, g_lon = _offset_deg(_ORIGIN_LAT, _ORIGIN_LON, 46000.0, 5000.0)
    sim.add_aircraft(
        "blue-growler-1", "jsbsim:ea18g", side="blue",
        latitude_deg=g_lat, longitude_deg=g_lon, altitude_msl_m=8200.0,
        heading_deg=186.0, airspeed_ms=250.0,
        loadout="jamming pods",
        fuel_fraction=0.80, behavior="none",
    )

    sim.add_datalink("blue-sead-net", ["blue-weasel-1", "blue-growler-1"], range_m=280000.0, position_period_s=0.5, tracks_period_s=1.0)
    sim.add_datalink("red-iads-net", ["red-s400-1", "red-s400-2"], range_m=180000.0, position_period_s=1.0, tracks_period_s=1.0)
    sim.assign_c2_role("blue-growler-1", role="QB", subordinates=["blue-weasel-1"], strike_policy="auto_approve")
    sim.assign_c2_role("red-s400-2", role="QB", subordinates=["red-s400-1"], strike_policy="auto_approve")
    sim.user_state.update({
        "sam_shots": 0,
        "last_sam_shot_s": -100.0,
        "sam_search_active": False,
        "arm_shots": 0,
        "last_arm_shot_s": -100.0,
        "jdam_dropped": False,
        "emcon_until_s": -1.0,
        "emcon_done": False,
        "evading_until_s": -1.0,
        "growler_jam_active": False,
        "weasel_radar_active": False,
    })
    sim.focus_camera("blue-weasel-1")
    sim.log("野鼬鼠 SEAD/DEAD 演练就绪：蓝方 F-16CJ + EA-18G 向红方 S-400 防空阵地推进。")


def on_start(sim):
    import fsim

    sam = sim.agent("red-s400-1")
    if sam is not None:
        for fam in ("air_radar", "store_station", "esm"):
            idx = _payload_idx(sam, fam)
            if idx >= 0:
                try:
                    sam.set_payload_state(idx, fsim.PayloadState.OPERATE)
                except Exception:
                    pass

    for cs, hdg, alt, spd in (("blue-weasel-1", 177.0, 6800.0, 275.0), ("blue-growler-1", 186.0, 8200.0, 250.0)):
        ag = sim.agent(cs)
        if ag is None:
            continue
        for p in ag.payloads:
            fam = str(p.family).lower()
            if any(k in fam for k in ("esm", "store_station", "countermeasures", "air_radar", "electronic_attack")):
                try:
                    ag.set_payload_state(p.index, fsim.PayloadState.OPERATE)
                except Exception:
                    pass
        sim.command_hsa(cs, heading_deg=hdg, altitude_m=alt, speed_ms=spd)


def on_step(sim, t, dt):
    import fsim

    sam = sim.agent("red-s400-1")
    weasel = sim.agent("blue-weasel-1")
    growler = sim.agent("blue-growler-1")
    if sam is None or weasel is None:
        return

    sam_alive = sim.is_alive("red-s400-1")
    w_alive = sim.is_alive("blue-weasel-1")
    sam_st = sim.state("red-s400-1") if sam_alive else None
    w_st = sim.state("blue-weasel-1") if w_alive else None
    sam_rad = _payload_idx(sam, "air_radar") if sam_alive else -1
    sam_sta = _payload_idx(sam, "store_station") if sam_alive else -1

    # 0. Start EA-18G X-band barrage jammer once warmed up
    if growler is not None and sim.is_alive("blue-growler-1") and not sim.user_state["growler_jam_active"]:
        ea_idx = _payload_idx(growler, "electronic_attack")
        if ea_idx >= 0 and _payload_state(growler, ea_idx) == fsim.PayloadState.OPERATE:
            try:
                growler.jam(ea_idx, frequency_hz=9.4e9, bandwidth_hz=1.2e9)
                sim.user_state["growler_jam_active"] = True
                sim.log(f"[T+{t:5.1f}s] 蓝方 EA-18G 咆哮者开启 ALQ-99 X波段有源电子压制干扰！")
            except Exception:
                pass

    # 1. S-400 real 92N6E radar search -> VLS HQ-9 launch & realistic EMCON blink when ARMs approach
    if sam_st is not None and sim.is_alive("red-s400-1") and sam_rad >= 0 and sam_sta >= 0:
        rad_state = _payload_state(sam, sam_rad)
        if sim.user_state["emcon_until_s"] > 0.0 and t >= sim.user_state["emcon_until_s"]:
            sim.user_state["emcon_until_s"] = -1.0
            sim.user_state["sam_search_active"] = False
            if rad_state != fsim.PayloadState.FAILED:
                try:
                    sam.set_payload_state(sam_rad, fsim.PayloadState.OPERATE)
                    sim.log(f"[T+{t:5.1f}s] 红方 S-400 结束 EMCON 静默，重新开机恢复 92N6E 辐射搜索！")
                except Exception:
                    pass
        elif rad_state == fsim.PayloadState.OPERATE:
            if not sim.user_state["sam_search_active"]:
                try:
                    sam.amti_search(
                        sam_rad,
                        azimuth_centre_rad=0.0,
                        azimuth_half_width_rad=math.radians(55.0),
                        elevation_centre_rad=math.radians(11.0),
                        elevation_half_width_rad=math.radians(10.0),
                        range_scale_m=220000.0,
                    )
                    sim.user_state["sam_search_active"] = True
                except Exception:
                    pass
            tracks = sam.amti_tracks(sam_rad)
            if (
                tracks
                and _payload_state(sam, sam_sta) == fsim.PayloadState.OPERATE
                and sim.user_state["sam_shots"] < 2
                and (t - sim.user_state["last_sam_shot_s"]) >= 12.0
            ):
                hq9 = [s for s in sam.stores if s.store == "hq-9" and str(s.status).lower().endswith("loaded")]
                if hq9:
                    try:
                        desig = sam.designate(sam_rad, tracks[0].id)
                        if desig:
                            sam.strike(stores=[hq9[0].index], target=desig, consent=False, payload=sam_sta)
                            sim.user_state["sam_shots"] += 1
                            sim.user_state["last_sam_shot_s"] = t
                            sim.log(f"[T+{t:5.1f}s] 红方 S-400 雷达稳定截获，垂直冷发射 HQ-9B (#{sim.user_state['sam_shots']})！")
                    except Exception:
                        pass

        # Trigger one 8-second EMCON blink after Blue fires first ARM so player observes passive RF -> INS transition!
        if sim.user_state["arm_shots"] >= 1 and not sim.user_state["emcon_done"] and (t - sim.user_state["last_arm_shot_s"]) >= 5.0:
            sim.user_state["emcon_done"] = True
            sim.user_state["emcon_until_s"] = t + 8.0
            sim.user_state["sam_search_active"] = False
            if rad_state != fsim.PayloadState.FAILED:
                try:
                    sam.set_payload_state(sam_rad, fsim.PayloadState.STANDBY)
                    sim.log(f"[T+{t:5.1f}s] 红方 S-400 侦测反辐射威胁，执行 8 秒 EMCON 雷达关机规避！")
                except Exception:
                    pass

    # 2. Blue Wild Weasel: listen strictly to own RWR/ESM -> launch AGM-88E bearing-only -> dispense chaff -> DEAD JDAM
    if w_st is not None and sim.is_alive("blue-weasel-1"):
        esm_idx = _payload_idx(weasel, "esm")
        sta_idx = _payload_idx(weasel, "store_station")
        rad_idx = _payload_idx(weasel, "air_radar")
        if rad_idx >= 0 and not sim.user_state["weasel_radar_active"] and _payload_state(weasel, rad_idx) == fsim.PayloadState.OPERATE:
            try:
                weasel.amti_search(rad_idx, range_scale_m=120000.0, elevation_centre_rad=math.radians(-12.0))
                sim.user_state["weasel_radar_active"] = True
            except Exception:
                pass

        contacts = weasel.contacts(esm_idx) if (esm_idx >= 0 and _payload_state(weasel, esm_idx) == fsim.PayloadState.OPERATE) else []
        sam_emitters = [c for c in contacts if 8.0e9 <= c.frequency_hz <= 10.5e9]
        if (
            sam_emitters
            and sta_idx >= 0
            and _payload_state(weasel, sta_idx) == fsim.PayloadState.OPERATE
            and sim.user_state["arm_shots"] < 2
            and (t - sim.user_state["last_arm_shot_s"]) >= 16.0
        ):
            arms = [s for s in weasel.stores if s.store == "agm-88e" and str(s.status).lower().endswith("loaded")]
            if arms:
                try:
                    # Bearing-only HARM TOO launch (target=0): seeker passively locks live World::emissions_!
                    weasel.strike(stores=[arms[0].index], target=0, consent=False, payload=sta_idx)
                    sim.user_state["arm_shots"] += 1
                    sim.user_state["last_arm_shot_s"] = t
                    sim.log(f"[T+{t:5.1f}s] 蓝方 F-16CJ RWR 截获 92N6E X波段信号，发射 AGM-88E 反辐射导弹 (#{sim.user_state['arm_shots']})！")
                except Exception:
                    pass

        # Defensive beam + chaff when own RWR hears active SAM seeker warning
        warnings = [c for c in contacts if c.warning]
        if warnings and t > sim.user_state["evading_until_s"]:
            sim.user_state["evading_until_s"] = t + 10.0
            sim.command_hsa("blue-weasel-1", heading_deg=110.0, altitude_m=5600.0, speed_ms=295.0)
            sim.dispense("blue-weasel-1", "chaff")
            sim.log(f"[T+{t:5.1f}s] 蓝方 F-16CJ 收到防空导弹告警，右转机动并投放箔条干扰！")
        elif sim.user_state["evading_until_s"] > 0.0 and t >= sim.user_state["evading_until_s"]:
            sim.user_state["evading_until_s"] = -1.0
            w_lat = math.degrees(w_st.latitude_rad)
            w_lon = math.degrees(w_st.longitude_rad)
            dlat = (_ORIGIN_LAT - w_lat) * 111320.0
            dlon = (_ORIGIN_LON - w_lon) * 111320.0 * math.cos(w_st.latitude_rad)
            brg = (math.degrees(math.atan2(dlon, dlat)) + 360.0) % 360.0
            sim.command_hsa("blue-weasel-1", heading_deg=brg, altitude_m=6200.0, speed_ms=275.0)

        # Follow-up DEAD GBU-31 JDAM release inside pre-briefed coordinate glide envelope (< 10 km)
        if not sim.user_state["jdam_dropped"] and sta_idx >= 0 and _payload_state(weasel, sta_idx) == fsim.PayloadState.OPERATE:
            w_lat = math.degrees(w_st.latitude_rad)
            w_lon = math.degrees(w_st.longitude_rad)
            dlat = (_ORIGIN_LAT - w_lat) * 111320.0
            dlon = (_ORIGIN_LON - w_lon) * 111320.0 * math.cos(w_st.latitude_rad)
            rng_m = math.hypot(dlat, dlon)
            if rng_m < 9500.0:
                jdams = [s for s in weasel.stores if s.store == "gbu-31" and str(s.status).lower().endswith("loaded")]
                if jdams:
                    try:
                        # Pre-briefed target coordinate / track designation
                        tracks = weasel.amti_tracks(rad_idx) if rad_idx >= 0 else []
                        desig = weasel.designate(rad_idx, tracks[0].id) if tracks else 0
                        weasel.strike(stores=[jdams[0].index], target=desig, consent=False, payload=sta_idx)
                        sim.user_state["jdam_dropped"] = True
                        sim.log(f"[T+{t:5.1f}s] 蓝方 F-16CJ 进入滑翔包线 ({rng_m/1000:.1f} km)，投掷 GBU-31 JDAM 精确制导炸弹！")
                    except Exception:
                        pass


def on_command(sim, cmd):
    if cmd.get("command") == "focus":
        target = str(cmd.get("callsign", "blue-weasel-1"))
        if target in ("blue-weasel-1", "blue-growler-1", "red-s400-1"):
            sim.focus_camera(target)
            return {"focused": target}
    return None
