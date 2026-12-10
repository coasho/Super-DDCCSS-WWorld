"""跨机激光协同精确打击 (Buddy Lasing: F-35A EOTS + F-16C GBU-12 + 真实风切变/Dryden 湍流)."""

from __future__ import annotations

import math

SCENARIO_META = {
    "title": "跨机激光协同精确打击 (F-35A 照射 + F-16C GBU-12)",
    "description": "100% 原生半主动激光制导与大气物理闭环：蓝方 F-35A 开启 AN/AAQ-40 EOTS 光电瞄准吊舱在防区外截获并持续激光照射红方陆基防空雷达阵地（真实云层透射与框架角遮蔽约束）；未携带照射吊舱的 F-16C 在高度分层风切变与 MIL-F-8785C Dryden 湍流中进入投弹包线，投放 GBU-12 宝石路激光制导炸弹，弹载半主动激光导引头锁定友机激光光斑完成跨机协同精确打击。",
    "tags": ["lgb", "buddy_lasing", "gbu12", "eots", "f35a", "f16c", "wind_shear", "dryden", "live"],
    "origin_lat": 36.25,
    "origin_lon": 120.65,
    "local_solar_hour": 10.0,
    "weather": "few",
    "sea_state": 2,
    "default_view": "realistic",
    "duration_s": 140.0,
}

_ORIGIN_LAT = 36.25
_ORIGIN_LON = 120.65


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
        weather="few",
        sea_state=2,
        wind_direction_deg=260.0,
        wind_speed_ms=6.0,
        local_solar_hour=10.0,
    )
    # Real altitude-layered Ekman/jet-stream wind shear + MIL-F-8785C correlated Dryden turbulence
    sim.add_effect(
        "wind_shear",
        surface_speed_ms=5.0,
        surface_from_deg=255.0,
        jet_speed_ms=26.0,
        jet_from_deg=285.0,
        jet_altitude_m=9500.0,
        jet_half_width_m=2400.0,
    )
    sim.add_effect("dryden_turbulence", sigma_ms=1.1, intensity=0.35)

    # Red ground air-defense radar battery (target for precision Buddy-Lasing LGB strike)
    sim.add_aircraft(
        "red-patriot-1", "surface:sam_patriot", side="red",
        latitude_deg=_ORIGIN_LAT, longitude_deg=_ORIGIN_LON, altitude_msl_m=0.0,
        heading_deg=0.0, airspeed_ms=0.0, loadout="standard", behavior="none",
    )

    # Blue F-35A standoff buddy-lasers from 8.5 km SSW at 5,200 m (clear gimbal FOR onto ground target)
    f35_lat, f35_lon = _offset_deg(_ORIGIN_LAT, _ORIGIN_LON, -7800.0, -3200.0)
    sim.add_aircraft(
        "blue-f35-desig", "jsbsim:f35a", side="blue",
        latitude_deg=f35_lat, longitude_deg=f35_lon, altitude_msl_m=5200.0,
        heading_deg=22.0, airspeed_ms=215.0,
        loadout="standard", fuel_fraction=0.80, behavior="none",
    )

    # Blue F-16C LGB striker approaching from 11 km north at 5,800 m carrying 2x GBU-12 (no own laser pod!)
    f16_lat, f16_lon = _offset_deg(_ORIGIN_LAT, _ORIGIN_LON, 10800.0, -400.0)
    sim.add_aircraft(
        "blue-f16-striker", "jsbsim:f16c", side="blue",
        latitude_deg=f16_lat, longitude_deg=f16_lon, altitude_msl_m=5800.0,
        heading_deg=178.0, airspeed_ms=245.0,
        loadout="",
        stores={4: "gbu-12", 6: "gbu-12"},
        fuel_fraction=0.76, behavior="none",
    )

    sim.add_datalink(
        "blue-strike-net",
        ["blue-f35-desig", "blue-f16-striker"],
        range_m=220000.0,
        position_period_s=0.5,
        tracks_period_s=1.0,
    )
    sim.assign_c2_role("blue-f35-desig", role="QB", subordinates=["blue-f16-striker"], strike_policy="auto_approve")

    sim.user_state.update({
        "eots_search_started": False,
        "lasing_active": False,
        "lasing_contact_id": 0,
        "lgb_dropped": 0,
        "last_drop_s": -100.0,
        "egress_started": False,
    })
    sim.focus_camera("blue-f16-striker")
    sim.log("跨机激光协同精确打击就绪：蓝方 F-35A 准备使用 EOTS 照射目标，F-16C 携 GBU-12 在风切变与湍流中进近。")


def on_start(sim):
    import fsim

    for cs in ("red-patriot-1", "blue-f35-desig", "blue-f16-striker"):
        ag = sim.agent(cs)
        if ag is None:
            continue
        for p in ag.payloads:
            fam = str(p.family).lower()
            if any(k in fam for k in ("optical", "store_station", "air_radar", "esm", "countermeasures")):
                try:
                    ag.set_payload_state(p.index, fsim.PayloadState.OPERATE)
                except Exception:
                    pass

    sim.command_hsa("blue-f35-desig", heading_deg=22.0, altitude_m=5200.0, speed_ms=215.0)
    sim.command_hsa("blue-f16-striker", heading_deg=178.0, altitude_m=5800.0, speed_ms=245.0)


def on_step(sim, t, dt):
    import fsim

    f35 = sim.agent("blue-f35-desig")
    f16 = sim.agent("blue-f16-striker")
    if f35 is None or f16 is None:
        return

    # 1. Blue F-35A orbits standoff while pointing AN/AAQ-40 EOTS at the ground battery to hold continuous laser spot
    if sim.is_alive("blue-f35-desig"):
        st35 = sim.state("blue-f35-desig")
        eots_idx = _payload_idx(f35, "optical")
        if eots_idx >= 0 and _payload_state(f35, eots_idx) == fsim.PayloadState.OPERATE:
            if not sim.user_state["eots_search_started"]:
                try:
                    f35.search_optical(
                        eots_idx,
                        azimuth_centre_rad=0.0,
                        elevation_centre_rad=math.radians(-30.0),
                        azimuth_half_width_rad=math.radians(55.0),
                        elevation_half_width_rad=math.radians(40.0),
                    )
                    sim.user_state["eots_search_started"] = True
                except Exception:
                    pass
            contacts = f35.contacts(eots_idx)
            # Track the strongest non-warning surface/thermal contact within EOTS FOR -> activates live 1.064 um LaserSpot
            ground_contacts = [c for c in contacts if not getattr(c, "warning", False) and c.elevation_rad < -0.05]
            if ground_contacts and not sim.user_state["lasing_active"]:
                target_c = max(ground_contacts, key=lambda c: float(getattr(c, "strength_db", 0.0)))
                try:
                    f35.track_optical(eots_idx, int(target_c.id))
                    sim.user_state["lasing_active"] = True
                    sim.user_state["lasing_contact_id"] = int(target_c.id)
                    sim.log(f"[T+{t:5.1f}s] 蓝方 F-35A EOTS 稳定截获地面目标，开启 1.064 μm 激光照射 (PRF 1688)！")
                except Exception:
                    pass
        # Keep F-35A in a gentle counterclockwise standoff orbit (~6-8 km) so EOTS stays unmasked in gimbal FOR
        dlat35 = (_ORIGIN_LAT - math.degrees(st35.latitude_rad)) * 111320.0
        dlon35 = (_ORIGIN_LON - math.degrees(st35.longitude_rad)) * 111320.0 * math.cos(st35.latitude_rad)
        rng35 = math.hypot(dlat35, dlon35)
        brg35 = (math.degrees(math.atan2(dlon35, dlat35)) + 360.0) % 360.0
        if rng35 < 6200.0:
            sim.command_hsa("blue-f35-desig", heading_deg=(brg35 + 65.0) % 360.0, altitude_m=5200.0, speed_ms=210.0)
        elif rng35 > 9200.0:
            sim.command_hsa("blue-f35-desig", heading_deg=(brg35 + 20.0) % 360.0, altitude_m=5200.0, speed_ms=215.0)

    # 2. Blue F-16C approaches release basket, releases GBU-12 (semi-active laser seeker acquires F-35A's Buddy Spot!)
    if sim.is_alive("blue-f16-striker"):
        st16 = sim.state("blue-f16-striker")
        dlat16 = (_ORIGIN_LAT - math.degrees(st16.latitude_rad)) * 111320.0
        dlon16 = (_ORIGIN_LON - math.degrees(st16.longitude_rad)) * 111320.0 * math.cos(st16.latitude_rad)
        rng16 = math.hypot(dlat16, dlon16)
        brg16 = (math.degrees(math.atan2(dlon16, dlat16)) + 360.0) % 360.0

        sta_idx = _payload_idx(f16, "store_station")
        if (
            sim.user_state["lasing_active"]
            and sim.user_state["lgb_dropped"] < 2
            and rng16 <= 6800.0
            and rng16 >= 2600.0
            and (t - sim.user_state["last_drop_s"]) >= 4.0
            and sta_idx >= 0
            and _payload_state(f16, sta_idx) == fsim.PayloadState.OPERATE
        ):
            lgbs = [s for s in f16.stores if s.store == "gbu-12" and str(s.status).lower().endswith("loaded")]
            if lgbs:
                try:
                    # Target=0: pure semi-active laser acquisition of F-35A's live LaserSpot!
                    f16.strike(stores=[lgbs[0].index], target=0, consent=False, payload=sta_idx)
                    sim.user_state["lgb_dropped"] += 1
                    sim.user_state["last_drop_s"] = t
                    sim.log(f"[T+{t:5.1f}s] 蓝方 F-16C 进入投弹包线 ({rng16/1000:.1f} km)，投掷第 {sim.user_state['lgb_dropped']} 枚 GBU-12 激光制导炸弹！")
                except Exception:
                    pass
        elif sim.user_state["lgb_dropped"] >= 2 and not sim.user_state["egress_started"]:
            sim.user_state["egress_started"] = True
            sim.command_hsa("blue-f16-striker", heading_deg=(brg16 + 135.0) % 360.0, altitude_m=6400.0, speed_ms=280.0)
            sim.log(f"[T+{t:5.1f}s] 蓝方 F-16C 完成投弹脱离，F-35A 继续防区外激光照射直至命中。")
        elif not sim.user_state["egress_started"] and rng16 > 2500.0:
            sim.command_hsa("blue-f16-striker", heading_deg=brg16, altitude_m=5800.0, speed_ms=245.0)
