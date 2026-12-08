"""经典四代半主动雷达与中/近距红外空战 (F-15C / Mirage 2000 vs Su-27S / MiG-29A)."""

import math
from tactics.sarh_fighter import SarhFighterController

SCENARIO_META = {
    "title": "经典四代半主动雷达空战 (AIM-7M / Super-530D vs R-27ER / R-27ET / R-60M)",
    "description": "4v4 经典四代机半主动雷达制导（STT 连续照射 + F-Pole 侧滑）与中/近距红外转入实战：按种子随机注入距离（44-70 km）、高度层（5.8-10.8 km）、速度、侧偏、气象与太阳角，全面测试 AIM-7M、Super-530D、R-27ER/R、R-27ET/T、AIM-9M、Magic-2、R-73 与 R-60M。",
    "tags": ["bvr", "sarh", "fox1", "coldwar", "randomized", "tacview", "live"],
    "origin_lat": 35.40,
    "origin_lon": -121.60,
    "local_solar_hour": 13.0,
    "weather": "few",
    "sea_state": 2,
    "default_view": "tacview",
    "duration_s": 180.0,
}


def setup(sim):
    rng = sim.rng
    sep_km = rng.uniform(44.0, 70.0)
    base_alt = rng.uniform(5800.0, 10800.0)
    alt_split = rng.uniform(-900.0, 900.0)
    b_spd = rng.uniform(270.0, 345.0)
    r_spd = rng.uniform(270.0, 345.0)
    lat_off = rng.uniform(-0.08, 0.08)
    hdg_b = rng.uniform(-12.0, 12.0)
    hdg_r = rng.uniform(-12.0, 12.0)
    weather = rng.choice(["clear", "few", "scattered"])
    solar_hr = rng.uniform(7.5, 17.5)
    sim.set_environment(
        weather=weather, sea_state=rng.randint(1, 3),
        wind_direction_deg=rng.uniform(0.0, 360.0), wind_speed_ms=rng.uniform(3.0, 16.0),
        local_solar_hour=solar_hr,
    )

    center_lat, center_lon = 35.40, -121.60
    half_lon = (0.5 * sep_km * 1000.0) / (6371000.0 * math.cos(math.radians(center_lat))) * (180.0 / math.pi)
    b_lon, r_lon = center_lon - half_lon, center_lon + half_lon
    b_crank = rng.choice([-1.0, 1.0]) * rng.uniform(36.0, 44.0)
    r_crank = rng.choice([-1.0, 1.0]) * rng.uniform(36.0, 44.0)

    # Blue: 2x F-15C (AIM-7M + AIM-9M) + 2x Mirage 2000 (Super-530D + Magic-2)
    blue_defs = [
        ("blue-eagle-1", "jsbsim:f15c", "air superiority", {4: "aim-7m", 5: "aim-7m", 7: "aim-7m", 8: "aim-7m", 1: "aim-9m", 11: "aim-9m"}, "aim-7m", "", "aim-9m", 38000.0),
        ("blue-eagle-2", "jsbsim:f15c", "air superiority", {4: "aim-7m", 5: "aim-7m", 7: "aim-7m", 8: "aim-7m", 1: "aim-9m", 11: "aim-9m"}, "aim-7m", "", "aim-9m", 38000.0),
        ("blue-mirage-3", "jsbsim:mirage2000", "air defence", None, "super-530d", "", "magic-2", 34000.0),
        ("blue-mirage-4", "jsbsim:mirage2000", "air defence", None, "super-530d", "", "magic-2", 34000.0),
    ]
    # Red: 2x Su-27S (R-27ER + R-27ET + R-73) + 2x MiG-29A (R-27R + R-27T/R-60M)
    red_defs = [
        ("red-flanker-1", "jsbsim:su27s", "air-to-air", {4: "r-27er", 7: "r-27er", 5: "r-27et", 6: "r-27et", 1: "r-73", 10: "r-73"}, "r-27er", "r-27et", "r-73", 48000.0, 2),
        ("red-flanker-2", "jsbsim:su27s", "air-to-air", {4: "r-27er", 7: "r-27er", 5: "r-27et", 6: "r-27et", 1: "r-73", 10: "r-73"}, "r-27er", "r-27et", "r-73", 48000.0, 1),
        ("red-fulcrum-3", "jsbsim:mig29a", "air-to-air", {3: "r-27r", 5: "r-27r", 2: "r-27t", 6: "r-27t", 1: "r-60m", 7: "r-60m"}, "r-27r", "r-27t", "r-60m", 38000.0, 2),
        ("red-fulcrum-4", "jsbsim:mig29a", "air-to-air", {3: "r-27r", 5: "r-27r", 2: "r-27t", 6: "r-27t", 1: "r-60m", 7: "r-60m"}, "r-27r", "r-27t", "r-60m", 38000.0, 1),
    ]

    lat_offs = [0.07, -0.07, 0.13, -0.13]
    lon_stag = [0.0, -0.04, -0.08, -0.10]
    b_ids, r_ids, ctrls = [], [], []

    for i, (cs, model, lo, stores, w1, w_ir, w2, r_l) in enumerate(blue_defs):
        alt_i = max(4500.0, min(11500.0, base_alt + (0.5 * alt_split if i < 2 else -0.5 * alt_split) + rng.uniform(-300.0, 300.0)))
        kw = dict(loadout=lo, fuel_fraction=rng.uniform(0.72, 0.85), behavior="none")
        if stores is not None:
            kw["stores"] = stores
        aid = sim.add_aircraft(
            cs, model, side="blue",
            latitude_deg=center_lat + lat_offs[i], longitude_deg=b_lon + lon_stag[i],
            altitude_msl_m=alt_i, heading_deg=(90.0 + hdg_b) % 360.0,
            airspeed_ms=b_spd + rng.uniform(-10.0, 10.0), **kw,
        )
        b_ids.append(aid)
        ctrls.append(SarhFighterController(
            callsign=aid, side="blue", element_role="lead" if i % 2 == 0 else "wingman",
            patrol_heading_deg=(90.0 + hdg_b) % 360.0, patrol_altitude_m=alt_i, patrol_speed_ms=b_spd,
            sarh_store=w1, medium_ir_store=w_ir, wvr_store=w2,
            r_launch_m=r_l * rng.uniform(0.88, 1.08),
            crank_deg=b_crank if i % 2 == 0 else -b_crank,
        ))

    for i, (cs, model, lo, stores, w1, w_ir, w2, r_l, max_s) in enumerate(red_defs):
        alt_i = max(4500.0, min(11500.0, base_alt - (0.5 * alt_split if i < 2 else -0.5 * alt_split) + rng.uniform(-300.0, 300.0)))
        kw = dict(loadout=lo, fuel_fraction=rng.uniform(0.72, 0.85), behavior="none")
        if stores is not None:
            kw["stores"] = stores
        aid = sim.add_aircraft(
            cs, model, side="red",
            latitude_deg=center_lat + lat_off + lat_offs[i], longitude_deg=r_lon - lon_stag[i],
            altitude_msl_m=alt_i, heading_deg=(270.0 + hdg_r) % 360.0,
            airspeed_ms=r_spd + rng.uniform(-10.0, 10.0), **kw,
        )
        r_ids.append(aid)
        ctrls.append(SarhFighterController(
            callsign=aid, side="red", element_role="lead" if i % 2 == 0 else "wingman",
            patrol_heading_deg=(270.0 + hdg_r) % 360.0, patrol_altitude_m=alt_i, patrol_speed_ms=r_spd,
            sarh_store=w1, medium_ir_store=w_ir, wvr_store=w2,
            r_launch_m=r_l * rng.uniform(0.88, 1.08),
            r_ir_launch_m=18500.0,
            crank_deg=r_crank if i % 2 == 0 else -r_crank,
            max_sarh_shots=max_s,
        ))

    sim.add_datalink("blue-sarh-net", b_ids, range_m=240000.0, position_period_s=0.6, tracks_period_s=0.6)
    sim.add_datalink("red-sarh-net", r_ids, range_m=240000.0, position_period_s=0.6, tracks_period_s=0.6)
    sim.user_state.update({
        "controllers": {c.callsign: c for c in ctrls},
        "setup_config": {"sep_km": round(sep_km, 1), "base_alt_m": round(base_alt, 0), "weather": weather, "solar_hr": round(solar_hr, 1)},
    })
    sim.focus_camera(b_ids[0])
    sim.log(f"Cold-War SARH BVR: sep={sep_km:.0f} km, alt={base_alt/1000:.1f} km, wx={weather}")


def on_start(sim):
    for ctrl in sim.user_state.get("controllers", {}).values():
        ctrl.start(sim)


def on_step(sim, t, dt):
    ctrls = sim.user_state.get("controllers", {})
    for ctrl in ctrls.values():
        ctrl.step(sim, t, dt)
    sim.user_state["sarh_telemetry"] = {cs: c.telemetry() for cs, c in ctrls.items()}


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity")
    if action == "chaff" and entity in sim.agents:
        return {"dispensed": bool(sim.dispense(entity, "chaff"))}
    return None
