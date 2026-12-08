"""冲压与双脉冲 4v4 随机超视距空战 (Meteor / MICA vs PL-15 / PL-12 / R-77M)."""

import math
from tactics.bvr_fighter import BvrCombatController

SCENARIO_META = {
    "title": "冲压与双脉冲 4v4 随机超视距对决 (Meteor / MICA vs PL-15 / R-77M)",
    "description": "无隐身预警掩护的纯 4.5/5 代超视距能量与包线对抗：每次启动按种子随机注入初始距离（75-115 km）、高度层（8.5-13.2 km）、进入马赫、侧偏角、气象风场、太阳角与机队组合（Gripen/Typhoon/Rafale 对阵 J-20A/Su-57/J-10A），覆盖 Meteor、MICA-EM/IR、PL-15、PL-12、R-77M 与多款红外近距弹。",
    "tags": ["bvr", "ramjet", "meteor", "pl15", "r77m", "randomized", "tacview", "live"],
    "origin_lat": 36.20,
    "origin_lon": -122.80,
    "local_solar_hour": 11.5,
    "weather": "few",
    "sea_state": 2,
    "default_view": "tacview",
    "duration_s": 210.0,
}


def setup(sim):
    rng = sim.rng
    # Rich anti-overfitting initialization randomization
    sep_km = rng.uniform(74.0, 114.0)
    base_alt = rng.uniform(8600.0, 13000.0)
    alt_split = rng.uniform(-1100.0, 1100.0)
    blue_spd = rng.uniform(305.0, 385.0)
    red_spd = rng.uniform(305.0, 385.0)
    lat_offset_deg = rng.uniform(-0.12, 0.12)
    hdg_jit_b = rng.uniform(-14.0, 14.0)
    hdg_jit_r = rng.uniform(-14.0, 14.0)
    weather = rng.choice(["clear", "few", "scattered"])
    sea_state = rng.randint(1, 3)
    wind_dir = rng.uniform(0.0, 360.0)
    wind_spd = rng.uniform(4.0, 18.0)
    solar_hr = rng.uniform(7.5, 17.5)
    blue_crank = rng.choice([-1.0, 1.0]) * rng.uniform(38.0, 54.0)
    red_crank = rng.choice([-1.0, 1.0]) * rng.uniform(38.0, 54.0)

    # Randomized 4v4 aircraft / missile matchup
    blue_variant = rng.choice(["gripen_typhoon", "gripen_rafale", "typhoon_rafale"])
    red_variant = rng.choice(["j20_su57", "j10_su57", "j20_j10"])

    sim.set_environment(
        weather=weather, sea_state=sea_state,
        wind_direction_deg=wind_dir, wind_speed_ms=wind_spd,
        local_solar_hour=solar_hr,
    )

    center_lat = 36.20
    center_lon = -122.80
    half_lon = (0.5 * sep_km * 1000.0) / (6371000.0 * math.cos(math.radians(center_lat))) * (180.0 / math.pi)
    b_lon = center_lon - half_lon
    r_lon = center_lon + half_lon

    blue_specs = {
        "gripen_typhoon": [
            ("blue-gripen-1", "jsbsim:gripen", "air-to-air", None, "meteor", "iris-t", 88000.0, 52000.0, 29000.0),
            ("blue-gripen-2", "jsbsim:gripen", "air-to-air", None, "meteor", "iris-t", 88000.0, 52000.0, 29000.0),
            ("blue-typhoon-3", "jsbsim:typhoon", "air-to-air", {5: "meteor", 6: "meteor", 8: "meteor", 9: "meteor", 1: "asraam", 13: "asraam"}, "meteor", "asraam", 86000.0, 50000.0, 28000.0),
            ("blue-typhoon-4", "jsbsim:typhoon", "air-to-air", {5: "aim-120c", 6: "aim-120c", 8: "aim-120c", 9: "aim-120c", 1: "asraam", 13: "asraam"}, "aim-120c", "asraam", 62000.0, 38000.0, 24000.0),
        ],
        "gripen_rafale": [
            ("blue-gripen-1", "jsbsim:gripen", "air-to-air", None, "meteor", "iris-t", 88000.0, 52000.0, 29000.0),
            ("blue-gripen-2", "jsbsim:gripen", "air-to-air", None, "meteor", "iris-t", 88000.0, 52000.0, 29000.0),
            ("blue-rafale-3", "jsbsim:rafale", "air-to-air", {2: "mica-em", 13: "mica-em", 5: "mica-em", 10: "mica-em", 1: "mica-ir", 14: "mica-ir"}, "mica-em", "mica-ir", 54000.0, 34000.0, 22000.0),
            ("blue-rafale-4", "jsbsim:rafale", "air-to-air", {2: "meteor", 13: "meteor", 5: "mica-em", 10: "mica-em", 1: "mica-ir", 14: "mica-ir"}, "meteor", "mica-ir", 84000.0, 48000.0, 26000.0),
        ],
        "typhoon_rafale": [
            ("blue-typhoon-1", "jsbsim:typhoon", "air-to-air", {5: "meteor", 6: "meteor", 8: "meteor", 9: "meteor", 1: "asraam", 13: "asraam"}, "meteor", "asraam", 86000.0, 52000.0, 28000.0),
            ("blue-typhoon-2", "jsbsim:typhoon", "air-to-air", {5: "meteor", 6: "meteor", 8: "meteor", 9: "meteor", 1: "iris-t", 13: "iris-t"}, "meteor", "iris-t", 86000.0, 52000.0, 28000.0),
            ("blue-rafale-3", "jsbsim:rafale", "air-to-air", {2: "mica-em", 13: "mica-em", 5: "mica-em", 10: "mica-em", 1: "mica-ir", 14: "mica-ir"}, "mica-em", "mica-ir", 54000.0, 34000.0, 22000.0),
            ("blue-rafale-4", "jsbsim:rafale", "air-to-air", {2: "mica-em", 13: "mica-em", 5: "mica-em", 10: "mica-em", 1: "mica-ir", 14: "mica-ir"}, "mica-em", "mica-ir", 54000.0, 34000.0, 22000.0),
        ],
    }[blue_variant]

    red_specs = {
        "j20_su57": [
            ("red-dragon-1", "jsbsim:j20a", "internal air-to-air", None, "pl-15", "pl-10", 84000.0, 50000.0, 27000.0),
            ("red-dragon-2", "jsbsim:j20a", "internal air-to-air", None, "pl-15", "pl-10", 84000.0, 50000.0, 27000.0),
            ("red-felon-3", "jsbsim:su57", "internal air-to-air", {5: "r-77m", 6: "r-77m", 7: "r-77m", 8: "r-77m", 4: "r-73", 9: "r-73"}, "r-77m", "r-73", 68000.0, 42000.0, 25000.0),
            ("red-felon-4", "jsbsim:su57", "internal air-to-air", {5: "r-77m", 6: "r-77m", 7: "r-77m", 8: "r-77m", 4: "r-73", 9: "r-73"}, "r-77m", "r-73", 68000.0, 42000.0, 25000.0),
        ],
        "j10_su57": [
            ("red-vigorous-1", "jsbsim:j10a", "air-to-air", {2: "pl-12", 3: "pl-12", 9: "pl-12", 10: "pl-12", 1: "pl-8", 11: "pl-8"}, "pl-12", "pl-8", 64000.0, 38000.0, 24000.0),
            ("red-vigorous-2", "jsbsim:j10a", "air-to-air", {2: "pl-12", 3: "pl-12", 9: "pl-12", 10: "pl-12", 1: "pl-10", 11: "pl-10"}, "pl-12", "pl-10", 64000.0, 38000.0, 24000.0),
            ("red-felon-3", "jsbsim:su57", "internal air-to-air", {5: "r-77m", 6: "r-77m", 7: "r-77m", 8: "r-77m", 4: "r-73", 9: "r-73"}, "r-77m", "r-73", 68000.0, 42000.0, 25000.0),
            ("red-felon-4", "jsbsim:su57", "internal air-to-air", {5: "r-77m", 6: "r-77m", 7: "r-77m", 8: "r-77m", 4: "r-73", 9: "r-73"}, "r-77m", "r-73", 68000.0, 42000.0, 25000.0),
        ],
        "j20_j10": [
            ("red-dragon-1", "jsbsim:j20a", "internal air-to-air", None, "pl-15", "pl-10", 84000.0, 50000.0, 27000.0),
            ("red-dragon-2", "jsbsim:j20a", "internal air-to-air", None, "pl-15", "pl-10", 84000.0, 50000.0, 27000.0),
            ("red-vigorous-3", "jsbsim:j10a", "air-to-air", {2: "pl-12", 3: "pl-12", 9: "pl-12", 10: "pl-12", 1: "pl-8", 11: "pl-8"}, "pl-12", "pl-8", 64000.0, 38000.0, 24000.0),
            ("red-vigorous-4", "jsbsim:j10a", "air-to-air", {2: "pl-12", 3: "pl-12", 9: "pl-12", 10: "pl-12", 1: "pl-10", 11: "pl-10"}, "pl-12", "pl-10", 64000.0, 38000.0, 24000.0),
        ],
    }[red_variant]

    lat_offsets = [0.09, -0.09, 0.16, -0.16]
    lon_stagger = [0.0, -0.05, -0.10, -0.12]
    blue_ids, red_ids, ctrls = [], [], []

    for i, (cs, model, lo, stores, w_bvr, w_wvr, r_pi, r_tr, mar) in enumerate(blue_specs):
        alt_i = max(7200.0, min(13600.0, base_alt + (0.5 * alt_split if i < 2 else -0.5 * alt_split) + rng.uniform(-350.0, 350.0)))
        kw = dict(loadout=lo, fuel_fraction=rng.uniform(0.72, 0.85), behavior="none")
        if stores is not None:
            kw["stores"] = stores
        aid = sim.add_aircraft(
            cs, model, side="blue",
            latitude_deg=center_lat + lat_offsets[i],
            longitude_deg=b_lon + lon_stagger[i],
            altitude_msl_m=alt_i,
            heading_deg=(90.0 + hdg_jit_b) % 360.0,
            airspeed_ms=blue_spd + rng.uniform(-12.0, 12.0),
            **kw,
        )
        blue_ids.append(aid)
        ctrls.append(BvrCombatController(
            callsign=aid, side="blue", element_role="lead" if i % 2 == 0 else "wingman",
            patrol_heading_deg=(90.0 + hdg_jit_b) % 360.0, patrol_altitude_m=alt_i,
            patrol_speed_ms=blue_spd, weapon_store=w_bvr, wvr_weapon_store=w_wvr,
            r_pi_m=r_pi * rng.uniform(0.88, 1.06), r_tr_m=r_tr * rng.uniform(0.88, 1.06),
            mar_m=mar, crank_deg=blue_crank if i % 2 == 0 else -blue_crank,
            crank_duration_s=rng.uniform(12.0, 16.0),
        ))

    for i, (cs, model, lo, stores, w_bvr, w_wvr, r_pi, r_tr, mar) in enumerate(red_specs):
        alt_i = max(7200.0, min(13600.0, base_alt - (0.5 * alt_split if i < 2 else -0.5 * alt_split) + rng.uniform(-350.0, 350.0)))
        kw = dict(loadout=lo, fuel_fraction=rng.uniform(0.72, 0.85), behavior="none")
        if stores is not None:
            kw["stores"] = stores
        aid = sim.add_aircraft(
            cs, model, side="red",
            latitude_deg=center_lat + lat_offset_deg + lat_offsets[i],
            longitude_deg=r_lon - lon_stagger[i],
            altitude_msl_m=alt_i,
            heading_deg=(270.0 + hdg_jit_r) % 360.0,
            airspeed_ms=red_spd + rng.uniform(-12.0, 12.0),
            **kw,
        )
        red_ids.append(aid)
        ctrls.append(BvrCombatController(
            callsign=aid, side="red", element_role="lead" if i % 2 == 0 else "wingman",
            patrol_heading_deg=(270.0 + hdg_jit_r) % 360.0, patrol_altitude_m=alt_i,
            patrol_speed_ms=red_spd, weapon_store=w_bvr, wvr_weapon_store=w_wvr,
            r_pi_m=r_pi * rng.uniform(0.88, 1.06), r_tr_m=r_tr * rng.uniform(0.88, 1.06),
            mar_m=mar, crank_deg=red_crank if i % 2 == 0 else -red_crank,
            crank_duration_s=rng.uniform(12.0, 16.0),
        ))

    sim.add_datalink("blue-net", blue_ids, range_m=380000.0, position_period_s=0.5, tracks_period_s=0.5)
    sim.add_datalink("red-net", red_ids, range_m=380000.0, position_period_s=0.5, tracks_period_s=0.5)
    sim.user_state.update({
        "controllers": {c.callsign: c for c in ctrls},
        "setup_config": {
            "sep_km": round(sep_km, 1), "base_alt_m": round(base_alt, 0),
            "blue_variant": blue_variant, "red_variant": red_variant,
            "weather": weather, "solar_hr": round(solar_hr, 1),
        },
    })
    sim.focus_camera(blue_ids[0])
    sim.log(f"Ramjet vs Dual-Pulse BVR: {blue_variant} vs {red_variant}, sep={sep_km:.0f} km, alt={base_alt/1000:.1f} km, wx={weather}")


def on_start(sim):
    for ctrl in sim.user_state.get("controllers", {}).values():
        ctrl.start(sim)


def on_step(sim, t, dt):
    ctrls = sim.user_state.get("controllers", {})
    for ctrl in ctrls.values():
        ctrl.step(sim, t, dt)
    sim.user_state["bvr_telemetry"] = {cs: c.telemetry() for cs, c in ctrls.items()}


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity")
    if action == "chaff" and entity in sim.agents:
        return {"dispensed": bool(sim.dispense(entity, "chaff"))}
    return None
