"""预警机指挥 4v4 超视距体系空战 (E-3G / F-22A / EA-18G vs J-20A / Su-57)."""

from tactics.awacs_c2 import AwacsC2Controller
from tactics.bvr_fighter import BvrFighterController
from tactics.ew_soj import StandoffJammerController

SCENARIO_META = {
    "title": "预警机指挥 4v4 超视距体系空战 (E-3G / F-22A vs J-20A / Su-57)",
    "description": "蓝方 E-3G 预警机 Link-16 态势引导与 EA-18G 随队电子压制掩护 F-22A 双机编队，对抗红方 J-20A / Su-57 隐身编队；全程严格基于合法 Agent 传感器与数据链执行目标分配、高空爬升拉偏、F-Pole 侧滑引导与 MAR 置尾规避。",
    "tags": ["bvr", "awacs", "ew", "link16", "4v4", "tacview", "live"],
    "origin_lat": 37.50,
    "origin_lon": -123.00,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 2,
    "default_view": "tacview",
    "duration_s": 240.0,
}


def setup(sim):
    # Realistic ~70-86 km randomized initial BVR separation with Lead/Wingman tactical spread & seeded crank polarity
    blue_crank = sim.rng.choice([-1.0, 1.0]) * sim.rng.uniform(44.0, 52.0)
    red_crank = sim.rng.choice([-1.0, 1.0]) * sim.rng.uniform(44.0, 52.0)
    alt_jit = sim.rng.uniform(-450.0, 450.0)
    sep_jit_lon = sim.rng.uniform(-0.04, 0.04)
    spd_jit_b = sim.rng.uniform(-12.0, 14.0)
    spd_jit_r = sim.rng.uniform(-12.0, 14.0)
    lat_jit_r = sim.rng.uniform(-0.04, 0.04)
    weather = sim.rng.choice(["clear", "few", "scattered"])
    solar_hr = sim.rng.uniform(8.0, 17.0)
    sim.user_state.update({"blue_crank": blue_crank, "red_crank": red_crank})
    sim.set_environment(
        weather=weather,
        sea_state=sim.rng.randint(1, 3),
        wind_direction_deg=sim.rng.uniform(0.0, 360.0),
        wind_speed_ms=sim.rng.uniform(4.0, 15.0),
        local_solar_hour=solar_hr,
    )

    aim120d_bay = {4: "aim-120d", 5: "aim-120d", 6: "aim-120d", 7: "aim-120d", 8: "aim-120d", 9: "aim-120d"}

    # Blue Force: E-3G AWACS + EA-18G SOJ + 2x F-22A (Shooter/Cover tactical spread)
    magic = sim.add_aircraft(
        "blue-magic-1", "jsbsim:e3g", side="blue",
        latitude_deg=37.50, longitude_deg=-123.95, altitude_msl_m=10200.0,
        heading_deg=90.0, airspeed_ms=215.0, fuel_fraction=0.75, behavior="none",
    )
    g1 = sim.add_aircraft(
        "blue-growler-1", "jsbsim:ea18g", side="blue",
        latitude_deg=37.50, longitude_deg=-123.68, altitude_msl_m=9800.0,
        heading_deg=0.0, airspeed_ms=245.0, loadout="jamming pods", fuel_fraction=0.82, behavior="none",
    )
    r1 = sim.add_aircraft(
        "blue-raptor-1", "jsbsim:f22a", side="blue",
        latitude_deg=37.57, longitude_deg=-123.30 - sep_jit_lon, altitude_msl_m=12400.0 + alt_jit,
        heading_deg=90.0, airspeed_ms=365.0 + spd_jit_b, loadout="air superiority", stores=aim120d_bay,
        fuel_fraction=0.80, behavior="none",
    )
    r2 = sim.add_aircraft(
        "blue-raptor-2", "jsbsim:f22a", side="blue",
        latitude_deg=37.43, longitude_deg=-123.34 - sep_jit_lon, altitude_msl_m=11800.0 - 0.5 * alt_jit,
        heading_deg=90.0, airspeed_ms=360.0 + spd_jit_b, loadout="air superiority", stores=aim120d_bay,
        fuel_fraction=0.80, behavior="none",
    )

    # Red Force: 2x J-20A lead element + 2x Su-57 trailing cover element
    d1 = sim.add_aircraft(
        "red-dragon-1", "jsbsim:j20a", side="red",
        latitude_deg=37.57 + lat_jit_r, longitude_deg=-122.57 + sep_jit_lon, altitude_msl_m=12300.0 - alt_jit,
        heading_deg=270.0, airspeed_ms=365.0 + spd_jit_r, loadout="internal air-to-air",
        fuel_fraction=0.80, behavior="none",
    )
    d2 = sim.add_aircraft(
        "red-dragon-2", "jsbsim:j20a", side="red",
        latitude_deg=37.43 + lat_jit_r, longitude_deg=-122.53 + sep_jit_lon, altitude_msl_m=11700.0 + 0.5 * alt_jit,
        heading_deg=270.0, airspeed_ms=360.0 + spd_jit_r, loadout="internal air-to-air",
        fuel_fraction=0.80, behavior="none",
    )
    f1 = sim.add_aircraft(
        "red-felon-1", "jsbsim:su57", side="red",
        latitude_deg=37.63 + lat_jit_r, longitude_deg=-122.46 + sep_jit_lon, altitude_msl_m=11300.0,
        heading_deg=270.0, airspeed_ms=350.0 + spd_jit_r, loadout="internal air-to-air",
        fuel_fraction=0.80, behavior="none",
    )
    f2 = sim.add_aircraft(
        "red-felon-2", "jsbsim:su57", side="red",
        latitude_deg=37.37 + lat_jit_r, longitude_deg=-122.46 + sep_jit_lon, altitude_msl_m=10900.0,
        heading_deg=270.0, airspeed_ms=350.0 + spd_jit_r, loadout="internal air-to-air",
        fuel_fraction=0.80, behavior="none",
    )

    sim.add_datalink("blue-link16", [magic, r1, r2, g1], range_m=420000.0, position_period_s=0.5, tracks_period_s=0.5)
    sim.add_datalink("red-link", [d1, d2, f1, f2], range_m=380000.0, position_period_s=0.5, tracks_period_s=0.5)
    sim.assign_c2_role(magic, role="QB", subordinates=[r1, r2, g1], strike_policy="auto_approve")

    controllers = [
        AwacsC2Controller(
            callsign=magic, orbit_lat_deg=37.50, orbit_lon_deg=-124.05,
            orbit_altitude_m=10200.0, orbit_radius_m=18000.0, orbit_speed_ms=215.0,
        ),
        StandoffJammerController(
            callsign=g1, orbit_lat_deg=37.50, orbit_lon_deg=-123.78,
            orbit_altitude_m=9800.0, orbit_radius_m=12000.0, orbit_speed_ms=245.0, threat_sector_deg=90.0,
        ),
        BvrFighterController(
            callsign=r1, side="blue", element_role="lead", patrol_heading_deg=90.0,
            patrol_altitude_m=12400.0 + alt_jit, patrol_speed_ms=365.0,
            weapon_store="aim-120d", wvr_weapon_store="aim-9x",
            r_pi_m=56000.0, r_tr_m=36000.0, mar_m=25000.0, crank_deg=blue_crank,
        ),
        BvrFighterController(
            callsign=r2, side="blue", element_role="wingman", patrol_heading_deg=90.0,
            patrol_altitude_m=11800.0 - 0.5 * alt_jit, patrol_speed_ms=360.0,
            weapon_store="aim-120d", wvr_weapon_store="aim-9x",
            r_pi_m=56000.0, r_tr_m=36000.0, mar_m=25000.0, crank_deg=-blue_crank,
        ),
        BvrFighterController(
            callsign=d1, side="red", element_role="lead", patrol_heading_deg=270.0,
            patrol_altitude_m=12300.0 - alt_jit, patrol_speed_ms=365.0,
            weapon_store="pl-15", wvr_weapon_store="pl-10",
            r_pi_m=56000.0, r_tr_m=36000.0, mar_m=25000.0, crank_deg=red_crank,
        ),
        BvrFighterController(
            callsign=d2, side="red", element_role="wingman", patrol_heading_deg=270.0,
            patrol_altitude_m=11700.0 + 0.5 * alt_jit, patrol_speed_ms=360.0,
            weapon_store="pl-15", wvr_weapon_store="pl-10",
            r_pi_m=56000.0, r_tr_m=36000.0, mar_m=25000.0, crank_deg=-red_crank,
        ),
        BvrFighterController(
            callsign=f1, side="red", element_role="lead", patrol_heading_deg=270.0,
            patrol_altitude_m=11300.0, patrol_speed_ms=350.0,
            weapon_store="r-77m", wvr_weapon_store="r-73",
            r_pi_m=50000.0, r_tr_m=34000.0, mar_m=24000.0, crank_deg=red_crank,
        ),
        BvrFighterController(
            callsign=f2, side="red", element_role="wingman", patrol_heading_deg=270.0,
            patrol_altitude_m=10900.0, patrol_speed_ms=350.0,
            weapon_store="r-77m", wvr_weapon_store="r-73",
            r_pi_m=50000.0, r_tr_m=34000.0, mar_m=24000.0, crank_deg=-red_crank,
        ),
    ]
    sim.user_state["bvr_controllers"] = {c.callsign: c for c in controllers}
    sim.focus_camera(r1)


def on_start(sim):
    for ctrl in sim.user_state.get("bvr_controllers", {}).values():
        ctrl.start(sim)


def on_step(sim, t, dt):
    ctrls = sim.user_state.get("bvr_controllers", {})
    for ctrl in ctrls.values():
        ctrl.step(sim, t, dt)
    sim.user_state["bvr_telemetry"] = {
        cs: c.telemetry() for cs, c in ctrls.items() if isinstance(c, BvrFighterController)
    }


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity") or "blue-raptor-1"
    params = cmd.get("params") or {}
    if action == "crank" and entity in sim.agents:
        delta = float(params.get("delta_deg", 50.0))
        base_h = 90.0 if entity.startswith("blue") else 270.0
        sim.command_hsa(entity, heading_deg=(base_h + delta) % 360.0, speed_ms=330.0)
        sim.log(f"{entity} ordered to crank {(base_h + delta) % 360.0:.0f} deg")
        return {"cranked": True, "entity": entity}
    if action == "chaff" and entity in sim.agents:
        disp = sim.dispense(entity, "chaff") or sim.dispense(entity, "flare")
        return {"chaff_dispensed": bool(disp), "entity": entity}
    return None
