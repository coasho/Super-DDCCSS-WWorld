"""预警机指挥 4v4 超视距体系空战 (E-3G / F-22A / EA-18G vs J-20A / Su-57)."""

SCENARIO_META = {
    "title": "预警机指挥 4v4 超视距体系空战 (E-3G / F-22A vs J-20A / Su-57)",
    "description": "蓝方 E-3G 预警机 Link-16 引导 F-22A 与 EA-18G 电子压制编队，对抗红方 J-20A / Su-57 隐身编队；随种子产生随机高度差、侧翼偏置与发射后机动分支。",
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
    # Stochastic tactical geometry & F-pole crank polarity per seed (~69-76 km initial BVR separation -> first Fox-3 at t ~ 8-18 s)
    blue_crank = sim.rng.choice([-46.0, 46.0])
    red_crank = sim.rng.choice([-46.0, 46.0])
    alt_jit = sim.rng.uniform(-350.0, 350.0)
    sim.user_state.update({"blue_crank": blue_crank, "red_crank": red_crank})
    sim.set_environment(weather="few", sea_state=2, wind_direction_deg=280.0, wind_speed_ms=9.0 + sim.rng.uniform(-2.0, 4.0))

    aim120d_bay = {4: "aim-120d", 5: "aim-120d", 6: "aim-120d", 7: "aim-120d", 8: "aim-120d", 9: "aim-120d"}

    # Blue Force: E-3G AWACS + 2x F-22A (AIM-120D) + EA-18G Growler active EW escort
    magic = sim.add_aircraft("blue-magic-1", "jsbsim:e3g", side="blue", latitude_deg=37.50, longitude_deg=-123.75, altitude_msl_m=10200.0, heading_deg=90.0, airspeed_ms=215.0, fuel_fraction=0.75, behavior="awacs_orbit", behavior_params={"orbit_lat_deg": 37.50, "orbit_lon_deg": -123.75, "orbit_altitude_m": 10200.0, "orbit_radius_m": 18000.0, "orbit_speed_ms": 215.0, "radar_search": True, "relay_enabled": True})
    r1 = sim.add_aircraft("blue-raptor-1", "jsbsim:f22a", side="blue", latitude_deg=37.57, longitude_deg=-123.34, altitude_msl_m=11500.0 + alt_jit, heading_deg=90.0, airspeed_ms=315.0, loadout="air superiority", stores=aim120d_bay, fuel_fraction=0.80, behavior="bvr_patrol", behavior_params={"patrol_heading_deg": 90.0, "patrol_altitude_m": 11500.0 + alt_jit, "patrol_speed_ms": 315.0, "radar_search": True, "engage_range_m": 63000.0, "mar_range_m": 28000.0, "max_shots": 4, "weapon_store": "aim-120d", "crank_deg": blue_crank})
    r2 = sim.add_aircraft("blue-raptor-2", "jsbsim:f22a", side="blue", latitude_deg=37.43, longitude_deg=-123.34, altitude_msl_m=11200.0 - 0.5 * alt_jit, heading_deg=90.0, airspeed_ms=315.0, loadout="air superiority", stores=aim120d_bay, fuel_fraction=0.80, behavior="bvr_patrol", behavior_params={"patrol_heading_deg": 90.0, "patrol_altitude_m": 11200.0 - 0.5 * alt_jit, "patrol_speed_ms": 315.0, "radar_search": True, "engage_range_m": 63000.0, "mar_range_m": 28000.0, "max_shots": 4, "weapon_store": "aim-120d", "crank_deg": -blue_crank})
    g1 = sim.add_aircraft("blue-growler-1", "jsbsim:ea18g", side="blue", latitude_deg=37.50, longitude_deg=-123.48, altitude_msl_m=9800.0, heading_deg=90.0, airspeed_ms=260.0, loadout="jamming pods", fuel_fraction=0.82, behavior="bvr_patrol", behavior_params={"patrol_heading_deg": 90.0, "patrol_altitude_m": 9800.0, "patrol_speed_ms": 260.0, "radar_search": True, "jamming_support": True})

    # Red Force: 2x J-20A (PL-15) + 2x Su-57 (R-77M) stealth BVR package
    d1 = sim.add_aircraft("red-dragon-1", "jsbsim:j20a", side="red", latitude_deg=37.57, longitude_deg=-122.56, altitude_msl_m=11600.0 - alt_jit, heading_deg=270.0, airspeed_ms=315.0, loadout="internal air-to-air", fuel_fraction=0.80, behavior="bvr_patrol", behavior_params={"patrol_heading_deg": 270.0, "patrol_altitude_m": 11600.0 - alt_jit, "patrol_speed_ms": 315.0, "radar_search": True, "engage_range_m": 63000.0, "mar_range_m": 28000.0, "max_shots": 4, "weapon_store": "pl-15", "crank_deg": red_crank})
    d2 = sim.add_aircraft("red-dragon-2", "jsbsim:j20a", side="red", latitude_deg=37.43, longitude_deg=-122.56, altitude_msl_m=11300.0 + 0.5 * alt_jit, heading_deg=270.0, airspeed_ms=315.0, loadout="internal air-to-air", fuel_fraction=0.80, behavior="bvr_patrol", behavior_params={"patrol_heading_deg": 270.0, "patrol_altitude_m": 11300.0 + 0.5 * alt_jit, "patrol_speed_ms": 315.0, "radar_search": True, "engage_range_m": 63000.0, "mar_range_m": 28000.0, "max_shots": 4, "weapon_store": "pl-15", "crank_deg": -red_crank})
    f1 = sim.add_aircraft("red-felon-1", "jsbsim:su57", side="red", latitude_deg=37.63, longitude_deg=-122.48, altitude_msl_m=10800.0, heading_deg=270.0, airspeed_ms=305.0, loadout="internal air-to-air", fuel_fraction=0.80, behavior="bvr_patrol", behavior_params={"patrol_heading_deg": 270.0, "patrol_altitude_m": 10800.0, "patrol_speed_ms": 305.0, "radar_search": True, "engage_range_m": 63000.0, "mar_range_m": 28000.0, "max_shots": 4, "weapon_store": "r-77m", "crank_deg": red_crank})
    f2 = sim.add_aircraft("red-felon-2", "jsbsim:su57", side="red", latitude_deg=37.37, longitude_deg=-122.48, altitude_msl_m=10500.0, heading_deg=270.0, airspeed_ms=305.0, loadout="internal air-to-air", fuel_fraction=0.80, behavior="bvr_patrol", behavior_params={"patrol_heading_deg": 270.0, "patrol_altitude_m": 10500.0, "patrol_speed_ms": 305.0, "radar_search": True, "engage_range_m": 63000.0, "mar_range_m": 28000.0, "max_shots": 4, "weapon_store": "r-77m", "crank_deg": -red_crank})

    sim.add_datalink("blue-link16", [magic, r1, r2, g1], range_m=400000.0, position_period_s=0.5, tracks_period_s=0.5)
    sim.add_datalink("red-link", [d1, d2, f1, f2], range_m=350000.0, position_period_s=0.5, tracks_period_s=0.5)
    sim.assign_c2_role(magic, role="QB", subordinates=[r1, r2, g1], strike_policy="auto_approve")
    sim.focus_camera(r1)


def on_step(sim, t, dt):
    # Tactical commit, Fox-3 launch, F-pole crank, defensive notch, and reactive decoys
    # execute closed-loop inside `bvr_patrol` strictly via legal Agent sensor/Link-16/RWR tracks.
    pass


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity") or "blue-raptor-1"
    params = cmd.get("params") or {}
    if action == "crank" and entity in sim.agents:
        delta = float(params.get("delta_deg", 50.0))
        base_h = 90.0 if entity.startswith("blue") else 270.0
        sim.command_hsa(entity, heading_deg=(base_h + delta) % 360.0, speed_ms=320.0)
        sim.log(f"{entity} ordered to crank {(base_h + delta) % 360.0:.0f} deg")
        return {"cranked": True, "entity": entity}
    if action == "chaff" and entity in sim.agents:
        disp = sim.dispense(entity, "chaff") or sim.dispense(entity, "flare")
        return {"chaff_dispensed": bool(disp), "entity": entity}
    return None
