"""美军福特号与尼米兹号双航母协同起降推演 (CVN-78 Gerald R. Ford / CVN-68 Nimitz)."""

SCENARIO_META = {
    "title": "美军福特号与尼米兹号双航母协同起降 (CVN-78 / CVN-68)",
    "description": "东太平洋双航母并列编队：CVN-78 福特号 EMALS 电磁弹射/3道 AAG 阻拦索与 CVN-68 尼米兹号 C-13 蒸汽弹射/4道 Mk 7 同场 Case I 起降回收。",
    "tags": ["carrier", "usn", "emals", "steam", "case1", "live"],
    "origin_lat": 37.352,
    "origin_lon": -123.148,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 3,
    "default_view": "realistic",
    "duration_s": 240.0,
}


def setup(sim):
    base_wind = 5.5 + sim.rng.uniform(-1.2, 2.8)
    wind_dir = (300.0 + sim.rng.uniform(-10.0, 10.0)) % 360.0
    sim.user_state.update({"base_wind": base_wind, "wind_dir": wind_dir, "next_gust_t": 5.0})
    sim.set_environment(
        weather="few",
        sea_state=3,
        wind_direction_deg=wind_dir,
        wind_speed_ms=base_wind,
        wind_gust_ms=1.5,
        turbulence=0.07,
    )

    cvn78 = sim.add_carrier("CVN-78 Gerald R. Ford", carrier_id="cvn-78", side="blue", latitude_deg=37.3500, longitude_deg=-123.1500, heading_deg=300.0, speed_ms=12.0, sea_state=3)
    cvn68 = sim.add_carrier("CVN-68 Nimitz", carrier_id="cvn-68", side="blue", latitude_deg=37.3540, longitude_deg=-123.1465, heading_deg=300.0, speed_ms=12.0, sea_state=3)

    # EMALS vs C-13 steam catapult launches + dual Case I optical IFLOLS approaches
    ac1 = sim.add_aircraft("blue-ford-1", "jsbsim:fa18c", side="blue", carrier=cvn78, deck_phase="catapult", catapult_index=0, fire_delay_s=1.4 + sim.rng.uniform(0.0, 0.5), target_end_airspeed_ms=76.0, fuel_fraction=0.65)
    ac2 = sim.add_aircraft("blue-nimitz-2", "jsbsim:fa18c", side="blue", carrier=cvn68, deck_phase="catapult", catapult_index=0, fire_delay_s=2.1 + sim.rng.uniform(0.0, 0.7), target_end_airspeed_ms=76.0, fuel_fraction=0.65)
    ac3 = sim.add_aircraft("blue-ford-3", "jsbsim:fa18c", side="blue", carrier=cvn78, deck_phase="approach", range_aft_m=1350.0 + sim.rng.uniform(-60.0, 90.0), airspeed_ms=69.0, glideslope_deg=3.5, hook_down=True, fuel_fraction=0.35)
    ac4 = sim.add_aircraft("blue-nimitz-4", "jsbsim:fa18c", side="blue", carrier=cvn68, deck_phase="approach", range_aft_m=1550.0 + sim.rng.uniform(-60.0, 100.0), airspeed_ms=69.0, glideslope_deg=3.5, hook_down=True, fuel_fraction=0.35)
    ac5 = sim.add_aircraft("blue-growler-5", "jsbsim:ea18g", side="blue", latitude_deg=37.3300, longitude_deg=-123.1900, altitude_msl_m=1500.0, heading_deg=300.0, airspeed_ms=175.0, loadout="self-protection", fuel_fraction=0.72, behavior="carrier_case1", behavior_params={"carrier_id": cvn78, "phase": "cap_overhead", "orbit_radius_m": 6000.0, "pattern_altitude_m": 1500.0, "target_speed_ms": 175.0})

    sim.add_datalink("usn-dual-csg-link16", [ac1, ac2, ac3, ac4, ac5], range_m=280000.0)
    sim.focus_camera(ac1)


def on_step(sim, t, dt):
    if t >= sim.user_state.get("next_gust_t", 5.0):
        sim.user_state["next_gust_t"] = t + sim.rng.uniform(4.0, 8.0)
        spd = max(2.5, sim.user_state["base_wind"] + sim.rng.uniform(-1.8, 3.0))
        hdg = (sim.user_state["wind_dir"] + sim.rng.uniform(-8.0, 8.0)) % 360.0
        sim.set_wind(hdg, spd, gust_ms=sim.rng.uniform(0.8, 3.5), turbulence=sim.rng.uniform(0.05, 0.14))


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity") or "blue-ford-1"
    if action in ("launch", "launch_now"):
        return {"launched": sim.fire_catapult(entity), "entity": entity}
    if action == "wave_off":
        sim.set_carrier_hook(entity, deploy=False)
        sim.command_hsa(entity, heading_deg=291.0, speed_ms=138.0, altitude_m=380.0)
        sim.log(f"Case I wave-off executed for {entity}")
        return {"wave_off": True, "entity": entity}
    if action == "clear_deck":
        return {"released": sim.release_arrestment(entity), "entity": entity}
    return None
