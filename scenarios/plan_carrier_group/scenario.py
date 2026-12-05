"""中国海军三航母编队实时起降推演 (CV-16 辽宁舰 / CV-17 山东舰 / CV-18 福建舰)."""

SCENARIO_META = {
    "title": "中国海军三航母编队实时起降 (CV-16 / CV-17 / CV-18)",
    "description": "南海三级海况三航母协同：辽宁舰 14° 滑跃、山东舰 12° 滑跃满加力起飞、福建舰电磁弹射与四道索阻拦着舰，含实时阵风扰动与放飞指令。",
    "tags": ["carrier", "plan", "stobar", "catobar", "emals", "live"],
    "origin_lat": 22.0,
    "origin_lon": 115.0,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 3,
    "default_view": "realistic",
    "duration_s": 240.0,
}


def setup(sim):
    # Seed-varied maritime headwind across the carrier flight decks
    base_wind = 5.5 + sim.rng.uniform(-1.5, 3.0)
    wind_dir = (360.0 + sim.rng.uniform(-12.0, 12.0)) % 360.0
    sim.user_state.update({"base_wind": base_wind, "wind_dir": wind_dir, "next_gust_t": 4.0})
    sim.set_environment(
        weather="few",
        sea_state=3,
        wind_direction_deg=wind_dir,
        wind_speed_ms=base_wind,
        wind_gust_ms=1.8,
        turbulence=0.08,
    )

    # Three dynamic 6-DOF PLAN carriers steaming North in formation
    cv16 = sim.add_carrier("CV-16 Liaoning", carrier_id="cv-16", side="red", latitude_deg=22.0000, longitude_deg=115.0000, heading_deg=0.0, speed_ms=13.0, sea_state=3)
    cv17 = sim.add_carrier("CV-17 Shandong", carrier_id="cv-17", side="red", latitude_deg=22.0024, longitude_deg=115.0040, heading_deg=0.0, speed_ms=13.0, sea_state=3)
    cv18 = sim.add_carrier("CV-18 Fujian", carrier_id="cv-18", side="red", latitude_deg=22.0012, longitude_deg=114.9960, heading_deg=0.0, speed_ms=13.0, sea_state=3)

    # 14-deg STOBAR (CV-16), 12-deg STOBAR (CV-17), EMALS CATOBAR (CV-18), Case-I trap, and overhead CAP
    d1 = 1.1 + sim.rng.uniform(0.0, 0.6)
    d2 = 0.9 + sim.rng.uniform(0.0, 0.7)
    d3 = 1.4 + sim.rng.uniform(0.0, 0.8)
    ac1 = sim.add_aircraft("red-shark-1", "jsbsim:su27s", side="red", carrier=cv16, deck_phase="stobar", stobar_spot=0, fire_delay_s=d1, fuel_fraction=0.35)
    ac2 = sim.add_aircraft("red-shark-2", "jsbsim:fa18c", side="red", carrier=cv17, deck_phase="stobar", stobar_spot=2, fire_delay_s=d2, fuel_fraction=0.60)
    ac3 = sim.add_aircraft("red-shark-3", "jsbsim:fa18c", side="red", carrier=cv18, deck_phase="catapult", catapult_index=0, fire_delay_s=d3, target_end_airspeed_ms=76.0, fuel_fraction=0.65)
    ac4 = sim.add_aircraft("red-shark-4", "jsbsim:fa18c", side="red", carrier=cv16, deck_phase="approach", range_aft_m=1350.0 + sim.rng.uniform(-80.0, 120.0), airspeed_ms=69.0, glideslope_deg=3.5, hook_down=True, fuel_fraction=0.35)
    ac5 = sim.add_aircraft("red-shark-5", "jsbsim:ea18g", side="red", latitude_deg=22.0200, longitude_deg=115.0350, altitude_msl_m=1500.0, heading_deg=0.0, airspeed_ms=175.0, loadout="self-protection", fuel_fraction=0.72, behavior="carrier_case1", behavior_params={"carrier_id": cv16, "phase": "cap_overhead", "orbit_radius_m": 6000.0, "pattern_altitude_m": 1500.0, "target_speed_ms": 175.0})

    sim.add_datalink("plan-csg-datalink", [ac1, ac2, ac3, ac4, ac5], range_m=260000.0)
    sim.focus_camera(ac3)


def on_step(sim, t, dt):
    # Stochastic sea-breeze & gust variation during live real-time flight ops
    if t >= sim.user_state.get("next_gust_t", 4.0):
        sim.user_state["next_gust_t"] = t + sim.rng.uniform(3.5, 7.0)
        spd = max(2.0, sim.user_state["base_wind"] + sim.rng.uniform(-2.0, 3.5))
        hdg = (sim.user_state["wind_dir"] + sim.rng.uniform(-10.0, 10.0)) % 360.0
        sim.set_wind(hdg, spd, gust_ms=sim.rng.uniform(1.0, 4.0), turbulence=sim.rng.uniform(0.05, 0.16))


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity") or "red-shark-3"
    if action in ("launch", "launch_now"):
        fired = sim.fire_catapult(entity)
        return {"launched": fired, "entity": entity}
    if action == "wave_off":
        sim.set_carrier_hook(entity, deploy=False)
        sim.command_hsa(entity, heading_deg=353.0, speed_ms=135.0, altitude_m=360.0)
        sim.log(f"wave-off ordered for {entity}")
        return {"wave_off": True, "entity": entity}
    if action == "clear_deck":
        return {"released": sim.release_arrestment(entity), "entity": entity}
    return None
