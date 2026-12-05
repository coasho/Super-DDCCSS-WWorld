"""双机视距内大迎角近距格斗推演 (2v2 WVR ACM: F-16C / F/A-18C vs MiG-29A / Su-27S)."""

SCENARIO_META = {
    "title": "双机视距内大迎角近距格斗 (2v2 WVR)",
    "description": "6 km 视距内迎头交叉进入高过载格斗，每次实时推演随机生成单环/双环拉转战术分支与近距诱饵释放，支持写实与 Tacview 实时切换。",
    "tags": ["wvr", "dogfight", "acm", "2v2", "tacview", "live"],
    "origin_lat": 37.60,
    "origin_lon": -122.55,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 1,
    "default_view": "tacview",
    "duration_s": 120.0,
}


def setup(sim):
    # Randomize 1-circle vs 2-circle merge geometry per seed
    one_circle = bool(sim.rng.randint(0, 1))
    b_turn = "left" if sim.rng.randint(0, 1) else "right"
    r_turn = b_turn if one_circle else ("right" if b_turn == "left" else "left")
    alt_base = 4500.0 + sim.rng.uniform(-350.0, 450.0)
    sim.user_state.update({"one_circle": one_circle, "next_flare_t": 8.0})
    sim.set_environment(weather="few", sea_state=1, wind_direction_deg=270.0, wind_speed_ms=4.0)

    v1 = sim.add_aircraft("blue-viper-1", "jsbsim:f16c", side="blue", latitude_deg=37.604, longitude_deg=-122.585, altitude_msl_m=alt_base, heading_deg=90.0, airspeed_ms=235.0, loadout="air superiority", fuel_fraction=0.60, behavior="dogfight", behavior_params={"turn_direction": b_turn, "combat_altitude_m": alt_base, "combat_speed_ms": 235.0, "weapon_store": "aim-9x"})
    h2 = sim.add_aircraft("blue-hornet-2", "jsbsim:fa18c", side="blue", latitude_deg=37.596, longitude_deg=-122.592, altitude_msl_m=alt_base + 220.0, heading_deg=90.0, airspeed_ms=225.0, loadout="air-to-air", fuel_fraction=0.60, behavior="dogfight", behavior_params={"turn_direction": "right" if b_turn == "left" else "left", "combat_altitude_m": alt_base + 220.0, "combat_speed_ms": 225.0, "weapon_store": "aim-9x"})
    m1 = sim.add_aircraft("red-fulcrum-1", "jsbsim:mig29a", side="red", latitude_deg=37.604, longitude_deg=-122.515, altitude_msl_m=alt_base + 50.0, heading_deg=270.0, airspeed_ms=235.0, loadout="air-to-air", fuel_fraction=0.60, behavior="dogfight", behavior_params={"turn_direction": r_turn, "combat_altitude_m": alt_base + 50.0, "combat_speed_ms": 235.0, "weapon_store": "r-73"})
    s2 = sim.add_aircraft("red-flanker-2", "jsbsim:su27s", side="red", latitude_deg=37.596, longitude_deg=-122.508, altitude_msl_m=alt_base + 250.0, heading_deg=270.0, airspeed_ms=230.0, loadout="air-to-air", fuel_fraction=0.60, behavior="dogfight", behavior_params={"turn_direction": "right" if r_turn == "left" else "left", "combat_altitude_m": alt_base + 250.0, "combat_speed_ms": 230.0, "weapon_store": "r-73"})

    sim.add_datalink("blue-wvr", [v1, h2], range_m=120000.0, position_period_s=0.5, tracks_period_s=0.5)
    sim.add_datalink("red-wvr", [m1, s2], range_m=120000.0, position_period_s=0.5, tracks_period_s=0.5)
    sim.focus_camera(v1)
    sim.log(f"WVR merge geometry: {'1-circle' if one_circle else '2-circle'} (blue={b_turn}, red={r_turn})")


def on_step(sim, t, dt):
    if t >= sim.user_state.get("next_flare_t", 8.0):
        sim.user_state["next_flare_t"] = t + sim.rng.uniform(5.0, 9.0)
        pick = sim.rng.choice(["blue-viper-1", "blue-hornet-2", "red-fulcrum-1", "red-flanker-2"])
        if pick in sim.agents:
            try:
                sim.dispense(pick, "flare")
            except Exception:
                pass


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity") or "blue-viper-1"
    if action == "switch_circle" and entity in sim.agents:
        new_dir = (cmd.get("params") or {}).get("turn_direction", "right")
        sim.submit_behavior(entity, "dogfight", turn_direction=new_dir)
        sim.log(f"{entity} switched ACM turn direction to {new_dir}")
        return {"entity": entity, "turn_direction": new_dir}
    if action == "flare" and entity in sim.agents:
        sim.dispense(entity, "flare")
        return {"flare_dispensed": True, "entity": entity}
    if action == "disengage" and entity in sim.agents:
        sim.submit_behavior(entity, "hsa", heading_deg=270.0 if entity.startswith("blue") else 90.0, speed_ms=280.0, altitude_m=6000.0)
        return {"disengaged": True, "entity": entity}
    return None
