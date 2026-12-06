"""双机视距内大迎角近距格斗推演 (2v2 WVR ACM: F-16C / F/A-18C vs MiG-29A / Su-27S)."""

SCENARIO_META = {
    "title": "双机视距内大迎角近距格斗 (2v2 WVR)",
    "description": "4.2 km 视距内迎头高速交会进入 4–7G 三维高低悠悠大迎角近距格斗，实战发射 AIM-9X / R-73 红外格斗弹并触发告警反应式红外诱饵，支持写实与 Tacview 实时切换。",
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
    # Randomize 1-circle vs 2-circle merge geometry per seed (~4.2 km head-on spacing -> merge at t ~ 8-9 s)
    one_circle = bool(sim.rng.randint(0, 1))
    b_turn = "left" if sim.rng.randint(0, 1) else "right"
    r_turn = b_turn if one_circle else ("right" if b_turn == "left" else "left")
    alt_base = 4500.0 + sim.rng.uniform(-300.0, 300.0)
    sim.user_state.update({"one_circle": one_circle})
    sim.set_environment(weather="few", sea_state=1, wind_direction_deg=270.0, wind_speed_ms=4.0)

    v1 = sim.add_aircraft("blue-viper-1", "jsbsim:f16c", side="blue", latitude_deg=37.603, longitude_deg=-122.576, altitude_msl_m=alt_base, heading_deg=90.0, airspeed_ms=235.0, loadout="air superiority", fuel_fraction=0.58, behavior="dogfight", behavior_params={"turn_direction": b_turn, "combat_altitude_m": alt_base, "combat_speed_ms": 235.0, "weapon_store": "aim-9x", "engage_range_m": 5200.0, "max_shots": 4})
    h2 = sim.add_aircraft("blue-hornet-2", "jsbsim:fa18c", side="blue", latitude_deg=37.594, longitude_deg=-122.581, altitude_msl_m=alt_base + 190.0, heading_deg=90.0, airspeed_ms=230.0, loadout="air-to-air", stores={1: "aim-9x", 9: "aim-9x"}, fuel_fraction=0.58, behavior="dogfight", behavior_params={"turn_direction": "right" if b_turn == "left" else "left", "combat_altitude_m": alt_base + 190.0, "combat_speed_ms": 230.0, "weapon_store": "aim-9x", "engage_range_m": 5200.0, "max_shots": 4})
    m1 = sim.add_aircraft("red-fulcrum-1", "jsbsim:mig29a", side="red", latitude_deg=37.601, longitude_deg=-122.524, altitude_msl_m=alt_base + 50.0, heading_deg=270.0, airspeed_ms=235.0, loadout="air-to-air", fuel_fraction=0.58, behavior="dogfight", behavior_params={"turn_direction": r_turn, "combat_altitude_m": alt_base + 50.0, "combat_speed_ms": 235.0, "weapon_store": "r-73", "engage_range_m": 5200.0, "max_shots": 4})
    s2 = sim.add_aircraft("red-flanker-2", "jsbsim:su27s", side="red", latitude_deg=37.592, longitude_deg=-122.519, altitude_msl_m=alt_base + 230.0, heading_deg=270.0, airspeed_ms=230.0, loadout="air-to-air", fuel_fraction=0.58, behavior="dogfight", behavior_params={"turn_direction": "right" if r_turn == "left" else "left", "combat_altitude_m": alt_base + 230.0, "combat_speed_ms": 230.0, "weapon_store": "r-73", "engage_range_m": 5200.0, "max_shots": 4})

    sim.add_datalink("blue-wvr", [v1, h2], range_m=120000.0, position_period_s=0.35, tracks_period_s=0.35)
    sim.add_datalink("red-wvr", [m1, s2], range_m=120000.0, position_period_s=0.35, tracks_period_s=0.35)
    sim.focus_camera(v1)
    sim.log(f"WVR merge geometry: {'1-circle' if one_circle else '2-circle'} (blue={b_turn}, red={r_turn})")


def on_step(sim, t, dt):
    # High-G 3-D pursuit, Fox-2 launches, and reactive threat flares execute closed-loop
    # inside `dogfight` strictly via legal Agent radar/Link-16/RWR perceptions.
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
        disp = sim.dispense(entity, "flare")
        return {"flare_dispensed": bool(disp), "entity": entity}
    if action == "disengage" and entity in sim.agents:
        sim.submit_behavior(entity, "hsa", heading_deg=270.0 if entity.startswith("blue") else 90.0, speed_ms=280.0, altitude_m=6000.0)
        return {"disengaged": True, "entity": entity}
    return None
