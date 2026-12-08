"""双机视距内大迎角近距格斗推演 (2v2 WVR ACM: F-16C / F/A-18C vs MiG-29A / Su-27S)."""

from tactics.acm_bfm import AcmFighterController

SCENARIO_META = {
    "title": "双机视距内大迎角近距格斗 (2v2 WVR)",
    "description": "4.4 km 视距内中性迎头交会（严禁交会前盲射导弹），交会后按主攻/掩护分工展开 1-Circle / 2-Circle 高低悠悠能量机动、大离轴 AIM-9X / R-73 红外格斗弹与航炮跟踪射击。",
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
    # Seeded 1-circle vs 2-circle neutral visual merge (~4.1-4.7 km head-on -> merge at t ~ 8.5-9.5 s)
    one_circle = bool(sim.rng.randint(0, 1))
    b_turn = "left" if sim.rng.randint(0, 1) else "right"
    r_turn = b_turn if one_circle else ("right" if b_turn == "left" else "left")
    alt_base = 4600.0 + sim.rng.uniform(-550.0, 550.0)
    spd_jit = sim.rng.uniform(-8.0, 8.0)
    sep_jit = sim.rng.uniform(-0.0015, 0.0015)
    sim.user_state.update({"one_circle": one_circle})
    sim.set_environment(
        weather=sim.rng.choice(["clear", "few", "scattered"]),
        sea_state=sim.rng.randint(0, 2),
        wind_direction_deg=sim.rng.uniform(0.0, 360.0),
        wind_speed_ms=sim.rng.uniform(2.0, 11.0),
        local_solar_hour=sim.rng.uniform(8.5, 16.5),
    )

    v1 = sim.add_aircraft(
        "blue-viper-1", "jsbsim:f16c", side="blue",
        latitude_deg=37.603, longitude_deg=-122.578 - sep_jit, altitude_msl_m=alt_base,
        heading_deg=90.0, airspeed_ms=238.0 + spd_jit, loadout="air superiority",
        fuel_fraction=0.58, behavior="none",
    )
    h2 = sim.add_aircraft(
        "blue-hornet-2", "jsbsim:fa18c", side="blue",
        latitude_deg=37.593, longitude_deg=-122.583 - sep_jit, altitude_msl_m=alt_base + 220.0,
        heading_deg=90.0, airspeed_ms=234.0 + spd_jit, loadout="air-to-air", stores={1: "aim-9x", 9: "aim-9x"},
        fuel_fraction=0.58, behavior="none",
    )
    m1 = sim.add_aircraft(
        "red-fulcrum-1", "jsbsim:mig29a", side="red",
        latitude_deg=37.601, longitude_deg=-122.522 + sep_jit, altitude_msl_m=alt_base + 50.0,
        heading_deg=270.0, airspeed_ms=238.0 - spd_jit, loadout="air-to-air",
        fuel_fraction=0.58, behavior="none",
    )
    s2 = sim.add_aircraft(
        "red-flanker-2", "jsbsim:su27s", side="red",
        latitude_deg=37.591, longitude_deg=-122.517 + sep_jit, altitude_msl_m=alt_base + 250.0,
        heading_deg=270.0, airspeed_ms=234.0 - spd_jit, loadout="air-to-air",
        fuel_fraction=0.58, behavior="none",
    )

    sim.add_datalink("blue-wvr", [v1, h2], range_m=120000.0, position_period_s=0.35, tracks_period_s=0.35)
    sim.add_datalink("red-wvr", [m1, s2], range_m=120000.0, position_period_s=0.35, tracks_period_s=0.35)

    ctrls = [
        AcmFighterController(
            callsign=v1, side="blue", role="engaged", turn_direction=b_turn,
            initial_heading_deg=90.0, combat_altitude_m=alt_base, corner_speed_ms=238.0,
            weapon_store="aim-9x", max_shots=4,
        ),
        AcmFighterController(
            callsign=h2, side="blue", role="support", turn_direction="right" if b_turn == "left" else "left",
            initial_heading_deg=90.0, combat_altitude_m=alt_base + 220.0, corner_speed_ms=234.0,
            weapon_store="aim-9x", max_shots=4,
        ),
        AcmFighterController(
            callsign=m1, side="red", role="engaged", turn_direction=r_turn,
            initial_heading_deg=270.0, combat_altitude_m=alt_base + 50.0, corner_speed_ms=238.0,
            weapon_store="r-73", max_shots=4,
        ),
        AcmFighterController(
            callsign=s2, side="red", role="support", turn_direction="right" if r_turn == "left" else "left",
            initial_heading_deg=270.0, combat_altitude_m=alt_base + 250.0, corner_speed_ms=234.0,
            weapon_store="r-73", max_shots=4,
        ),
    ]
    sim.user_state["wvr_controllers"] = {c.callsign: c for c in ctrls}
    sim.focus_camera(v1)
    sim.log(f"WVR merge geometry: {'1-circle' if one_circle else '2-circle'} (blue={b_turn}, red={r_turn})")


def on_start(sim):
    for ctrl in sim.user_state.get("wvr_controllers", {}).values():
        ctrl.start(sim)


def on_step(sim, t, dt):
    ctrls = sim.user_state.get("wvr_controllers", {})
    for ctrl in ctrls.values():
        ctrl.step(sim, t, dt)
    sim.user_state["wvr_telemetry"] = {cs: c.telemetry() for cs, c in ctrls.items()}


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity") or "blue-viper-1"
    ctrls = sim.user_state.get("wvr_controllers", {})
    if action == "switch_circle" and entity in ctrls:
        new_dir = str((cmd.get("params") or {}).get("turn_direction", "right")).lower()
        ctrls[entity].turn_sign = -1.0 if new_dir == "left" else 1.0
        sim.log(f"{entity} switched ACM turn direction to {new_dir}")
        return {"entity": entity, "turn_direction": new_dir}
    if action == "flare" and entity in sim.agents:
        disp = sim.dispense(entity, "flare")
        return {"flare_dispensed": bool(disp), "entity": entity}
    if action == "disengage" and entity in sim.agents:
        if entity in ctrls:
            ctrls[entity].disengaged = True
        sim.command_hsa(entity, heading_deg=270.0 if entity.startswith("blue") else 90.0, speed_ms=280.0, altitude_m=6000.0)
        return {"disengaged": True, "entity": entity}
    return None
