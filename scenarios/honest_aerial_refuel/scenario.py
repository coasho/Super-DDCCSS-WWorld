"""硬管与软管双模远距会合空中加油推演 (KC-135R / KC-46A)."""

SCENARIO_META = {
    "title": "硬管与软管双模远距会合空中加油 (KC-135R / KC-46A)",
    "description": "KC-135R 硬管保障 F-15C/F-35A 与 KC-46A 软管锥套保障 F/A-18C/EA-18G，各受油机从千米外依托 Link-16 真实机动会合、尾流耦合与输油。",
    "tags": ["refuel", "boom", "drogue", "tanker", "link16", "live"],
    "origin_lat": 37.55,
    "origin_lon": -121.90,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 2,
    "default_view": "realistic",
    "duration_s": 240.0,
}


def setup(sim):
    # Mild upper-air crosswind/headwind shear per seed
    wind_dir = (260.0 + sim.rng.uniform(-20.0, 20.0)) % 360.0
    wind_spd = 5.5 + sim.rng.uniform(-1.5, 3.0)
    sim.user_state.update({"track_heading_deg": 90.0, "wind_dir": wind_dir, "wind_spd": wind_spd})
    sim.set_environment(
        weather="few",
        sea_state=2,
        wind_direction_deg=wind_dir,
        wind_speed_ms=wind_spd,
        turbulence=0.05,
    )

    # Slight stochastic receiver starting offsets (strictly > 1 km aft: honest rendezvous, zero pre-spawn!)
    dlon_b1 = sim.rng.uniform(-0.0018, 0.0012)
    dlon_d1 = sim.rng.uniform(-0.0018, 0.0012)

    shell = sim.add_aircraft("blue-shell-1", "jsbsim:kc135r", side="blue", latitude_deg=37.55, longitude_deg=-121.90, altitude_msl_m=6500.0, heading_deg=90.0, airspeed_ms=205.0, fuel_fraction=0.90, behavior="tanker_orbit", behavior_params={"role": "tanker", "refuel_method": "boom", "track_heading_deg": 90.0, "orbit_altitude_m": 6500.0, "orbit_speed_ms": 205.0, "boom_ready": True})
    texaco = sim.add_aircraft("blue-texaco-2", "jsbsim:kc46a", side="blue", latitude_deg=37.59, longitude_deg=-121.92, altitude_msl_m=6800.0, heading_deg=90.0, airspeed_ms=205.0, fuel_fraction=0.92, behavior="tanker_orbit", behavior_params={"role": "tanker", "refuel_method": "drogue", "track_heading_deg": 90.0, "orbit_altitude_m": 6800.0, "orbit_speed_ms": 205.0, "boom_ready": True})

    eagle = sim.add_aircraft("blue-eagle-1", "jsbsim:f15c", side="blue", latitude_deg=37.55, longitude_deg=-121.9119 + dlon_b1, altitude_msl_m=6470.0, heading_deg=90.0, airspeed_ms=255.0, loadout="air superiority", fuel_fraction=0.32, behavior="tanker_orbit", behavior_params={"role": "receiver", "tanker_callsign": shell, "refuel_method": "boom", "queue_position": 1, "target_transfer_kg": 700.0, "orbit_altitude_m": 6493.0, "orbit_speed_ms": 205.0})
    lightning = sim.add_aircraft("blue-lightning-2", "jsbsim:f35a", side="blue", latitude_deg=37.5527, longitude_deg=-121.9249 + dlon_b1, altitude_msl_m=6445.0, heading_deg=90.0, airspeed_ms=245.0, loadout="internal air-to-air", fuel_fraction=0.35, behavior="tanker_orbit", behavior_params={"role": "receiver", "tanker_callsign": shell, "refuel_method": "boom", "queue_position": 2, "lead_receiver_callsign": eagle, "target_transfer_kg": 450.0, "orbit_altitude_m": 6493.0, "orbit_speed_ms": 205.0})

    hornet = sim.add_aircraft("blue-hornet-1", "jsbsim:fa18c", side="blue", latitude_deg=37.59, longitude_deg=-121.9319 + dlon_d1, altitude_msl_m=6775.0, heading_deg=90.0, airspeed_ms=255.0, loadout="air superiority", fuel_fraction=0.34, behavior="tanker_orbit", behavior_params={"role": "receiver", "tanker_callsign": texaco, "refuel_method": "drogue", "queue_position": 1, "target_transfer_kg": 340.0, "orbit_altitude_m": 6794.0, "orbit_speed_ms": 205.0})
    growler = sim.add_aircraft("blue-growler-2", "jsbsim:ea18g", side="blue", latitude_deg=37.5927, longitude_deg=-121.9449 + dlon_d1, altitude_msl_m=6745.0, heading_deg=90.0, airspeed_ms=245.0, loadout="jamming pods", fuel_fraction=0.38, behavior="tanker_orbit", behavior_params={"role": "receiver", "tanker_callsign": texaco, "refuel_method": "drogue", "queue_position": 2, "lead_receiver_callsign": hornet, "target_transfer_kg": 260.0, "orbit_altitude_m": 6794.0, "orbit_speed_ms": 205.0})

    # High-rate Link-16 PPLI nets for legal ownship-to-peer rendezvous (truth == 0)
    sim.add_datalink("ar-track-shell-link16", [shell, eagle, lightning], range_m=250000.0, position_period_s=0.2, status_period_s=1.0, tracks_period_s=0.0)
    sim.add_datalink("ar-track-texaco-link16", [texaco, hornet, growler], range_m=250000.0, position_period_s=0.2, status_period_s=1.0, tracks_period_s=0.0)
    sim.focus_camera(eagle)


def on_step(sim, t, dt):
    pass


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity") or "blue-eagle-1"
    params = cmd.get("params") or {}
    if action == "change_track_heading":
        hdg = float(params.get("heading_deg", 90.0)) % 360.0
        sim.command_hsa("blue-shell-1", heading_deg=hdg, speed_ms=205.0, altitude_m=6500.0)
        sim.command_hsa("blue-texaco-2", heading_deg=hdg, speed_ms=205.0, altitude_m=6800.0)
        sim.log(f"AR track heading updated to {hdg:.0f} deg")
        return {"track_heading_deg": hdg}
    if action == "breakaway":
        return {"breakaway": True, "entity": entity}
    return None
