"""Receiver formations (F-15C / F-35A boom; F/A-18C / EA-18G drogue) and Link-16 PPLI nets."""


def deploy_receivers(sim, tankers, params):
    """Spawn honest >1 km aft receivers paired strictly by factual refueling hardware."""
    hdg = float(params.get("track_heading_deg", 90.0))
    boom = params["boom_track"]
    drogue = params["drogue_track"]
    shell = tankers["shell"]
    texaco = tankers["texaco"]

    dlon_b1 = sim.rng.uniform(-0.0018, 0.0012)
    dlon_d1 = sim.rng.uniform(-0.0018, 0.0012)

    eagle = sim.add_aircraft(
        "blue-eagle-1",
        "jsbsim:f15c",
        side="blue",
        latitude_deg=37.55,
        longitude_deg=-121.9119 + dlon_b1,
        altitude_msl_m=6470.0,
        heading_deg=hdg,
        airspeed_ms=255.0,
        loadout="air superiority",
        fuel_fraction=0.32,
        behavior="tanker_orbit",
        behavior_params={
            "role": "receiver",
            "tanker_callsign": shell,
            "refuel_method": "boom",
            "queue_position": 1,
            "target_transfer_kg": float(boom.get("eagle_transfer_kg", 700.0)),
            "orbit_altitude_m": 6493.0,
            "orbit_speed_ms": float(boom["speed_ms"]),
        },
    )
    lightning = sim.add_aircraft(
        "blue-lightning-2",
        "jsbsim:f35a",
        side="blue",
        latitude_deg=37.5527,
        longitude_deg=-121.9249 + dlon_b1,
        altitude_msl_m=6445.0,
        heading_deg=hdg,
        airspeed_ms=245.0,
        loadout="internal air-to-air",
        fuel_fraction=0.35,
        behavior="tanker_orbit",
        behavior_params={
            "role": "receiver",
            "tanker_callsign": shell,
            "refuel_method": "boom",
            "queue_position": 2,
            "lead_receiver_callsign": eagle,
            "target_transfer_kg": float(boom.get("lightning_transfer_kg", 450.0)),
            "orbit_altitude_m": 6493.0,
            "orbit_speed_ms": float(boom["speed_ms"]),
        },
    )

    hornet = sim.add_aircraft(
        "blue-hornet-1",
        "jsbsim:fa18c",
        side="blue",
        latitude_deg=37.59,
        longitude_deg=-121.9319 + dlon_d1,
        altitude_msl_m=6775.0,
        heading_deg=hdg,
        airspeed_ms=255.0,
        loadout="air superiority",
        fuel_fraction=0.34,
        behavior="tanker_orbit",
        behavior_params={
            "role": "receiver",
            "tanker_callsign": texaco,
            "refuel_method": "drogue",
            "queue_position": 1,
            "target_transfer_kg": float(drogue.get("hornet_transfer_kg", 340.0)),
            "orbit_altitude_m": 6794.0,
            "orbit_speed_ms": float(drogue["speed_ms"]),
        },
    )
    growler = sim.add_aircraft(
        "blue-growler-2",
        "jsbsim:ea18g",
        side="blue",
        latitude_deg=37.5927,
        longitude_deg=-121.9449 + dlon_d1,
        altitude_msl_m=6745.0,
        heading_deg=hdg,
        airspeed_ms=245.0,
        loadout="jamming pods",
        fuel_fraction=0.38,
        behavior="tanker_orbit",
        behavior_params={
            "role": "receiver",
            "tanker_callsign": texaco,
            "refuel_method": "drogue",
            "queue_position": 2,
            "lead_receiver_callsign": hornet,
            "target_transfer_kg": float(drogue.get("growler_transfer_kg", 260.0)),
            "orbit_altitude_m": 6794.0,
            "orbit_speed_ms": float(drogue["speed_ms"]),
        },
    )

    # High-rate Link-16 PPLI nets for legal ownship-to-peer rendezvous (truth == 0)
    sim.add_datalink("ar-track-shell-link16", [shell, eagle, lightning], range_m=250000.0, position_period_s=0.2, status_period_s=1.0, tracks_period_s=0.0)
    sim.add_datalink("ar-track-texaco-link16", [texaco, hornet, growler], range_m=250000.0, position_period_s=0.2, status_period_s=1.0, tracks_period_s=0.0)
    sim.focus_camera(eagle)
    return [eagle, lightning, hornet, growler]
