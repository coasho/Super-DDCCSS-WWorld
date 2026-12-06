"""Flying-boom (KC-135R) and probe-and-drogue (KC-46A) tanker orbit deployment."""


def deploy_tankers(sim, params):
    """Spawn KC-135R (boom) and KC-46A (drogue) tankers on parallel AR tracks."""
    hdg = float(params.get("track_heading_deg", 90.0))
    boom = params["boom_track"]
    drogue = params["drogue_track"]

    shell = sim.add_aircraft(
        boom["tanker_callsign"],
        boom["aircraft_type"],
        side="blue",
        latitude_deg=float(boom["latitude_deg"]),
        longitude_deg=float(boom["longitude_deg"]),
        altitude_msl_m=float(boom["altitude_m"]),
        heading_deg=hdg,
        pitch_deg=0.4,
        airspeed_ms=float(boom["speed_ms"]),
        fuel_fraction=0.90,
        behavior="tanker_orbit",
        behavior_params={
            "role": "tanker",
            "refuel_method": "boom",
            "track_heading_deg": hdg,
            "orbit_altitude_m": float(boom["altitude_m"]),
            "orbit_speed_ms": float(boom["speed_ms"]),
            "boom_ready": True,
        },
    )
    texaco = sim.add_aircraft(
        drogue["tanker_callsign"],
        drogue["aircraft_type"],
        side="blue",
        latitude_deg=float(drogue["latitude_deg"]),
        longitude_deg=float(drogue["longitude_deg"]),
        altitude_msl_m=float(drogue["altitude_m"]),
        heading_deg=hdg,
        airspeed_ms=float(drogue["speed_ms"]),
        fuel_fraction=0.92,
        behavior="tanker_orbit",
        behavior_params={
            "role": "tanker",
            "refuel_method": "drogue",
            "track_heading_deg": hdg,
            "orbit_altitude_m": float(drogue["altitude_m"]),
            "orbit_speed_ms": float(drogue["speed_ms"]),
            "boom_ready": True,
        },
    )
    return {
        "shell": shell,
        "texaco": texaco,
        "shell_meta": {
            "callsign": shell,
            "aircraft_type": str(boom["aircraft_type"]),
            "latitude_deg": float(boom["latitude_deg"]),
            "longitude_deg": float(boom["longitude_deg"]),
            "altitude_m": float(boom["altitude_m"]),
            "speed_ms": float(boom["speed_ms"]),
            "heading_deg": hdg,
        },
        "texaco_meta": {
            "callsign": texaco,
            "aircraft_type": str(drogue["aircraft_type"]),
            "latitude_deg": float(drogue["latitude_deg"]),
            "longitude_deg": float(drogue["longitude_deg"]),
            "altitude_m": float(drogue["altitude_m"]),
            "speed_ms": float(drogue["speed_ms"]),
            "heading_deg": hdg,
        },
    }
