"""USN Carrier Air Wing EMALS/steam launches, Case-I optical approaches, and EW escort."""


def deploy_usn_airwing(sim, carriers, params):
    """Deploy F/A-18C launches/recoveries across CVN-78 and CVN-68 plus EA-18G overhead CAP."""
    cvn78 = carriers["cvn78"]
    cvn68 = carriers["cvn68"]

    ac1 = sim.add_aircraft(
        "blue-ford-1",
        "jsbsim:fa18c",
        side="blue",
        carrier=cvn78,
        deck_phase="catapult",
        catapult_index=0,
        fire_delay_s=1.4 + sim.rng.uniform(0.0, 0.5),
        target_end_airspeed_ms=76.0,
        fuel_fraction=0.65,
    )
    ac2 = sim.add_aircraft(
        "blue-nimitz-2",
        "jsbsim:fa18c",
        side="blue",
        carrier=cvn68,
        deck_phase="catapult",
        catapult_index=0,
        fire_delay_s=2.1 + sim.rng.uniform(0.0, 0.7),
        target_end_airspeed_ms=76.0,
        fuel_fraction=0.65,
    )
    ac3 = sim.add_aircraft(
        "blue-ford-3",
        "jsbsim:fa18c",
        side="blue",
        carrier=cvn78,
        deck_phase="approach",
        range_aft_m=1350.0 + sim.rng.uniform(-60.0, 90.0),
        airspeed_ms=69.0,
        glideslope_deg=3.5,
        hook_down=True,
        fuel_fraction=0.35,
    )
    ac4 = sim.add_aircraft(
        "blue-nimitz-4",
        "jsbsim:fa18c",
        side="blue",
        carrier=cvn68,
        deck_phase="approach",
        range_aft_m=1550.0 + sim.rng.uniform(-60.0, 100.0),
        airspeed_ms=69.0,
        glideslope_deg=3.5,
        hook_down=True,
        fuel_fraction=0.35,
    )
    ac5 = sim.add_aircraft(
        "blue-growler-5",
        "jsbsim:ea18g",
        side="blue",
        latitude_deg=37.3300,
        longitude_deg=-123.1900,
        altitude_msl_m=1500.0,
        heading_deg=300.0,
        airspeed_ms=175.0,
        loadout="self-protection",
        fuel_fraction=0.72,
        behavior="carrier_case1",
        behavior_params={
            "carrier_id": cvn78,
            "phase": "cap_overhead",
            "orbit_radius_m": 6000.0,
            "pattern_altitude_m": 1500.0,
            "target_speed_ms": 175.0,
        },
    )

    dl = params.get("datalink", {})
    sim.add_datalink(
        dl.get("name", "usn-dual-csg-link16"),
        [ac1, ac2, ac3, ac4, ac5],
        range_m=float(dl.get("range_m", 280000.0)),
    )
    sim.focus_camera(ac1)
    return [ac1, ac2, ac3, ac4, ac5]
