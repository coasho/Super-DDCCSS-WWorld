"""PLAN carrier airwing launch, Case-I recovery, overhead CAP, and datalink setup."""


def deploy_plan_airwing(sim, carriers, params):
    """Deploy STOBAR launches, EMALS catapult sortie, Case-I approach, and CAP escort."""
    cv16 = carriers["cv16"]
    cv17 = carriers["cv17"]
    cv18 = carriers["cv18"]

    # Staggered authentic deck launch cadence so viewer observes full AB spool-up -> bow launch -> climbout:
    # CV-18 EMALS (focused shooter) at 6.5 s, CV-16 STOBAR Su-27S at 10.5 s, CV-17 STOBAR F/A-18C at 14.5 s
    d3 = 6.5 + sim.rng.uniform(0.0, 0.3)
    d1 = 10.5 + sim.rng.uniform(0.0, 0.4)
    d2 = 14.5 + sim.rng.uniform(0.0, 0.4)

    ac1 = sim.add_aircraft(
        "red-shark-1",
        "jsbsim:su27s",
        side="red",
        carrier=cv16,
        deck_phase="stobar",
        stobar_spot=0,
        fire_delay_s=d1,
        fuel_fraction=0.35,
    )
    ac2 = sim.add_aircraft(
        "red-shark-2",
        "jsbsim:fa18c",
        side="red",
        carrier=cv17,
        deck_phase="stobar",
        stobar_spot=2,
        fire_delay_s=d2,
        fuel_fraction=0.60,
    )
    ac3 = sim.add_aircraft(
        "red-shark-3",
        "jsbsim:fa18c",
        side="red",
        carrier=cv18,
        deck_phase="catapult",
        catapult_index=0,
        fire_delay_s=d3,
        target_end_airspeed_ms=76.0,
        fuel_fraction=0.65,
    )
    ac4 = sim.add_aircraft(
        "red-shark-4",
        "jsbsim:fa18c",
        side="red",
        carrier=cv16,
        deck_phase="approach",
        range_aft_m=1560.0 + sim.rng.uniform(-30.0, 60.0),
        airspeed_ms=73.5,
        glideslope_deg=3.5,
        hook_down=True,
        fuel_fraction=0.35,
    )
    ac5 = sim.add_aircraft(
        "red-shark-5",
        "jsbsim:ea18g",
        side="red",
        latitude_deg=22.0200,
        longitude_deg=115.0350,
        altitude_msl_m=1500.0,
        heading_deg=0.0,
        airspeed_ms=175.0,
        loadout="self-protection",
        fuel_fraction=0.72,
        behavior="carrier_case1",
        behavior_params={
            "carrier_id": cv16,
            "phase": "cap_overhead",
            "orbit_radius_m": 6000.0,
            "pattern_altitude_m": 1500.0,
            "target_speed_ms": 175.0,
        },
    )

    dl = params.get("datalink", {})
    sim.add_datalink(
        dl.get("name", "plan-csg-datalink"),
        [ac1, ac2, ac3, ac4, ac5],
        range_m=float(dl.get("range_m", 260000.0)),
    )
    sim.focus_camera(ac3)
    return [ac1, ac2, ac3, ac4, ac5]
