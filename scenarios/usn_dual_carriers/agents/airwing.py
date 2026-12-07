"""USN Carrier Air Wing EMALS/steam launches, Case-I optical approaches, and EW escort."""

from agents.carrier_ops import UsnDualCarrierAirboss


def deploy_usn_airwing(sim, carriers, params):
    """Deploy F/A-18C launches/recoveries across CVN-78 and CVN-68 plus EA-18G overhead CAP."""
    cvn78 = carriers["cvn78"]
    cvn68 = carriers["cvn68"]

    # Staggered authentic deck launch cadence so viewer observes full AB spool-up -> JBD blast -> catapult launch:
    # CVN-78 EMALS (focused shooter) at 6.5 s, CVN-68 C-13 steam cat at 10.5 s
    d1 = 6.5 + sim.rng.uniform(0.0, 0.3)
    d2 = 10.5 + sim.rng.uniform(0.0, 0.4)

    ac1 = sim.add_aircraft(
        "blue-ford-1",
        "jsbsim:fa18c",
        side="blue",
        carrier=cvn78,
        deck_phase="catapult",
        catapult_index=0,
        fire_delay_s=d1,
        target_end_airspeed_ms=76.0,
        fuel_fraction=0.65,
        behavior="none",
    )
    ac2 = sim.add_aircraft(
        "blue-nimitz-2",
        "jsbsim:fa18c",
        side="blue",
        carrier=cvn68,
        deck_phase="catapult",
        catapult_index=0,
        fire_delay_s=d2,
        target_end_airspeed_ms=76.0,
        fuel_fraction=0.65,
        behavior="none",
    )
    ac3 = sim.add_aircraft(
        "blue-ford-3",
        "jsbsim:fa18c",
        side="blue",
        carrier=cvn78,
        deck_phase="approach",
        range_aft_m=1560.0 + sim.rng.uniform(-30.0, 60.0),
        airspeed_ms=73.5,
        glideslope_deg=3.5,
        hook_down=True,
        fuel_fraction=0.35,
        behavior="none",
    )
    ac4 = sim.add_aircraft(
        "blue-nimitz-4",
        "jsbsim:fa18c",
        side="blue",
        carrier=cvn68,
        deck_phase="approach",
        range_aft_m=1660.0 + sim.rng.uniform(-30.0, 60.0),
        airspeed_ms=73.5,
        glideslope_deg=3.5,
        hook_down=True,
        fuel_fraction=0.35,
        behavior="none",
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
        behavior="none",
    )

    sim.user_state["carrier_airboss"] = UsnDualCarrierAirboss(
        [
            {"callsign": ac1, "role": "catapult", "carrier": cvn78, "slot_index": 0, "fire_delay_s": d1, "complete_agl_m": 140.0},
            {"callsign": ac2, "role": "catapult", "carrier": cvn68, "slot_index": 0, "fire_delay_s": d2, "complete_agl_m": 140.0},
            {"callsign": ac3, "role": "approach", "carrier": cvn78, "hook_down": True, "approach_speed_ms": 73.5, "glideslope_deg": 3.5},
            {"callsign": ac4, "role": "approach", "carrier": cvn68, "hook_down": True, "approach_speed_ms": 73.5, "glideslope_deg": 3.5},
            {"callsign": ac5, "role": "cap_orbit", "carrier": cvn78, "orbit_radius_m": 6000.0, "orbit_altitude_m": 1500.0, "orbit_speed_ms": 175.0},
        ]
    )

    dl = params.get("datalink", {})
    sim.add_datalink(
        dl.get("name", "usn-dual-csg-link16"),
        [ac1, ac2, ac3, ac4, ac5],
        range_m=float(dl.get("range_m", 280000.0)),
    )
    sim.focus_camera(ac1)
    return [ac1, ac2, ac3, ac4, ac5]
