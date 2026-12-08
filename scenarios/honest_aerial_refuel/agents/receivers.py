"""Receiver formations (F-15C / F-35A boom; F/A-18C / EA-18G drogue) and Link-16 PPLI nets.

Receivers spawn in authentic operational staging:
  - Lead receivers (#1: F-15C boom, F/A-18C drogue) ~210-220 m astern, slightly below the
    wake centerline, trimmed with gentle closure so stabilization -> pre-contact -> real
    6-DOF contact unfolds within ~12-25 s.
  - Wingman receivers (#2: F-35A boom, EA-18G drogue) in authentic left-wing observation
    echelon waiting for tanker RF clearance while #1 refuels, then smoothly sliding astern.
"""

from agents.refuel_controller import (
    DualTrackRefuelCoordinator,
    ReceiverRefuelController,
    TankerRadioDirector,
    offset_geodetic_deg,
)


def deploy_receivers(sim, tankers, params):
    """Spawn honest 6-DOF receivers paired strictly by factual refueling hardware."""
    hdg = float(params.get("track_heading_deg", 90.0))
    boom = params["boom_track"]
    drogue = params["drogue_track"]
    shell = tankers["shell"]
    texaco = tankers["texaco"]
    sh = tankers["shell_meta"]
    tx = tankers["texaco_meta"]

    # Seed-varied initial operational astern join spacing + realistic cross-track/vertical offsets
    # so every seed presents a genuinely distinct turbulence & approach geometry (never identical rails!).
    eagle_astern_m = float(boom.get("lead_spawn_astern_m", 68.0)) + sim.rng.uniform(-6.0, 8.0)
    eagle_lat_off_m = sim.rng.uniform(-4.5, 4.5)
    eagle_alt_off_m = sim.rng.uniform(-2.0, 1.5)
    hornet_astern_m = float(drogue.get("lead_spawn_astern_m", 72.0)) + sim.rng.uniform(-6.0, 8.0)
    hornet_lat_off_m = sim.rng.uniform(-4.5, 4.5)
    hornet_alt_off_m = sim.rng.uniform(-2.0, 1.5)

    # --- Track 1: KC-135R Flying Boom (blue-eagle-1 lead astern, blue-lightning-2 left-wing echelon) ---
    e1_lat, e1_lon = offset_geodetic_deg(
        sh["latitude_deg"], sh["longitude_deg"], sh["altitude_m"], hdg, -eagle_astern_m, eagle_lat_off_m
    )
    eagle = sim.add_aircraft(
        "blue-eagle-1",
        "jsbsim:f15c",
        side="blue",
        latitude_deg=e1_lat,
        longitude_deg=e1_lon,
        altitude_msl_m=sh["altitude_m"] - 7.0 + eagle_alt_off_m,
        heading_deg=hdg,
        airspeed_ms=sh["speed_ms"] + 7.5,
        loadout="air superiority",
        fuel_fraction=0.32,
        behavior="none",
    )

    l2_lat, l2_lon = offset_geodetic_deg(
        sh["latitude_deg"], sh["longitude_deg"], sh["altitude_m"], hdg, -54.0, -56.0
    )
    lightning = sim.add_aircraft(
        "blue-lightning-2",
        "jsbsim:f35a",
        side="blue",
        latitude_deg=l2_lat,
        longitude_deg=l2_lon,
        altitude_msl_m=sh["altitude_m"] - 9.0,
        heading_deg=hdg,
        airspeed_ms=sh["speed_ms"],
        loadout="internal air-to-air",
        fuel_fraction=0.35,
        behavior="none",
    )

    # --- Track 2: KC-46A Hose & Drogue (blue-hornet-1 lead astern, blue-growler-2 left-wing echelon) ---
    h1_lat, h1_lon = offset_geodetic_deg(
        tx["latitude_deg"], tx["longitude_deg"], tx["altitude_m"], hdg, -hornet_astern_m, hornet_lat_off_m
    )
    hornet = sim.add_aircraft(
        "blue-hornet-1",
        "jsbsim:fa18c",
        side="blue",
        latitude_deg=h1_lat,
        longitude_deg=h1_lon,
        altitude_msl_m=tx["altitude_m"] - 6.5 + hornet_alt_off_m,
        heading_deg=hdg,
        airspeed_ms=tx["speed_ms"] + 7.5,
        loadout="air superiority",
        fuel_fraction=0.34,
        behavior="none",
    )

    g2_lat, g2_lon = offset_geodetic_deg(
        tx["latitude_deg"], tx["longitude_deg"], tx["altitude_m"], hdg, -56.0, -58.0
    )
    growler = sim.add_aircraft(
        "blue-growler-2",
        "jsbsim:ea18g",
        side="blue",
        latitude_deg=g2_lat,
        longitude_deg=g2_lon,
        altitude_msl_m=tx["altitude_m"] - 9.0,
        heading_deg=hdg,
        airspeed_ms=tx["speed_ms"],
        loadout="jamming pods",
        fuel_fraction=0.38,
        behavior="none",
    )

    # Realistic Link-16 PPLI cadence (~3 Hz, coarse rendezvous & echelon only — ZERO basket coordinates!).
    # Close-in pre-contact, closure & coupling run strictly on native cockpit optical cues (`refuel_visual_cue()`).
    sim.add_datalink(
        "ar-track-shell-link16",
        [shell, eagle, lightning],
        range_m=250000.0,
        position_period_s=0.35,
        status_period_s=1.0,
        tracks_period_s=0.0,
    )
    sim.add_datalink(
        "ar-track-texaco-link16",
        [texaco, hornet, growler],
        range_m=250000.0,
        position_period_s=0.35,
        status_period_s=1.0,
        tracks_period_s=0.0,
    )

    # Wire strictly Agent-legal closed-loop 6-DOF refuel coordinator for on_step(sim, t, dt)
    coordinator = DualTrackRefuelCoordinator(
        tankers=[
            TankerRadioDirector(
                shell, sh["aircraft_type"], "boom", [eagle, lightning],
                track_heading_deg=hdg, anchor_alt_m=sh["altitude_m"], anchor_speed_ms=sh["speed_ms"],
            ),
            TankerRadioDirector(
                texaco, tx["aircraft_type"], "drogue", [hornet, growler],
                track_heading_deg=hdg, anchor_alt_m=tx["altitude_m"], anchor_speed_ms=tx["speed_ms"],
            ),
        ],
        receivers=[
            ReceiverRefuelController(
                callsign=eagle,
                aircraft_type="jsbsim:f15c",
                tanker_callsign=shell,
                tanker_type=sh["aircraft_type"],
                method="boom",
                queue_position=1,
                target_transfer_kg=float(boom.get("eagle_transfer_kg", 600.0)),
                track_heading_deg=hdg,
                nominal_speed_ms=sh["speed_ms"],
            ),
            ReceiverRefuelController(
                callsign=lightning,
                aircraft_type="jsbsim:f35a",
                tanker_callsign=shell,
                tanker_type=sh["aircraft_type"],
                method="boom",
                queue_position=2,
                target_transfer_kg=float(boom.get("lightning_transfer_kg", 450.0)),
                track_heading_deg=hdg,
                nominal_speed_ms=sh["speed_ms"],
            ),
            ReceiverRefuelController(
                callsign=hornet,
                aircraft_type="jsbsim:fa18c",
                tanker_callsign=texaco,
                tanker_type=tx["aircraft_type"],
                method="drogue",
                queue_position=1,
                target_transfer_kg=float(drogue.get("hornet_transfer_kg", 320.0)),
                track_heading_deg=hdg,
                nominal_speed_ms=tx["speed_ms"],
            ),
            ReceiverRefuelController(
                callsign=growler,
                aircraft_type="jsbsim:ea18g",
                tanker_callsign=texaco,
                tanker_type=tx["aircraft_type"],
                method="drogue",
                queue_position=2,
                target_transfer_kg=float(drogue.get("growler_transfer_kg", 260.0)),
                track_heading_deg=hdg,
                nominal_speed_ms=tx["speed_ms"],
            ),
        ],
    )
    sim.user_state["refuel_coordinator"] = coordinator
    sim.focus_camera(eagle)
    return [eagle, lightning, hornet, growler]
