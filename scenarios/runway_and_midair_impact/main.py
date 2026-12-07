"""跑道侧风拉平对正着陆擦烟与近距防撞物理推演 (KSFO 28R/28L)."""

import math

from agents.runway_ops import RunwayLandingPilot, RunwayTakeoffPilot
from weather import apply_ksfo_weather, step_ksfo_gusts

SCENARIO_META = {
    "title": "跑道侧风着陆擦烟与极端近距防撞/碰撞物理验证 (KSFO 28R)",
    "description": "旧金山国际机场 28R 跑道五边短进近侧风拉平偏流修正（De-crab）正航向接地重刹轮胎烟/雨幕水雾、28L 平行跑道蓄力加力起飞，以及空域极端近距交会物理推演。",
    "tags": ["runway", "ksfo", "crosswind", "tire-smoke", "collision", "physics", "live"],
    "origin_lat": 37.613538,
    "origin_lon": -122.357160,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 2,
    "default_view": "realistic",
    "duration_s": 120.0,
}

_KSFO_28R_LAT = 37.6135380
_KSFO_28R_LON = -122.3571600
_KSFO_28R_HDG = 297.9025
_KSFO_28L_LAT = 37.6117200
_KSFO_28L_LON = -122.3583670
_KSFO_28L_HDG = 297.9021
_EARTH_R = 6371008.8


def _offset_from(lat_deg, lon_deg, hdg_deg, along_m, right_m):
    hdg = math.radians(hdg_deg)
    dn = along_m * math.cos(hdg) - right_m * math.sin(hdg)
    de = along_m * math.sin(hdg) + right_m * math.cos(hdg)
    dlat = math.degrees(dn / _EARTH_R)
    dlon = math.degrees(de / (_EARTH_R * math.cos(math.radians(lat_deg))))
    return lat_deg + dlat, lon_deg + dlon


def _offset_rwy(along_m, right_m):
    return _offset_from(_KSFO_28R_LAT, _KSFO_28R_LON, _KSFO_28R_HDG, along_m, right_m)


def setup(sim):
    sim.control_substeps = 1  # Full 60 Hz closed-loop flare de-crab & rollout precision
    wx = apply_ksfo_weather(sim, _KSFO_28R_HDG)

    # 1. KSFO 28R short final (~1,020 m aft of threshold, 78.5 m MSL on 3.0 deg glideslope to aiming point
    #    past the 91.4 m displaced threshold) -> authentic F-16C 165 kt approach, smooth flare & de-crab!
    lat1, lon1 = _offset_rwy(-1020.0, 0.0)
    ac_land = sim.add_aircraft(
        "blue-touchdown-1",
        "jsbsim:f16c",
        side="blue",
        latitude_deg=lat1,
        longitude_deg=lon1,
        altitude_msl_m=78.5,
        heading_deg=_KSFO_28R_HDG,
        pitch_deg=4.0,
        airspeed_ms=85.0,
        on_ground=False,
        fuel_fraction=0.35,
        behavior="none",
    )
    landing_pilot = RunwayLandingPilot(
        callsign=ac_land,
        runway_heading_deg=_KSFO_28R_HDG,
        threshold_lat_deg=_KSFO_28R_LAT,
        threshold_lon_deg=_KSFO_28R_LON,
        glideslope_deg=3.0,
        aimpoint_along_m=330.0,
        approach_speed_ms=85.0,
        brake_level=0.84,
    )

    # 2. Parallel KSFO 28L crosswind takeoff: lined up past 28L displaced threshold, hold brakes 7.0 s -> AB takeoff
    lat2, lon2 = _offset_from(_KSFO_28L_LAT, _KSFO_28L_LON, _KSFO_28L_HDG, 110.0, 0.0)
    ac_to = sim.add_aircraft(
        "blue-takeoff-2",
        "jsbsim:fa18c",
        side="blue",
        latitude_deg=lat2,
        longitude_deg=lon2,
        altitude_msl_m=5.5,
        heading_deg=_KSFO_28L_HDG,
        airspeed_ms=0.0,
        on_ground=True,
        fuel_fraction=0.55,
        behavior="none",
    )
    takeoff_pilot = RunwayTakeoffPilot(
        callsign=ac_to,
        runway_heading_deg=_KSFO_28L_HDG,
        origin_lat_deg=lat2,
        origin_lon_deg=lon2,
        takeoff_delay_s=7.0,
        v_rotate_ms=74.0,
        climb_altitude_m=600.0,
    )

    # 3. Overhead extreme close-pass / glancing wingtip physics test pair (generic HSA)
    lateral_sep_m = 8.2 if (sim.seed % 2 == 1) else 18.0
    lat_a, lon_a = _offset_rwy(-2200.0, 0.0)
    lat_b, lon_b = _offset_rwy(2600.0, lateral_sep_m)
    ac_p1 = sim.add_aircraft(
        "red-cross-1",
        "jsbsim:f16c",
        side="red",
        latitude_deg=lat_a,
        longitude_deg=lon_a,
        altitude_msl_m=1200.0,
        heading_deg=_KSFO_28R_HDG,
        airspeed_ms=155.0,
        fuel_fraction=0.50,
        behavior="hsa",
        behavior_params={"heading_deg": _KSFO_28R_HDG, "altitude_m": 1200.0, "speed_ms": 155.0},
    )
    ac_p2 = sim.add_aircraft(
        "red-cross-2",
        "jsbsim:f16c",
        side="red",
        latitude_deg=lat_b,
        longitude_deg=lon_b,
        altitude_msl_m=1200.0,
        heading_deg=(_KSFO_28R_HDG + 180.0) % 360.0,
        airspeed_ms=155.0,
        fuel_fraction=0.50,
        behavior="hsa",
        behavior_params={"heading_deg": (_KSFO_28R_HDG + 180.0) % 360.0, "altitude_m": 1200.0, "speed_ms": 155.0},
    )

    sim.user_state["landing_pilot"] = landing_pilot
    sim.user_state["takeoff_pilot"] = takeoff_pilot
    sim.add_datalink("ksfo-ops-net", [ac_land, ac_to, ac_p1, ac_p2], range_m=100000.0)
    sim.focus_camera(ac_land)
    sim.log(
        f"KSFO 28R surface={'wet' if wx['wet'] else 'dry'}, xwind={wx['xwind_spd']:.1f} m/s, "
        f"overhead_sep={lateral_sep_m:.1f} m"
    )


def on_start(sim):
    sim.user_state["landing_pilot"].start(sim)
    sim.user_state["takeoff_pilot"].start(sim)


def on_step(sim, t, dt):
    step_ksfo_gusts(sim, t)
    sim.user_state["landing_pilot"].step(sim, t, dt)
    sim.user_state["takeoff_pilot"].step(sim, t, dt)


def on_command(sim, cmd):
    action = cmd.get("command", "")
    if action == "set_wet_runway":
        sim.user_state["wet"] = True
        sim.set_environment(weather="rain", precipitation=0.8)
        sim.log("KSFO 28R switched to wet runway (water spray active)")
        return {"runway_surface": "wet"}
    if action == "set_dry_runway":
        sim.user_state["wet"] = False
        sim.set_environment(weather="few", precipitation=0.0)
        sim.log("KSFO 28R switched to dry runway (rubber tire smoke active)")
        return {"runway_surface": "dry"}
    if action == "evade":
        if "red-cross-1" in sim.agents:
            sim.command_hsa("red-cross-1", heading_deg=(_KSFO_28R_HDG + 25.0) % 360.0, speed_ms=170.0, altitude_m=1320.0)
        sim.log("emergency collision-avoidance break ordered for red-cross-1")
        return {"evade": True}
    return None
