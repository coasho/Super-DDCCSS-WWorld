"""跑道侧风着陆擦烟与极端近距防撞/碰撞物理验证 (KSFO 28R)."""

import math

SCENARIO_META = {
    "title": "跑道侧风着陆擦烟与极端近距防撞/碰撞物理验证 (KSFO 28R)",
    "description": "旧金山国际机场 28R 跑道五边短进近侧风拉平接地重刹轮胎烟/雨幕水雾、28L 平行跑道蓄力加力起飞，以及空域极端近距交会/翼尖擦碰物理推演（支持实时切换干/湿跑道与阵风）。",
    "tags": ["runway", "ksfo", "crosswind", "tire-smoke", "collision", "physics", "live"],
    "origin_lat": 37.613538,
    "origin_lon": -122.357160,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 2,
    "default_view": "realistic",
    "duration_s": 120.0,
}

_KSFO_28R_LAT = 37.613538
_KSFO_28R_LON = -122.357160
_KSFO_28R_HDG = 297.90
_DLAT_PER_M = 1.0 / 111320.0
_DLON_PER_M = 1.0 / (111320.0 * math.cos(math.radians(_KSFO_28R_LAT)))


def _offset_rwy(along_m, right_m):
    hdg = math.radians(_KSFO_28R_HDG)
    dn = along_m * math.cos(hdg) - right_m * math.sin(hdg)
    de = along_m * math.sin(hdg) + right_m * math.cos(hdg)
    return _KSFO_28R_LAT + dn * _DLAT_PER_M, _KSFO_28R_LON + de * _DLON_PER_M


def setup(sim):
    # Crosswind from port/starboard across KSFO 28R (varied by seed)
    xwind_spd = 9.0 + sim.rng.uniform(-2.0, 5.0)
    xwind_dir = (_KSFO_28R_HDG + sim.rng.choice([-75.0, 75.0]) + sim.rng.uniform(-15.0, 15.0)) % 360.0
    wet_runway = bool(sim.rng.random() < 0.25)
    sim.user_state.update({"xwind_spd": xwind_spd, "xwind_dir": xwind_dir, "wet": wet_runway, "next_gust_t": 4.0})
    sim.set_environment(
        weather="rain" if wet_runway else "few",
        wind_direction_deg=xwind_dir,
        wind_speed_ms=xwind_spd,
        wind_gust_ms=2.8,
        turbulence=0.11,
        precipitation=0.75 if wet_runway else 0.0,
    )

    # 1. KSFO 28R airborne short final approach (~1,200 m aft, 73 m AGL on 3.2 deg glideslope)
    #    -> visible final approach, crosswind flare, touchdown tire smoke / wet spray, heavy braking stop!
    lat1, lon1 = _offset_rwy(-1200.0, 0.0)
    ac_land = sim.add_aircraft(
        "blue-touchdown-1",
        "jsbsim:f16c",
        side="blue",
        latitude_deg=lat1,
        longitude_deg=lon1,
        altitude_msl_m=73.0,
        heading_deg=_KSFO_28R_HDG,
        pitch_deg=5.0,
        airspeed_ms=72.0,
        on_ground=False,
        fuel_fraction=0.35,
        behavior="runway_landing",
        behavior_params={
            "runway_heading_deg": _KSFO_28R_HDG,
            "threshold_lat_deg": _KSFO_28R_LAT,
            "threshold_lon_deg": _KSFO_28R_LON,
            "glideslope_deg": 3.2,
            "aimpoint_along_m": 160.0,
            "approach_speed_ms": 76.0,
            "brake_level": 0.92,
        },
    )

    # 2. Parallel KSFO 28L crosswind takeoff: hold brakes spooling up for 7.0 s, then full AB roll & rotation
    lat2, lon2 = _offset_rwy(0.0, -230.0)
    ac_to = sim.add_aircraft(
        "blue-takeoff-2",
        "jsbsim:fa18c",
        side="blue",
        latitude_deg=lat2,
        longitude_deg=lon2,
        altitude_msl_m=5.5,
        heading_deg=_KSFO_28R_HDG,
        airspeed_ms=0.0,
        on_ground=True,
        fuel_fraction=0.55,
        behavior="runway_takeoff",
        behavior_params={
            "runway_heading_deg": _KSFO_28R_HDG,
            "takeoff_delay_s": 7.0,
            "v_rotate_ms": 74.0,
            "climb_altitude_m": 600.0,
        },
    )

    # 3. Overhead extreme close-pass / glancing wingtip physics test pair (~4.8 km apart -> CPA at t ~ 15.5 s over 28R)
    lateral_sep_m = 8.2 if (sim.seed % 2 == 1) else 18.0
    lat_a, lon_a = _offset_rwy(-2200.0, 0.0)
    lat_b, lon_b = _offset_rwy(2600.0, lateral_sep_m)
    ac_p1 = sim.add_aircraft("red-cross-1", "jsbsim:f16c", side="red", latitude_deg=lat_a, longitude_deg=lon_a, altitude_msl_m=1200.0, heading_deg=_KSFO_28R_HDG, airspeed_ms=155.0, fuel_fraction=0.50, behavior="midair_pass", behavior_params={"heading_deg": _KSFO_28R_HDG, "altitude_m": 1200.0, "speed_ms": 155.0})
    ac_p2 = sim.add_aircraft("red-cross-2", "jsbsim:f16c", side="red", latitude_deg=lat_b, longitude_deg=lon_b, altitude_msl_m=1200.0, heading_deg=(_KSFO_28R_HDG + 180.0) % 360.0, airspeed_ms=155.0, fuel_fraction=0.50, behavior="midair_pass", behavior_params={"heading_deg": (_KSFO_28R_HDG + 180.0) % 360.0, "altitude_m": 1200.0, "speed_ms": 155.0})

    sim.add_datalink("ksfo-ops-net", [ac_land, ac_to, ac_p1, ac_p2], range_m=100000.0)
    sim.focus_camera(ac_land)
    sim.log(f"KSFO 28R surface={'wet' if wet_runway else 'dry'}, xwind={xwind_spd:.1f} m/s, overhead_sep={lateral_sep_m:.1f} m")


def on_step(sim, t, dt):
    if t >= sim.user_state.get("next_gust_t", 4.0):
        sim.user_state["next_gust_t"] = t + sim.rng.uniform(3.5, 6.5)
        spd = max(4.0, sim.user_state["xwind_spd"] + sim.rng.uniform(-2.0, 3.0))
        hdg = (sim.user_state["xwind_dir"] + sim.rng.uniform(-10.0, 10.0)) % 360.0
        sim.set_wind(hdg, spd, gust_ms=sim.rng.uniform(1.2, 3.6), turbulence=0.12)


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
