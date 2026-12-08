"""超远程反预警机/加油机截击与护航推演 (Su-57 R-37M vs E-3G / E-7A / KC-46A + F-22A / F-15C)."""

import math
from tactics.hvaa_orbit import HvaaOrbitController
from tactics.interceptor import VlraamFighterController

SCENARIO_META = {
    "title": "超远程反预警机截击与护航 (R-37M vs E-3G / KC-46A + AIM-120D/C)",
    "description": "红方双机高空超音速截击编队挂载 R-37M 超远程空空导弹（125-185 km、13.5-15.5 km、M1.45-1.75）猎杀蓝方随机高价值目标（E-3G / E-7A / KC-46A），蓝方双机 F-22A / F-15C 前出护航拦截；全面验证 R-37M 超远程高抛包线与 AIM-120D/C 中远程护航拦截表现。",
    "tags": ["vlraam", "r37m", "awacs", "hvaa", "bvr", "randomized", "tacview", "live"],
    "origin_lat": 37.20,
    "origin_lon": -123.50,
    "local_solar_hour": 10.5,
    "weather": "few",
    "sea_state": 2,
    "default_view": "tacview",
    "duration_s": 240.0,
}


def setup(sim):
    rng = sim.rng
    sep_km = rng.uniform(125.0, 185.0)
    hvaa_kind = rng.choice(["e3g", "e7a", "kc46a"])
    escort_kind = rng.choice(["f22a", "f15c"])
    hvaa_alt = rng.uniform(9600.0, 11200.0)
    escort_alt = rng.uniform(11000.0, 13000.0)
    red_alt = rng.uniform(13500.0, 15200.0)
    red_spd = rng.uniform(430.0, 510.0)  # Mach 1.45 - 1.73 at 14 km
    escort_ahead_km = rng.uniform(42.0, 72.0)
    lat_jit = rng.uniform(-0.14, 0.14)
    weather = rng.choice(["clear", "few", "scattered"])
    solar_hr = rng.uniform(7.5, 17.5)

    sim.set_environment(
        weather=weather, sea_state=rng.randint(1, 3),
        wind_direction_deg=rng.uniform(0.0, 360.0), wind_speed_ms=rng.uniform(4.0, 18.0),
        local_solar_hour=solar_hr,
    )

    center_lat, center_lon = 37.20, -123.50
    deg_per_km_lon = 1000.0 / (6371000.0 * math.cos(math.radians(center_lat))) * (180.0 / math.pi)
    hvaa_lon = center_lon - 0.5 * sep_km * deg_per_km_lon
    red_lon = center_lon + 0.5 * sep_km * deg_per_km_lon
    escort_lon = hvaa_lon + escort_ahead_km * deg_per_km_lon

    hvaa_id = sim.add_aircraft(
        f"blue-hvaa-{hvaa_kind}", f"jsbsim:{hvaa_kind}", side="blue",
        latitude_deg=center_lat, longitude_deg=hvaa_lon, altitude_msl_m=hvaa_alt,
        heading_deg=0.0, airspeed_ms=215.0, fuel_fraction=0.78, behavior="none",
    )

    if escort_kind == "f22a":
        esc_stores = {4: "aim-120d", 5: "aim-120d", 6: "aim-120d", 7: "aim-120d", 8: "aim-120d", 9: "aim-120d", 3: "aim-9x", 10: "aim-9x"}
        esc_w1, esc_w2, esc_r = "aim-120d", "aim-9x", 72000.0
        esc_lo = "air superiority"
    else:
        esc_stores = {4: "aim-120c", 5: "aim-120c", 7: "aim-120c", 8: "aim-120c", 3: "aim-120c", 9: "aim-120c", 1: "aim-9m", 11: "aim-9m"}
        esc_w1, esc_w2, esc_r = "aim-120c", "aim-9m", 60000.0
        esc_lo = "air superiority"

    e1 = sim.add_aircraft(
        "blue-escort-1", f"jsbsim:{escort_kind}", side="blue",
        latitude_deg=center_lat + 0.10, longitude_deg=escort_lon, altitude_msl_m=escort_alt,
        heading_deg=90.0, airspeed_ms=rng.uniform(330.0, 380.0),
        loadout=esc_lo, stores=esc_stores, fuel_fraction=0.82, behavior="none",
    )
    e2 = sim.add_aircraft(
        "blue-escort-2", f"jsbsim:{escort_kind}", side="blue",
        latitude_deg=center_lat - 0.10, longitude_deg=escort_lon - 0.05, altitude_msl_m=escort_alt - 400.0,
        heading_deg=90.0, airspeed_ms=rng.uniform(330.0, 380.0),
        loadout=esc_lo, stores=esc_stores, fuel_fraction=0.82, behavior="none",
    )

    # Red VLRAAM interceptors: 2x Su-57 carrying 2x R-37M + 2x R-77M + 2x R-73
    r_stores = {5: "r-37m", 6: "r-37m", 7: "r-77m", 8: "r-77m", 4: "r-73", 9: "r-73"}
    r1 = sim.add_aircraft(
        "red-hunter-1", "jsbsim:su57", side="red",
        latitude_deg=center_lat + lat_jit + 0.08, longitude_deg=red_lon, altitude_msl_m=red_alt,
        heading_deg=270.0, airspeed_ms=red_spd,
        loadout="internal air-to-air", stores=r_stores, fuel_fraction=0.84, behavior="none",
    )
    r2 = sim.add_aircraft(
        "red-hunter-2", "jsbsim:su57", side="red",
        latitude_deg=center_lat + lat_jit - 0.08, longitude_deg=red_lon + 0.06, altitude_msl_m=red_alt - 350.0,
        heading_deg=270.0, airspeed_ms=red_spd - 10.0,
        loadout="internal air-to-air", stores=r_stores, fuel_fraction=0.84, behavior="none",
    )

    sim.add_datalink("blue-cap-net", [hvaa_id, e1, e2], range_m=450000.0, position_period_s=0.5, tracks_period_s=0.5)
    sim.add_datalink("red-hunter-net", [r1, r2], range_m=400000.0, position_period_s=0.5, tracks_period_s=0.5)

    b_crank = rng.choice([-45.0, 45.0])
    r_crank = rng.choice([-32.0, 32.0])
    ctrls = [
        HvaaOrbitController(callsign=hvaa_id, orbit_lat_deg=center_lat, orbit_lon_deg=hvaa_lon, orbit_altitude_m=hvaa_alt),
        VlraamFighterController(
            callsign=e1, side="blue", role="escort", patrol_heading_deg=90.0,
            patrol_altitude_m=escort_alt, patrol_speed_ms=355.0,
            weapon_store=esc_w1, secondary_store=esc_w2, r_launch_m=esc_r, r_secondary_m=9000.0,
            mar_m=26000.0, crank_deg=b_crank, max_primary_shots=4,
        ),
        VlraamFighterController(
            callsign=e2, side="blue", role="escort", patrol_heading_deg=90.0,
            patrol_altitude_m=escort_alt - 400.0, patrol_speed_ms=355.0,
            weapon_store=esc_w1, secondary_store=esc_w2, r_launch_m=esc_r, r_secondary_m=9000.0,
            mar_m=26000.0, crank_deg=-b_crank, max_primary_shots=4,
        ),
        VlraamFighterController(
            callsign=r1, side="red", role="hvaa_hunter", patrol_heading_deg=270.0,
            patrol_altitude_m=red_alt, patrol_speed_ms=red_spd,
            weapon_store="r-37m", secondary_store="r-77m", r_launch_m=185000.0, r_secondary_m=62000.0,
            mar_m=32000.0, crank_deg=r_crank, max_primary_shots=2,
        ),
        VlraamFighterController(
            callsign=r2, side="red", role="hvaa_hunter", patrol_heading_deg=270.0,
            patrol_altitude_m=red_alt - 350.0, patrol_speed_ms=red_spd - 10.0,
            weapon_store="r-37m", secondary_store="r-77m", r_launch_m=185000.0, r_secondary_m=62000.0,
            mar_m=32000.0, crank_deg=-r_crank, max_primary_shots=2,
        ),
    ]
    sim.user_state.update({
        "controllers": {c.callsign: c for c in ctrls},
        "setup_config": {
            "sep_km": round(sep_km, 1), "hvaa": hvaa_kind, "escort": escort_kind,
            "red_alt_m": round(red_alt, 0), "red_spd_ms": round(red_spd, 0), "weather": weather,
        },
    })
    sim.focus_camera(r1)
    sim.log(f"VLRAAM HVAA Intercept: 2x Su-57 (R-37M) vs {hvaa_kind.upper()} + 2x {escort_kind.upper()} at {sep_km:.0f} km")


def on_start(sim):
    for ctrl in sim.user_state.get("controllers", {}).values():
        ctrl.start(sim)


def on_step(sim, t, dt):
    ctrls = sim.user_state.get("controllers", {})
    for ctrl in ctrls.values():
        ctrl.step(sim, t, dt)
    sim.user_state["vlraam_telemetry"] = {
        cs: c.telemetry() for cs, c in ctrls.items() if hasattr(c, "telemetry")
    }


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity")
    if action == "chaff" and entity in sim.agents:
        return {"dispensed": bool(sim.dispense(entity, "chaff"))}
    return None
