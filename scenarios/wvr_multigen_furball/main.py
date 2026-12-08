"""全世代随机红外视距内格斗推演 (AIM-9X/9M, ASRAAM, IRIS-T, MICA-IR, Magic-2 vs PL-10/8, R-73/60M)."""

import math
from tactics.acm_bfm import MultiGenWvrController

SCENARIO_META = {
    "title": "全世代视距内随机红外格斗 (10型红外格斗弹随机态势)",
    "description": "反过拟合多态势 2v2 红外近距空战：每次启动按种子随机抽取初始态势（迎头交会 / 90°横切 / 高低差伏击 / 斜角交叉）、高度层（2.2-7.5 km）、进入速度、太阳角眩光、气象、诱饵弹节奏以及全部 10 型各世代红外格斗弹组合（AIM-9X/9M、ASRAAM、IRIS-T、MICA-IR、Magic-2、PL-10、PL-8、R-73、R-60M）。",
    "tags": ["wvr", "dogfight", "ir", "multigen", "randomized", "tacview", "live"],
    "origin_lat": 37.90,
    "origin_lon": -122.40,
    "local_solar_hour": 15.0,
    "weather": "few",
    "sea_state": 1,
    "default_view": "tacview",
    "duration_s": 115.0,
}

_BLUE_POOL = [
    ("typhoon", "air-to-air", {1: "asraam", 13: "asraam", 2: "asraam", 12: "asraam"}, "asraam"),
    ("gripen", "air-to-air", {1: "iris-t", 8: "iris-t", 2: "iris-t", 7: "iris-t"}, "iris-t"),
    ("rafale", "air-to-air", {1: "mica-ir", 14: "mica-ir", 2: "mica-ir", 13: "mica-ir"}, "mica-ir"),
    ("mirage2000", "air defence", {1: "magic-2", 9: "magic-2"}, "magic-2"),
    ("f16c", "air superiority", {1: "aim-9x", 9: "aim-9x", 2: "aim-9x", 8: "aim-9x"}, "aim-9x"),
    ("f15c", "air superiority", {1: "aim-9m", 11: "aim-9m", 3: "aim-9m", 9: "aim-9m"}, "aim-9m"),
]

_RED_POOL = [
    ("j20a", "internal air-to-air", {3: "pl-10", 8: "pl-10", 4: "pl-10", 7: "pl-10"}, "pl-10"),
    ("j10a", "air-to-air", {1: "pl-8", 11: "pl-8", 2: "pl-8", 10: "pl-8"}, "pl-8"),
    ("su27s", "air-to-air", {1: "r-73", 10: "r-73", 2: "r-73", 9: "r-73"}, "r-73"),
    ("mig29a", "air-to-air", {1: "r-60m", 2: "r-60m", 6: "r-60m", 7: "r-60m"}, "r-60m"),
]


def setup(sim):
    rng = sim.rng
    geom = rng.choice(["head_on_merge", "beam_offset", "high_low_split", "angled_crossing"])
    base_alt = rng.uniform(2400.0, 7200.0)
    corner_v = rng.uniform(215.0, 265.0)
    sep_km = rng.uniform(3.6, 5.8) if geom == "head_on_merge" else rng.uniform(2.6, 4.4)
    weather = rng.choice(["clear", "few", "scattered"])
    solar_hr = rng.uniform(7.5, 17.5)
    flare_cadence = rng.uniform(0.95, 1.75)

    sim.set_environment(
        weather=weather, sea_state=rng.randint(0, 3),
        wind_direction_deg=rng.uniform(0.0, 360.0), wind_speed_ms=rng.uniform(2.0, 15.0),
        local_solar_hour=solar_hr,
    )

    b_picks = rng.sample(_BLUE_POOL, 2)
    r_picks = rng.sample(_RED_POOL, 2)

    center_lat, center_lon = 37.90, -122.40
    deg_lat = 1000.0 / 6371000.0 * (180.0 / math.pi)
    deg_lon = deg_lat / math.cos(math.radians(center_lat))

    b_hdg, r_hdg = 90.0, 270.0
    b_alt, r_alt = base_alt, base_alt
    start_merged = False
    if geom == "beam_offset":
        # Converging lateral-offset merge (high aspect offset crossing -> 1-circle/2-circle fight)
        b_hdg, r_hdg = 62.0, 242.0
        b_pos = [(center_lat - 0.35 * sep_km * deg_lat, center_lon - 0.55 * sep_km * deg_lon),
                 (center_lat - 0.35 * sep_km * deg_lat - 0.65 * deg_lat, center_lon - 0.55 * sep_km * deg_lon - 0.35 * deg_lon)]
        r_pos = [(center_lat + 0.35 * sep_km * deg_lat, center_lon + 0.55 * sep_km * deg_lon),
                 (center_lat + 0.35 * sep_km * deg_lat + 0.65 * deg_lat, center_lon + 0.55 * sep_km * deg_lon + 0.35 * deg_lon)]
        start_merged = False
    elif geom == "high_low_split":
        delta_h = rng.choice([-1100.0, 1100.0])
        b_alt = max(2100.0, base_alt + delta_h)
        r_alt = max(2100.0, base_alt - delta_h)
        b_pos = [(center_lat + 0.3 * deg_lat, center_lon - 0.5 * sep_km * deg_lon),
                 (center_lat - 0.7 * deg_lat, center_lon - 0.5 * sep_km * deg_lon - 0.4 * deg_lon)]
        r_pos = [(center_lat + 0.1 * deg_lat, center_lon + 0.5 * sep_km * deg_lon),
                 (center_lat - 0.9 * deg_lat, center_lon + 0.5 * sep_km * deg_lon + 0.4 * deg_lon)]
    elif geom == "angled_crossing":
        b_hdg, r_hdg = 65.0, 295.0
        b_pos = [(center_lat - 0.8 * deg_lat, center_lon - 0.5 * sep_km * deg_lon),
                 (center_lat - 1.5 * deg_lat, center_lon - 0.5 * sep_km * deg_lon - 0.4 * deg_lon)]
        r_pos = [(center_lat + 0.8 * deg_lat, center_lon + 0.5 * sep_km * deg_lon),
                 (center_lat + 1.5 * deg_lat, center_lon + 0.5 * sep_km * deg_lon + 0.4 * deg_lon)]
    else:
        b_pos = [(center_lat + 0.3 * deg_lat, center_lon - 0.5 * sep_km * deg_lon),
                 (center_lat - 0.7 * deg_lat, center_lon - 0.5 * sep_km * deg_lon - 0.4 * deg_lon)]
        r_pos = [(center_lat + 0.1 * deg_lat, center_lon + 0.5 * sep_km * deg_lon),
                 (center_lat - 0.9 * deg_lat, center_lon + 0.5 * sep_km * deg_lon + 0.4 * deg_lon)]

    b_turn = rng.choice(["left", "right"])
    r_turn = rng.choice(["left", "right"])
    b_ids, r_ids, ctrls = [], [], []

    for i, (ac, lo, stores, wpn) in enumerate(b_picks):
        cs = f"blue-{ac}-{i+1}"
        aid = sim.add_aircraft(
            cs, f"jsbsim:{ac}", side="blue",
            latitude_deg=b_pos[i][0], longitude_deg=b_pos[i][1], altitude_msl_m=b_alt + i * 200.0,
            heading_deg=b_hdg, airspeed_ms=corner_v, loadout=lo, stores=stores,
            fuel_fraction=rng.uniform(0.50, 0.68), behavior="none",
        )
        b_ids.append(aid)
        ctrls.append(MultiGenWvrController(
            callsign=aid, side="blue", role="engaged" if i == 0 else "support",
            turn_direction=b_turn if i == 0 else ("right" if b_turn == "left" else "left"),
            initial_heading_deg=b_hdg, combat_altitude_m=b_alt + i * 200.0, corner_speed_ms=corner_v,
            weapon_store=wpn, max_shots=3, flare_interval_s=flare_cadence, start_merged=start_merged,
        ))

    for i, (ac, lo, stores, wpn) in enumerate(r_picks):
        cs = f"red-{ac}-{i+1}"
        aid = sim.add_aircraft(
            cs, f"jsbsim:{ac}", side="red",
            latitude_deg=r_pos[i][0], longitude_deg=r_pos[i][1], altitude_msl_m=r_alt + i * 200.0,
            heading_deg=r_hdg, airspeed_ms=corner_v, loadout=lo, stores=stores,
            fuel_fraction=rng.uniform(0.50, 0.68), behavior="none",
        )
        r_ids.append(aid)
        ctrls.append(MultiGenWvrController(
            callsign=aid, side="red", role="engaged" if i == 0 else "support",
            turn_direction=r_turn if i == 0 else ("right" if r_turn == "left" else "left"),
            initial_heading_deg=r_hdg, combat_altitude_m=r_alt + i * 200.0, corner_speed_ms=corner_v,
            weapon_store=wpn, max_shots=3, flare_interval_s=flare_cadence, start_merged=start_merged,
        ))

    sim.add_datalink("blue-wvr-net", b_ids, range_m=120000.0, position_period_s=0.35, tracks_period_s=0.35)
    sim.add_datalink("red-wvr-net", r_ids, range_m=120000.0, position_period_s=0.35, tracks_period_s=0.35)
    sim.user_state.update({
        "controllers": {c.callsign: c for c in ctrls},
        "setup_config": {
            "geom": geom, "alt_m": round(base_alt, 0), "sep_km": round(sep_km, 1),
            "blue": [p[3] for p in b_picks], "red": [p[3] for p in r_picks],
            "weather": weather, "solar_hr": round(solar_hr, 1),
        },
    })
    sim.focus_camera(b_ids[0])
    sim.log(f"Multi-Gen WVR ({geom}): {[p[3] for p in b_picks]} vs {[p[3] for p in r_picks]}, alt={base_alt/1000:.1f} km")


def on_start(sim):
    for ctrl in sim.user_state.get("controllers", {}).values():
        ctrl.start(sim)


def on_step(sim, t, dt):
    ctrls = sim.user_state.get("controllers", {})
    for ctrl in ctrls.values():
        ctrl.step(sim, t, dt)
    sim.user_state["wvr_telemetry"] = {cs: c.telemetry() for cs, c in ctrls.items()}


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity")
    if action == "flare" and entity in sim.agents:
        return {"flare_dispensed": bool(sim.dispense(entity, "flare"))}
    return None
