"""视距内红外离轴与抗诱饵干扰实测靶场 (AIM-9X / IRIS-T 成像红外 vs AIM-9M / R-73 传统红外)."""

from __future__ import annotations

import math
from typing import Any

from lanes import WvrIrLane, offset_deg

SCENARIO_META = {
    "title": "视距内红外抗诱饵与大离轴实测靶场 (AIM-9X / IRIS-T vs AIM-9M / R-73)",
    "description": "4 条平行 WVR 红外近距弹验证航道：同条件对比现代成像红外（AIM-9X）与传统红外（AIM-9M、R-73）面对大过载急转 + 密集热焰弹时的抗干扰能力，并同步演示 IRIS-T 35° 大离轴角（HOBS）推力矢量急转锁敌命中。",
    "tags": ["missile-test", "wvr", "ir", "iir", "aim9x", "irist", "aim9m", "r73", "flares", "hobs", "live"],
    "origin_lat": 36.10,
    "origin_lon": -122.60,
    "local_solar_hour": 14.0,
    "weather": "clear",
    "sea_state": 1,
    "default_view": "realistic",
    "duration_s": 55.0,
}

_ORIGIN_LAT = 36.10
_ORIGIN_LON = -122.60


def setup(sim):
    sim.set_environment(
        weather="clear",
        sea_state=1,
        wind_direction_deg=270.0,
        wind_speed_ms=2.0,
        local_solar_hour=14.0,
    )

    f16_9x = {1: "aim-9x", 9: "aim-9x", 2: "aim-9x", 8: "aim-9x"}
    f15_9m = {1: "aim-9m", 11: "aim-9m", 3: "aim-9m", 9: "aim-9m"}
    su27_73 = {1: "r-73", 10: "r-73", 2: "r-73", 9: "r-73"}
    typhoon_irist = {1: "iris-t", 13: "iris-t", 2: "iris-t", 12: "iris-t"}

    specs = [
        (1, "AIM-9X 成像红外 vs 破防+热焰弹", "blue-viper-9x", "jsbsim:f16c", "air superiority", f16_9x,
         "red-flarer-1", "jsbsim:su27s", "aim-9x", 3.4, +18.0, 90.0, 90.0, True),
        (2, "AIM-9M 传统红外 vs 破防+热焰弹", "blue-eagle-9m", "jsbsim:f15c", "air superiority", f15_9m,
         "red-flarer-2", "jsbsim:su27s", "aim-9m", 3.4, +6.0, 90.0, 90.0, True),
        (3, "R-73 传统红外 vs 破防+热焰弹", "blue-flanker-73", "jsbsim:su27s", "air-to-air", su27_73,
         "red-flarer-3", "jsbsim:f15c", "r-73", 3.4, -6.0, 90.0, 90.0, True),
        (4, "IRIS-T 35°大离轴 HOBS 发射", "blue-typhoon-hobs", "jsbsim:typhoon", "air-to-air", typhoon_irist,
         "red-target-4", "jsbsim:su27s", "iris-t", 3.1, -18.0, 125.0, 90.0, False),
    ]

    lanes: list[WvrIrLane] = []
    for idx, (lid, lbl, sh_cs, sh_mod, sh_lo, sh_st, tg_cs, tg_mod, store, rng_km, north_km, sh_hdg, tg_hdg, ev_fl) in enumerate(specs, start=1):
        sh_lat, sh_lon = offset_deg(_ORIGIN_LAT, _ORIGIN_LON, north_km * 1000.0, 0.0)
        tg_lat, tg_lon = offset_deg(_ORIGIN_LAT, _ORIGIN_LON, north_km * 1000.0, rng_km * 1000.0)
        sim.add_aircraft(
            sh_cs, sh_mod, side="blue",
            latitude_deg=sh_lat, longitude_deg=sh_lon, altitude_msl_m=5200.0,
            heading_deg=sh_hdg, airspeed_ms=260.0,
            loadout=sh_lo, stores=sh_st, fuel_fraction=0.72, behavior="none",
        )
        sim.add_aircraft(
            tg_cs, tg_mod, side="red",
            latitude_deg=tg_lat, longitude_deg=tg_lon, altitude_msl_m=5200.0,
            heading_deg=tg_hdg, airspeed_ms=240.0,
            loadout="air-to-air", fuel_fraction=0.72, behavior="none",
        )
        sim.add_datalink(f"wvr-lane-{idx}", [sh_cs], range_m=120000.0, position_period_s=0.5, tracks_period_s=0.5)
        lanes.append(WvrIrLane(
            lane_id=lid, label=lbl, shooter=sh_cs, target=tg_cs, store=store,
            alt_m=5200.0, shooter_hdg_deg=sh_hdg, target_hdg_deg=tg_hdg,
            shooter_spd_ms=260.0, target_spd_ms=240.0, evade_and_flare=ev_fl,
        ))

    sim.user_state["lanes"] = lanes
    sim.user_state["weapon_trace"] = {}
    sim.focus_camera("blue-viper-9x")
    sim.log("视距内红外抗诱饵与大离轴靶场就绪：AIM-9X(IIR) vs AIM-9M/R-73(IR) + IRIS-T 35° HOBS！")


def on_start(sim):
    for lane in sim.user_state.get("lanes", []):
        lane.start(sim)


def on_step(sim, t, dt):
    lanes: list[WvrIrLane] = sim.user_state.get("lanes", [])
    for lane in lanes:
        lane.step(sim, t)

    trace: dict[int, dict[str, Any]] = sim.user_state.setdefault("weapon_trace", {})
    lane_by_shooter = {ln.shooter: ln for ln in lanes}
    id_to_cs = {vid: cs for cs, vid in sim._vehicle_ids.items()}
    live_ids = set(sim._world.vehicle_ids())

    for w in sim.referee.weapons():
        wid = int(w.id)
        sh_cs = id_to_cs.get(int(w.launcher), str(w.launcher))
        lane = lane_by_shooter.get(sh_cs)
        rec = trace.get(wid)
        if rec is None:
            rec = {
                "lane": lane.lane_id if lane else 0,
                "label": lane.label if lane else sh_cs,
                "store": str(w.store),
                "shooter": sh_cs,
                "ticks": 0, "trk_ticks": 0, "untrk_since_s": None, "lost_logged": False, "end_logged": False,
                "peak_mach": 0.0, "end": str(w.end), "miss_m": float(w.miss_m),
            }
            trace[wid] = rec

        if str(w.end) == "in_flight" and wid in live_ids:
            rec["ticks"] += 1
            wst = sim._world.vehicle(wid).state
            rec["peak_mach"] = max(rec["peak_mach"], float(wst.mach))
            if w.tracking:
                rec["trk_ticks"] += 1
                rec["untrk_since_s"] = None
            elif rec["trk_ticks"] > 6 and not rec["lost_logged"]:
                if rec["untrk_since_s"] is None:
                    rec["untrk_since_s"] = t
                elif (t - rec["untrk_since_s"]) >= 0.8:
                    rec["lost_logged"] = True
                    sim.log(f"[航道{rec['lane']}] {rec['store'].upper()} 被热焰弹/大过载诱骗失锁 (LOST)！")
        elif not rec["end_logged"]:
            rec["end_logged"] = True
            rec["end"] = str(w.end)
            rec["miss_m"] = float(w.miss_m)
            miss_txt = f"{rec['miss_m']:.1f} m" if math.isfinite(rec["miss_m"]) else "脱靶"
            sim.log(f"[航道{rec['lane']}] {rec['label']} 结束: {rec['end'].upper()} (极速 M{rec['peak_mach']:.2f}, 脱靶量 {miss_txt})")

    sim.user_state["range_scoreboard"] = {
        rec["shooter"]: {
            "lane": rec["lane"],
            "store": rec["store"],
            "tracking_pct": round(100.0 * rec["trk_ticks"] / max(1, rec["ticks"]), 1),
            "peak_mach": round(rec["peak_mach"], 2),
            "end": rec["end"],
            "miss_m": round(rec["miss_m"], 1) if math.isfinite(rec["miss_m"]) else None,
        }
        for rec in trace.values()
    }


def on_command(sim, cmd):
    if cmd.get("command") == "focus_lane":
        lane_no = int(cmd.get("lane", 1))
        for ln in sim.user_state.get("lanes", []):
            if ln.lane_id == lane_no:
                sim.focus_camera(ln.shooter)
                return {"focused": ln.shooter}
    return None
