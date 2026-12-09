"""半主动雷达持续照射制导链实测靶场 (AIM-7M / R-27ER 保持照射 vs 中断照射对照)."""

from __future__ import annotations

import math
from typing import Any

from lanes import SarhTestLane, offset_deg

SCENARIO_META = {
    "title": "半主动雷达照射制导链靶场 (AIM-7M / R-27ER 保持照射 vs 断锁对比)",
    "description": "3 条平行 Fox-1 半主动雷达制导链实测航道：同条件对比 F-15C AIM-7M 全程保持 STT 照射命中 vs 发射后 4s 主动断锁脱靶，并同步演示 Su-27S R-27ER 38 km 持续照射与 F-Pole 侧滑拦截。100% 原生双基地雷达反射方程物理。",
    "tags": ["missile-test", "sarh", "fox1", "aim7m", "r27er", "illumination", "guidance", "tacview", "live"],
    "origin_lat": 36.00,
    "origin_lon": -122.90,
    "local_solar_hour": 10.5,
    "weather": "clear",
    "sea_state": 1,
    "default_view": "tacview",
    "duration_s": 95.0,
}

_ORIGIN_LAT = 36.00
_ORIGIN_LON = -122.90


def setup(sim):
    sim.set_environment(
        weather="clear",
        sea_state=1,
        wind_direction_deg=270.0,
        wind_speed_ms=2.0,
        local_solar_hour=10.5,
    )

    f15_7m = {4: "aim-7m", 5: "aim-7m", 7: "aim-7m", 8: "aim-7m", 1: "aim-9m", 11: "aim-9m"}
    su27_27er = {4: "r-27er", 7: "r-27er", 1: "r-73", 10: "r-73"}
    specs = [
        (1, "AIM-7M 持续STT照射(实验组)", "blue-eagle-hold", "jsbsim:f15c", "air superiority", f15_7m,
         "red-target-1", "jsbsim:su27s", "aim-7m", 28.0, +18.0, 9500.0, 310.0, 260.0, False, 0.0, 30.0),
        (2, "AIM-7M 4s后断锁(对照组)", "blue-eagle-drop", "jsbsim:f15c", "air superiority", f15_7m,
         "red-target-2", "jsbsim:su27s", "aim-7m", 28.0, 0.0, 9500.0, 310.0, 260.0, True, 0.0, 30.0),
        (3, "R-27ER 持续STT照射+F-Pole", "blue-flanker-hold", "jsbsim:su27s", "air-to-air", su27_27er,
         "red-target-3", "jsbsim:f15c", "r-27er", 38.0, -18.0, 10000.0, 330.0, 260.0, False, 24.0, 35.0),
    ]

    lanes: list[SarhTestLane] = []
    for idx, (lid, lbl, sh_cs, sh_mod, sh_lo, sh_st, tg_cs, tg_mod, store, rng_km, north_km,
              alt_m, sh_spd, tg_spd, drop_il, fpole, tturn) in enumerate(specs, start=1):
        sh_lat, sh_lon = offset_deg(_ORIGIN_LAT, _ORIGIN_LON, north_km * 1000.0, -0.5 * rng_km * 1000.0)
        tg_lat, tg_lon = offset_deg(_ORIGIN_LAT, _ORIGIN_LON, north_km * 1000.0, +0.5 * rng_km * 1000.0)
        sim.add_aircraft(
            sh_cs, sh_mod, side="blue",
            latitude_deg=sh_lat, longitude_deg=sh_lon, altitude_msl_m=alt_m,
            heading_deg=90.0, airspeed_ms=sh_spd,
            loadout=sh_lo, stores=sh_st, fuel_fraction=0.78, behavior="none",
        )
        sim.add_aircraft(
            tg_cs, tg_mod, side="red",
            latitude_deg=tg_lat, longitude_deg=tg_lon, altitude_msl_m=alt_m,
            heading_deg=270.0, airspeed_ms=tg_spd,
            loadout="air-to-air", fuel_fraction=0.75, behavior="none",
        )
        sim.add_datalink(f"sarh-lane-{idx}", [sh_cs], range_m=200000.0, position_period_s=0.5, tracks_period_s=0.5)
        lanes.append(SarhTestLane(
            lane_id=lid, label=lbl, shooter=sh_cs, target=tg_cs, store=store,
            range_km=rng_km, alt_m=alt_m, shooter_spd_ms=sh_spd, target_spd_ms=tg_spd,
            drop_illumination=drop_il, f_pole_deg=fpole, target_turn_deg=tturn,
        ))

    sim.user_state["lanes"] = lanes
    sim.user_state["weapon_trace"] = {}
    sim.focus_camera("blue-eagle-hold")
    sim.log("半主动雷达照射制导链靶场就绪：航道1(AIM-7M持续照射) vs 航道2(4s后断锁) vs 航道3(R-27ER 38km照射)！")


def on_start(sim):
    for lane in sim.user_state.get("lanes", []):
        lane.start(sim)


def on_step(sim, t, dt):
    lanes: list[SarhTestLane] = sim.user_state.get("lanes", [])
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
                "launch_t": float(w.launch_time_s),
                "ticks": 0, "sup_ticks": 0, "trk_ticks": 0,
                "lost_logged": False, "end_logged": False,
                "peak_mach": 0.0, "end": str(w.end), "miss_m": float(w.miss_m),
            }
            trace[wid] = rec

        if str(w.end) == "in_flight" and wid in live_ids:
            rec["ticks"] += 1
            wst = sim._world.vehicle(wid).state
            rec["peak_mach"] = max(rec["peak_mach"], float(wst.mach))
            if w.supported:
                rec["sup_ticks"] += 1
            if w.tracking:
                rec["trk_ticks"] += 1
            elif rec["trk_ticks"] > 10 and not rec["lost_logged"]:
                rec["lost_logged"] = True
                sim.log(f"[航道{rec['lane']}] {rec['store'].upper()} 失去母机雷达照射回波 -> 导引头立即失锁 (LOST)！")
        elif not rec["end_logged"]:
            rec["end_logged"] = True
            rec["end"] = str(w.end)
            rec["miss_m"] = float(w.miss_m)
            sup_pct = 100.0 * rec["sup_ticks"] / max(1, rec["ticks"])
            miss_txt = f"{rec['miss_m']:.1f} m" if math.isfinite(rec["miss_m"]) else "脱靶"
            sim.log(
                f"[航道{rec['lane']}] {rec['label']} 结束: {rec['end'].upper()} "
                f"(极速 M{rec['peak_mach']:.2f}, 照射保持率 {sup_pct:.0f}%, 脱靶量 {miss_txt})"
            )

    sim.user_state["range_scoreboard"] = {
        rec["shooter"]: {
            "lane": rec["lane"],
            "store": rec["store"],
            "supported_pct": round(100.0 * rec["sup_ticks"] / max(1, rec["ticks"]), 1),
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
