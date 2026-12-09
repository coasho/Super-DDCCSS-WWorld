"""超视距导弹制导链实测靶场 (有/无中制导数据链对比 + 冲压/双脉冲/超远程高抛包线)."""

from __future__ import annotations

import math
from typing import Any

from lanes import BvrRangeLane, offset_deg

SCENARIO_META = {
    "title": "超视距导弹制导链实测靶场 (Meteor / PL-15 有无断链对比 / R-37M)",
    "description": "4 条独立平行 BVR 导弹制导链验证航道：同条件对比 PL-15 保持中制导数据链 vs 发射后断链盲飞打击 105° 侧滑俯冲靶机，并同步实测 Meteor 冲压全程高马赫与 R-37M 145 km 高抛双脉冲远程打击。100% 原生物理与合法 Agent 雷达制导链。",
    "tags": ["missile-test", "bvr", "datalink", "meteor", "pl15", "r37m", "guidance", "tacview", "live"],
    "origin_lat": 35.80,
    "origin_lon": -123.20,
    "local_solar_hour": 11.2,
    "weather": "clear",
    "sea_state": 1,
    "default_view": "tacview",
    "duration_s": 165.0,
}

_ORIGIN_LAT = 35.80
_ORIGIN_LON = -123.20


def setup(sim):
    sim.set_environment(
        weather="clear",
        sea_state=1,
        wind_direction_deg=270.0,
        wind_speed_ms=2.0,
        local_solar_hour=11.2,
    )

    lane_specs = [
        (1, "Meteor 冲压+数据链", "blue-meteor-dl", "jsbsim:gripen", "air-to-air", None,
         "red-drone-1", "jsbsim:su27s", "meteor", 82.0, +32.0, 11000.0, 10000.0, 340.0, 260.0, False, 65.0, 1200.0),
        (2, "PL-15 双脉冲+数据链(实验组)", "blue-pl15-dl", "jsbsim:j20a", "internal air-to-air", None,
         "red-drone-2", "jsbsim:su27s", "pl-15", 88.0, +10.0, 11500.0, 10500.0, 360.0, 285.0, False, -105.0, 3200.0),
        (3, "PL-15 发射后断链(对照组)", "blue-pl15-nodl", "jsbsim:j20a", "internal air-to-air", None,
         "red-drone-3", "jsbsim:su27s", "pl-15", 88.0, -10.0, 11500.0, 10500.0, 360.0, 285.0, True, -105.0, 3200.0),
        (4, "R-37M 超远程高抛+数据链", "blue-r37m-dl", "jsbsim:su57", "internal air-to-air",
         {5: "r-37m", 6: "r-37m", 7: "r-77m", 8: "r-77m"},
         "red-hvaa-4", "jsbsim:e3g", "r-37m", 145.0, -32.0, 13000.0, 10000.0, 445.0, 220.0, False, 20.0, 0.0),
    ]

    lanes: list[BvrRangeLane] = []
    blue_ids: list[str] = []
    for (lid, lbl, sh_cs, sh_mod, sh_lo, sh_st, tg_cs, tg_mod, store, rng_km, north_km,
         sh_alt, tg_alt, sh_spd, tg_spd, drop_dl, crank_deg, dive_m) in lane_specs:
        sh_lat, sh_lon = offset_deg(_ORIGIN_LAT, _ORIGIN_LON, north_km * 1000.0, -0.45 * rng_km * 1000.0)
        tg_lat, tg_lon = offset_deg(_ORIGIN_LAT, _ORIGIN_LON, north_km * 1000.0, +0.55 * rng_km * 1000.0)
        kw: dict[str, Any] = dict(loadout=sh_lo, fuel_fraction=0.80, behavior="none")
        if sh_st is not None:
            kw["stores"] = sh_st
        sim.add_aircraft(
            sh_cs, sh_mod, side="blue",
            latitude_deg=sh_lat, longitude_deg=sh_lon, altitude_msl_m=sh_alt,
            heading_deg=90.0, airspeed_ms=sh_spd, **kw,
        )
        sim.add_aircraft(
            tg_cs, tg_mod, side="red",
            latitude_deg=tg_lat, longitude_deg=tg_lon, altitude_msl_m=tg_alt,
            heading_deg=270.0, airspeed_ms=tg_spd,
            loadout="air-to-air", fuel_fraction=0.75, behavior="none",
        )
        blue_ids.append(sh_cs)
        lanes.append(BvrRangeLane(
            lane_id=lid, label=lbl, shooter=sh_cs, target=tg_cs, store=store,
            range_km=rng_km, shooter_alt_m=sh_alt, target_alt_m=tg_alt,
            shooter_spd_ms=sh_spd, target_spd_ms=tg_spd,
            drop_datalink=drop_dl, target_crank_deg=crank_deg, target_dive_m=dive_m,
            target_crank_at_s=13.5,
        ))

    for idx, sh_cs in enumerate(blue_ids, start=1):
        sim.add_datalink(f"range-lane-{idx}", [sh_cs], range_m=380000.0, position_period_s=0.5, tracks_period_s=0.5)

    sim.user_state["lanes"] = lanes
    sim.user_state["weapon_trace"] = {}
    sim.focus_camera("blue-pl15-dl")
    sim.log("超视距导弹制导链实测靶场就绪：航道2(PL-15保持数据链) vs 航道3(PL-15发射后断链) 同条件实时对比！")


def on_start(sim):
    for lane in sim.user_state.get("lanes", []):
        lane.start(sim)


def on_step(sim, t, dt):
    lanes: list[BvrRangeLane] = sim.user_state.get("lanes", [])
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
                "target": lane.target if lane else "",
                "launch_t": float(w.launch_time_s),
                "ticks": 0, "sup_ticks": 0, "unsup_since_s": None, "pitbull_logged": False,
                "dl_lost_logged": False, "end_logged": False,
                "peak_mach": 0.0, "peak_alt_m": 0.0, "pitbull_range_km": None,
                "end": str(w.end), "miss_m": float(w.miss_m),
            }
            trace[wid] = rec

        if str(w.end) == "in_flight" and wid in live_ids:
            rec["ticks"] += 1
            wst = sim._world.vehicle(wid).state
            rec["peak_mach"] = max(rec["peak_mach"], float(wst.mach))
            rec["peak_alt_m"] = max(rec["peak_alt_m"], float(wst.altitude_msl_m))
            if w.supported:
                rec["sup_ticks"] += 1
                rec["unsup_since_s"] = None
            elif rec["sup_ticks"] > 5 and not rec["dl_lost_logged"] and not w.tracking:
                if rec["unsup_since_s"] is None:
                    rec["unsup_since_s"] = t
                elif (t - rec["unsup_since_s"]) >= 2.5:
                    rec["dl_lost_logged"] = True
                    sim.log(f"[航道{rec['lane']}] {rec['store'].upper()} 中制导数据链持续中断 (t+{t - rec['launch_t']:.1f}s) -> 转纯惯导盲飞")
            if w.tracking and not rec["pitbull_logged"]:
                rec["pitbull_logged"] = True
                rng_km = -1.0
                if lane and sim.is_alive(lane.target):
                    tst = sim.referee_state(lane.target)
                    rng_km = math.dist(wst.position_ecef, tst.position_ecef) / 1000.0
                rec["pitbull_range_km"] = rng_km
                sim.log(
                    f"[航道{rec['lane']}] {rec['store'].upper()} 主动雷达开机锁敌 (PITBULL) @ {rng_km:.1f} km "
                    f"(M{wst.mach:.2f}, 高 {wst.altitude_msl_m/1000:.1f} km)"
                )
        elif not rec["end_logged"]:
            rec["end_logged"] = True
            rec["end"] = str(w.end)
            rec["miss_m"] = float(w.miss_m)
            sup_pct = 100.0 * rec["sup_ticks"] / max(1, rec["ticks"])
            miss_txt = f"{rec['miss_m']:.1f} m" if math.isfinite(rec["miss_m"]) else "脱靶"
            sim.log(
                f"[航道{rec['lane']}] {rec['label']} 结束: {rec['end'].upper()} "
                f"(极速 M{rec['peak_mach']:.2f}, 最高 {rec['peak_alt_m']/1000:.1f} km, "
                f"数据链在线率 {sup_pct:.0f}%, 脱靶量 {miss_txt})"
            )

    sim.user_state["range_scoreboard"] = {
        rec["shooter"]: {
            "lane": rec["lane"],
            "store": rec["store"],
            "supported_pct": round(100.0 * rec["sup_ticks"] / max(1, rec["ticks"]), 1),
            "pitbull_range_km": round(rec["pitbull_range_km"], 1) if rec["pitbull_range_km"] is not None else None,
            "peak_mach": round(rec["peak_mach"], 2),
            "peak_alt_km": round(rec["peak_alt_m"] / 1000.0, 1),
            "end": rec["end"],
            "miss_m": round(rec["miss_m"], 1) if math.isfinite(rec["miss_m"]) else None,
        }
        for rec in trace.values()
    }


def on_command(sim, cmd):
    if cmd.get("command") == "focus_lane":
        lane_no = int(cmd.get("lane", 2))
        for ln in sim.user_state.get("lanes", []):
            if ln.lane_id == lane_no:
                sim.focus_camera(ln.shooter)
                return {"focused": ln.shooter}
    return None
