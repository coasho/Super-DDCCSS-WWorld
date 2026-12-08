"""Dual-track honest 6-DOF closed-loop aerial refueling scenario (KC-135R boom & KC-46A drogue)."""

import json
from pathlib import Path

from agents.receivers import deploy_receivers
from agents.tankers import deploy_tankers
from weather import apply_ar_track_weather

SCENARIO_META = {
    "title": "硬管与软管双模真实闭环空中加油 (KC-135R / KC-46A)",
    "description": "KC-135R 气动舵面硬管保障 F-15C/F-35A 与 KC-46A 十段柔性软管锥套保障 F/A-18C/EA-18G；受油机在中高空真实湍流与尾涡扰动下仅凭座舱延迟含噪光学视觉/机腹 PDL 灯光与液压受油探管/滑道门完成真实六自由度对接，包含脱靶重接、撞套甩鞭与断离复飞。",
    "tags": ["refuel", "boom", "drogue", "tanker", "link16", "live"],
    "origin_lat": 37.55,
    "origin_lon": -121.90,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 3,
    "default_view": "realistic",
    "duration_s": 180.0,
}


def _load_params():
    return json.loads(Path(__file__).with_name("params.json").read_text(encoding="utf-8"))


def setup(sim):
    sim.control_substeps = 1  # Full 60 Hz closed-loop 6-DOF formation & mechanical coupling control
    params = _load_params()
    apply_ar_track_weather(sim, params)
    tankers = deploy_tankers(sim, params)
    deploy_receivers(sim, tankers, params)


def on_start(sim):
    coord = sim.user_state.get("refuel_coordinator")
    if coord is not None:
        coord.step(sim, 0.0, 0.0)


def on_step(sim, t, dt):
    coord = sim.user_state.get("refuel_coordinator")
    if coord is not None:
        coord.step(sim, t, dt)


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity") or "blue-eagle-1"
    params = cmd.get("params") or {}
    if action == "change_track_heading":
        hdg = float(params.get("heading_deg", 90.0)) % 360.0
        sim.command_hsa("blue-shell-1", heading_deg=hdg, speed_ms=205.0, altitude_m=6500.0)
        sim.command_hsa("blue-texaco-2", heading_deg=hdg, speed_ms=205.0, altitude_m=6800.0)
        sim.log(f"AR track heading updated to {hdg:.0f} deg")
        return {"track_heading_deg": hdg}
    if action == "breakaway":
        coord = sim.user_state.get("refuel_coordinator")
        handled = coord.command_breakaway(entity) if coord is not None else False
        return {"breakaway": True, "entity": entity, "handled": handled}
    return None
