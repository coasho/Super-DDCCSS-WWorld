"""硬管与软管双模远距会合空中加油推演 (KC-135R / KC-46A)."""

import json
from pathlib import Path

from agents.receivers import deploy_receivers
from agents.tankers import deploy_tankers
from weather import apply_ar_track_weather

SCENARIO_META = {
    "title": "硬管与软管双模远距会合空中加油 (KC-135R / KC-46A)",
    "description": "KC-135R 硬管保障 F-15C/F-35A 与 KC-46A 软管锥套保障 F/A-18C/EA-18G，各受油机从千米外依托 Link-16 真实机动会合、尾流耦合与输油。",
    "tags": ["refuel", "boom", "drogue", "tanker", "link16", "live"],
    "origin_lat": 37.55,
    "origin_lon": -121.90,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 2,
    "default_view": "realistic",
    "duration_s": 240.0,
}


def _load_params():
    return json.loads(Path(__file__).with_name("params.json").read_text(encoding="utf-8"))


def setup(sim):
    params = _load_params()
    apply_ar_track_weather(sim, params)
    tankers = deploy_tankers(sim, params)
    deploy_receivers(sim, tankers, params)


def on_step(sim, t, dt):
    pass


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
        return {"breakaway": True, "entity": entity}
    return None
