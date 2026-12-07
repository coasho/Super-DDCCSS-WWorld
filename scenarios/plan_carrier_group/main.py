"""中国海军三航母编队实时起降推演 (CV-16 辽宁舰 / CV-17 山东舰 / CV-18 福建舰)."""

import json
from pathlib import Path

from agents.airwing import deploy_plan_airwing
from carriers.fleet import deploy_plan_carriers
from weather import apply_initial_weather, step_sea_breeze

SCENARIO_META = {
    "title": "中国海军三航母编队实时起降 (CV-16 / CV-17 / CV-18)",
    "description": "南海三级海况三航母协同：辽宁舰 14° 滑跃、山东舰 12° 滑跃满加力起飞、福建舰电磁弹射与四道索阻拦着舰，含实时阵风扰动与放飞指令。",
    "tags": ["carrier", "plan", "stobar", "catobar", "emals", "live"],
    "origin_lat": 22.0,
    "origin_lon": 115.0,
    "local_solar_hour": 14.2,
    "weather": "few",
    "sea_state": 3,
    "default_view": "realistic",
    "duration_s": 240.0,
}


def _load_params():
    return json.loads(Path(__file__).with_name("params.json").read_text(encoding="utf-8"))


def setup(sim):
    params = _load_params()
    apply_initial_weather(sim, params)
    carriers = deploy_plan_carriers(sim, params)
    deploy_plan_airwing(sim, carriers, params)


def on_start(sim):
    airboss = sim.user_state.get("carrier_airboss")
    if airboss is not None:
        airboss.start(sim)


def on_step(sim, t, dt):
    step_sea_breeze(sim, t)
    airboss = sim.user_state.get("carrier_airboss")
    if airboss is not None:
        airboss.step(sim, t, dt)


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity") or "red-shark-3"
    if action in ("launch", "launch_now"):
        airboss = sim.user_state.get("carrier_airboss")
        fired = airboss.fire_now(sim, entity) if airboss is not None else sim.fire_catapult(entity)
        return {"launched": fired, "entity": entity}
    if action == "wave_off":
        sim.set_carrier_hook(entity, deploy=False)
        sim.command_hsa(entity, heading_deg=353.0, speed_ms=135.0, altitude_m=360.0)
        sim.log(f"wave-off ordered for {entity}")
        return {"wave_off": True, "entity": entity}
    if action == "clear_deck":
        return {"released": sim.release_arrestment(entity), "entity": entity}
    return None
