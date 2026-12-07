"""美军福特号与尼米兹号双航母协同起降推演 (CVN-78 Gerald R. Ford / CVN-68 Nimitz)."""

import json
from pathlib import Path

from agents.airwing import deploy_usn_airwing
from carriers.fleet import deploy_usn_carriers
from weather import apply_pacific_weather, step_deck_gusts

SCENARIO_META = {
    "title": "美军福特号与尼米兹号双航母协同起降 (CVN-78 / CVN-68)",
    "description": "东太平洋双航母并列编队：CVN-78 福特号 EMALS 电磁弹射/3道 AAG 阻拦索与 CVN-68 尼米兹号 C-13 蒸汽弹射/4道 Mk 7 同场 Case I 起降回收。",
    "tags": ["carrier", "usn", "emals", "steam", "case1", "live"],
    "origin_lat": 37.352,
    "origin_lon": -123.148,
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
    apply_pacific_weather(sim, params)
    carriers = deploy_usn_carriers(sim, params)
    deploy_usn_airwing(sim, carriers, params)


def on_start(sim):
    airboss = sim.user_state.get("carrier_airboss")
    if airboss is not None:
        airboss.start(sim)


def on_step(sim, t, dt):
    step_deck_gusts(sim, t)
    airboss = sim.user_state.get("carrier_airboss")
    if airboss is not None:
        airboss.step(sim, t, dt)


def on_command(sim, cmd):
    action = cmd.get("command", "")
    entity = cmd.get("entity") or "blue-ford-1"
    if action in ("launch", "launch_now"):
        airboss = sim.user_state.get("carrier_airboss")
        fired = airboss.fire_now(sim, entity) if airboss is not None else sim.fire_catapult(entity)
        return {"launched": fired, "entity": entity}
    if action == "wave_off":
        sim.set_carrier_hook(entity, deploy=False)
        sim.command_hsa(entity, heading_deg=291.0, speed_ms=138.0, altitude_m=380.0)
        sim.log(f"Case I wave-off executed for {entity}")
        return {"wave_off": True, "entity": entity}
    if action == "clear_deck":
        return {"released": sim.release_arrestment(entity), "entity": entity}
    return None
