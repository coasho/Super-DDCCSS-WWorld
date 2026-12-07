"""KSFO crosswind & runway surface weather generator."""

from __future__ import annotations

from typing import Any


def apply_ksfo_weather(sim: Any, rwy_hdg_deg: float) -> dict[str, Any]:
    """Configure seeded crosswind and dry/wet surface condition for KSFO 28R/28L."""
    xwind_spd = 8.5 + sim.rng.uniform(-1.5, 4.0)
    xwind_dir = (rwy_hdg_deg + sim.rng.choice([-72.0, 72.0]) + sim.rng.uniform(-12.0, 12.0)) % 360.0
    wet_runway = bool(sim.rng.random() < 0.25)
    state = {"xwind_spd": xwind_spd, "xwind_dir": xwind_dir, "wet": wet_runway, "next_gust_t": 4.0}
    sim.user_state.update(state)
    sim.set_environment(
        weather="rain" if wet_runway else "few",
        wind_direction_deg=xwind_dir,
        wind_speed_ms=xwind_spd,
        wind_gust_ms=2.2,
        turbulence=0.09,
        precipitation=0.75 if wet_runway else 0.0,
    )
    return state


def step_ksfo_gusts(sim: Any, t: float) -> None:
    """Apply realistic intermittent bay-breeze crosswind gusts across KSFO.

    Honors interactive manual wind/sea-state overrides (especially calm level 0):
    never overwrites user-selected zero wind or custom wind speeds.
    """
    if getattr(sim, "manual_wind_override", False) or sim.user_state.get("manual_wind_override", False):
        return
    if t >= sim.user_state.get("next_gust_t", 4.0):
        sim.user_state["next_gust_t"] = t + sim.rng.uniform(3.5, 6.5)
        spd = max(4.0, sim.user_state["xwind_spd"] + sim.rng.uniform(-1.8, 2.5))
        hdg = (sim.user_state["xwind_dir"] + sim.rng.uniform(-9.0, 9.0)) % 360.0
        sim.set_wind(hdg, spd, gust_ms=sim.rng.uniform(1.0, 3.0), turbulence=0.10)
