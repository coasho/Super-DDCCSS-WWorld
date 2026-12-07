"""East Pacific maritime weather and live Case-I flight deck gusts."""


def apply_pacific_weather(sim, params):
    """Initialize wind-over-deck and sea state for USN dual-carrier operations."""
    base_wind = float(params.get("base_wind_ms", 5.5)) + sim.rng.uniform(-1.2, 2.8)
    wind_dir = (float(params.get("wind_dir_deg", 300.0)) + sim.rng.uniform(-10.0, 10.0)) % 360.0
    sea_state = int(params.get("sea_state", 3))
    weather = str(params.get("weather", "few"))

    sim.user_state.update({
        "base_wind": base_wind,
        "wind_dir": wind_dir,
        "next_gust_t": 5.0,
    })
    sim.set_environment(
        weather=weather,
        sea_state=sea_state,
        wind_direction_deg=wind_dir,
        wind_speed_ms=base_wind,
        wind_gust_ms=1.4,
        turbulence=0.06,
    )


def step_deck_gusts(sim, t):
    """Apply periodic stochastic flight-deck gusts."""
    if getattr(sim, "manual_wind_override", False) or sim.user_state.get("manual_wind_override", False):
        return
    if t >= sim.user_state.get("next_gust_t", 5.0):
        sim.user_state["next_gust_t"] = t + sim.rng.uniform(4.5, 8.0)
        spd = max(2.5, sim.user_state["base_wind"] + sim.rng.uniform(-1.5, 2.2))
        hdg = (sim.user_state["wind_dir"] + sim.rng.uniform(-7.0, 7.0)) % 360.0
        sim.set_wind(hdg, spd, gust_ms=sim.rng.uniform(0.8, 2.2), turbulence=sim.rng.uniform(0.04, 0.10))
