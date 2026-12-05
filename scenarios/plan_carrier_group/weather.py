"""Maritime atmosphere and dynamic flight-deck wind/gusts for PLAN CSG."""


def apply_initial_weather(sim, params):
    """Initialize seed-varied maritime headwind across the carrier flight decks."""
    base_wind = float(params.get("base_wind_ms", 5.5)) + sim.rng.uniform(-1.5, 3.0)
    wind_dir = (float(params.get("wind_dir_deg", 0.0)) + 360.0 + sim.rng.uniform(-12.0, 12.0)) % 360.0
    sea_state = int(params.get("sea_state", 3))
    weather = str(params.get("weather", "few"))

    sim.user_state.update({
        "base_wind": base_wind,
        "wind_dir": wind_dir,
        "next_gust_t": 4.0,
    })
    sim.set_environment(
        weather=weather,
        sea_state=sea_state,
        wind_direction_deg=wind_dir,
        wind_speed_ms=base_wind,
        wind_gust_ms=1.8,
        turbulence=0.08,
    )


def step_sea_breeze(sim, t):
    """Apply stochastic sea-breeze and gust variation during live real-time flight ops."""
    if t >= sim.user_state.get("next_gust_t", 4.0):
        sim.user_state["next_gust_t"] = t + sim.rng.uniform(3.5, 7.0)
        spd = max(2.0, sim.user_state["base_wind"] + sim.rng.uniform(-2.0, 3.5))
        hdg = (sim.user_state["wind_dir"] + sim.rng.uniform(-10.0, 10.0)) % 360.0
        sim.set_wind(hdg, spd, gust_ms=sim.rng.uniform(1.0, 4.0), turbulence=sim.rng.uniform(0.05, 0.16))
