"""Realistic upper-air crosswind, gusts & moderate clear-air turbulence for AAR tracks."""


def apply_ar_track_weather(sim, params):
    """Apply seed-varied upper-air crosswind, gusts and realistic moderate turbulence."""
    track_hdg = float(params.get("track_heading_deg", 90.0))
    wind_dir = (float(params.get("wind_dir_deg", 245.0)) + sim.rng.uniform(-35.0, 35.0)) % 360.0
    wind_spd = float(params.get("wind_speed_ms", 9.5)) + sim.rng.uniform(-2.0, 2.5)
    wind_gust = float(params.get("wind_gust_ms", 2.6)) + sim.rng.uniform(-0.8, 1.0)
    t_lo = float(params.get("turbulence_min", 0.14))
    t_hi = float(params.get("turbulence_max", 0.24))
    turb = sim.rng.uniform(t_lo, t_hi)

    sim.user_state.update({
        "track_heading_deg": track_hdg,
        "wind_dir": wind_dir,
        "wind_spd": wind_spd,
        "wind_gust": wind_gust,
        "turbulence": turb,
    })
    sim.set_environment(
        weather=str(params.get("weather", "few")),
        sea_state=int(params.get("sea_state", 3)),
        wind_direction_deg=wind_dir,
        wind_speed_ms=wind_spd,
        wind_gust_ms=wind_gust,
        turbulence=turb,
    )
