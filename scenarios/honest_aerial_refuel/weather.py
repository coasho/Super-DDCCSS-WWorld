"""Upper-air wind shear configuration for dual-track aerial refueling."""


def apply_ar_track_weather(sim, params):
    """Apply seed-varied upper-air crosswind/headwind along the AR tracks."""
    track_hdg = float(params.get("track_heading_deg", 90.0))
    wind_dir = (float(params.get("wind_dir_deg", 260.0)) + sim.rng.uniform(-20.0, 20.0)) % 360.0
    wind_spd = float(params.get("wind_speed_ms", 5.5)) + sim.rng.uniform(-1.5, 3.0)

    sim.user_state.update({
        "track_heading_deg": track_hdg,
        "wind_dir": wind_dir,
        "wind_spd": wind_spd,
    })
    sim.set_environment(
        weather=str(params.get("weather", "few")),
        sea_state=int(params.get("sea_state", 2)),
        wind_direction_deg=wind_dir,
        wind_speed_ms=wind_spd,
        turbulence=0.05,
    )
