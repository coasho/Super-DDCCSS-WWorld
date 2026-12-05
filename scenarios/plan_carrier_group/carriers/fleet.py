"""Dynamic 6-DOF PLAN three-carrier surface formation (CV-16 / CV-17 / CV-18)."""


def deploy_plan_carriers(sim, params):
    """Spawn Liaoning (CV-16), Shandong (CV-17), and Fujian (CV-18) steaming North in formation."""
    sea_state = int(params.get("sea_state", 3))
    specs = params["carriers"]
    handles = {}
    for key in ("cv16", "cv17", "cv18"):
        cfg = specs[key]
        handles[key] = sim.add_carrier(
            cfg["preset"],
            carrier_id=cfg["carrier_id"],
            side=cfg.get("side", "red"),
            latitude_deg=float(cfg["latitude_deg"]),
            longitude_deg=float(cfg["longitude_deg"]),
            heading_deg=float(cfg["heading_deg"]),
            speed_ms=float(cfg["speed_ms"]),
            sea_state=sea_state,
        )
    return handles
