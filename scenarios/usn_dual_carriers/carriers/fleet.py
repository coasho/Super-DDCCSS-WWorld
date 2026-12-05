"""Dynamic 6-DOF USN dual-carrier strike group (CVN-78 Gerald R. Ford & CVN-68 Nimitz)."""


def deploy_usn_carriers(sim, params):
    """Spawn CVN-78 (EMALS / 3 AAG wires) and CVN-68 (C-13 steam / 4 Mk 7 wires)."""
    sea_state = int(params.get("sea_state", 3))
    specs = params["carriers"]
    handles = {}
    for key in ("cvn78", "cvn68"):
        cfg = specs[key]
        handles[key] = sim.add_carrier(
            cfg["preset"],
            carrier_id=cfg["carrier_id"],
            side=cfg.get("side", "blue"),
            latitude_deg=float(cfg["latitude_deg"]),
            longitude_deg=float(cfg["longitude_deg"]),
            heading_deg=float(cfg["heading_deg"]),
            speed_ms=float(cfg["speed_ms"]),
            sea_state=sea_state,
        )
    return handles
