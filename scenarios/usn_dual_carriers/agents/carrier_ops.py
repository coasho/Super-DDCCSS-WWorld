"""USN dual-carrier EMALS/steam launch, Case-I optical recovery, and overhead CAP orchestration."""

from __future__ import annotations

import math
from typing import Any

from fsim.world import Level, Rejected


class UsnDualCarrierAirboss:
    """Scenario-owned USN dual-carrier deck launch & Case-I recovery director."""

    def __init__(self, assignments: list[dict[str, Any]]) -> None:
        self.assignments: dict[str, dict[str, Any]] = {
            str(item["callsign"]): dict(item) for item in assignments
        }
        self._state: dict[str, dict[str, Any]] = {}

    def start(self, sim: Any) -> None:
        """Configure deck spool holdbacks, Case-I optical approaches, and CAP orbit after world.seal()."""
        for cs, cfg in self.assignments.items():
            if not sim.is_alive(cs):
                continue
            ag = sim.agent(cs)
            meta = sim.agent_meta(cs)
            role = str(cfg["role"])
            cid = sim.carrier_native_id(cfg["carrier"])
            st: dict[str, Any] = {
                "role": role,
                "carrier_id": cid,
                "stage": "init",
                "fired": False,
            }
            self._state[cs] = st

            if role == "approach":
                sim.command_behavior(
                    cs,
                    "recovery",
                    carrier_mode=1.0,
                    carrier_id=float(cid),
                    hook_down=1.0 if cfg.get("hook_down", True) else 0.0,
                    approach_speed_ms=float(cfg.get("approach_speed_ms", 73.5)),
                    glideslope_deg=float(cfg.get("glideslope_deg", 3.5)),
                )
                st["stage"] = "approach"
            elif role == "cap_orbit":
                cst = sim.carrier_state(cfg["carrier"])
                c_lat = math.degrees(cst.latitude_rad) if cst is not None else float(meta["initial_latitude_deg"])
                c_lon = math.degrees(cst.longitude_rad) if cst is not None else float(meta["initial_longitude_deg"])
                sim.command_orbit(
                    cs,
                    latitude_deg=c_lat,
                    longitude_deg=c_lon,
                    altitude_m=float(cfg.get("orbit_altitude_m", 1500.0)),
                    radius_m=float(cfg.get("orbit_radius_m", 6000.0)),
                    speed_ms=float(cfg.get("orbit_speed_ms", 175.0)),
                    clockwise=True,
                )
                st["stage"] = "orbit"
            elif role == "catapult":
                try:
                    ag.submit(
                        Level.ACTUATOR,
                        aileron=0.0,
                        elevator=0.0,
                        rudder=0.0,
                        throttle=0.45,
                        flaps=0.5,
                        gear_down=1.0,
                        brake_left=1.0,
                        brake_right=1.0,
                    )
                    st["stage"] = "spool"
                except Rejected:
                    st["stage"] = "inactive"

    def fire_now(self, sim: Any, callsign: str) -> bool:
        """Immediately launch the armed catapult aircraft `callsign`."""
        cs = str(callsign)
        cfg = self.assignments.get(cs)
        st = self._state.get(cs)
        if cfg is None or st is None or not sim.is_alive(cs):
            return sim.fire_catapult(cs)
        if st["role"] == "catapult" and st["stage"] == "spool":
            sim.command_behavior(
                cs,
                "launch",
                carrier_mode=1.0,
                carrier_id=float(st["carrier_id"]),
                catapult=float(int(cfg.get("slot_index", 0)) % 4),
                complete_agl_m=float(cfg.get("complete_agl_m", 140.0)),
            )
            st["stage"] = "launched"
            st["fired"] = True
        return sim.fire_catapult(cs)

    def step(self, sim: Any, t: float, dt: float) -> None:
        """Advance staggered catapult holdback spool-ups and automatic firing."""
        for cs, cfg in self.assignments.items():
            if not sim.is_alive(cs):
                continue
            st = self._state.get(cs)
            if st is None or st["role"] != "catapult" or st.get("stage") == "inactive":
                continue
            ag = sim.agent(cs)
            dly = float(cfg.get("fire_delay_s", 6.5))

            try:
                if st["stage"] == "spool":
                    if t >= dly - 0.35:
                        sim.command_behavior(
                            cs,
                            "launch",
                            carrier_mode=1.0,
                            carrier_id=float(st["carrier_id"]),
                            catapult=float(int(cfg.get("slot_index", 0)) % 4),
                            complete_agl_m=float(cfg.get("complete_agl_m", 140.0)),
                        )
                        st["stage"] = "launched"
                    else:
                        thr = 0.45 if t < dly - 2.5 else min(0.80, 0.45 + 0.35 * ((t - (dly - 2.5)) / 2.15))
                        ag.submit(
                            Level.ACTUATOR,
                            aileron=0.0,
                            elevator=0.0,
                            rudder=0.0,
                            throttle=thr,
                            flaps=0.5,
                            gear_down=1.0,
                            brake_left=1.0,
                            brake_right=1.0,
                        )
                if not st["fired"] and t >= dly:
                    sim.fire_catapult(cs)
                    st["fired"] = True
            except Rejected:
                st["stage"] = "inactive"
