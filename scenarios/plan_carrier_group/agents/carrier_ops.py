"""PLAN three-carrier deck launch (STOBAR & EMALS), Case-I recovery, and overhead CAP orchestration."""

from __future__ import annotations

import math
from typing import Any

from fsim.world import AltitudeReference, Level, Rejected, SpeedReference


def _wrap_pi(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


class PlanCarrierAirboss:
    """Scenario-owned deck launch/recovery controller using strictly legal `Agent` handles."""

    def __init__(self, assignments: list[dict[str, Any]]) -> None:
        self.assignments: dict[str, dict[str, Any]] = {
            str(item["callsign"]): dict(item) for item in assignments
        }
        self._state: dict[str, dict[str, Any]] = {}

    def start(self, sim: Any) -> None:
        """Apply initial deck holdbacks, Case-I optical recovery, and CAP orbit after world.seal()."""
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
                "launch_hdg_rad": math.radians(float(meta["initial_heading_deg"])),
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
            elif role in ("catapult", "stobar_deck", "stobar_skijump"):
                # Quiet holdback on deck with neutral control surfaces and brakes locked
                init_thr = 0.35 if role == "stobar_skijump" else 0.45
                try:
                    ag.submit(
                        Level.ACTUATOR,
                        aileron=0.0,
                        elevator=0.0,
                        rudder=0.0,
                        throttle=init_thr,
                        flaps=0.5,
                        gear_down=1.0,
                        brake_left=1.0,
                        brake_right=1.0,
                    )
                    st["stage"] = "spool"
                except Rejected:
                    st["stage"] = "inactive"

    def fire_now(self, sim: Any, callsign: str) -> bool:
        """Immediately trigger catapult shot or STOBAR wheel-chock release for `callsign`."""
        cs = str(callsign)
        cfg = self.assignments.get(cs)
        st = self._state.get(cs)
        if cfg is None or st is None or not sim.is_alive(cs):
            return sim.fire_catapult(cs)
        role = st["role"]
        if role in ("catapult", "stobar_deck") and st["stage"] == "spool":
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
        if role == "stobar_skijump" and st["stage"] == "spool":
            st["stage"] = "roll"
            st["fired"] = True
            sim.fire_catapult(cs)
            sim.log(f"STOBAR wheel chocks retracted for {cs}")
            return True
        return sim.fire_catapult(cs)

    def step(self, sim: Any, t: float, dt: float) -> None:
        """Advance staggered deck launch holdbacks and STOBAR ski-jump rollouts."""
        for cs, cfg in self.assignments.items():
            if not sim.is_alive(cs):
                continue
            st = self._state.get(cs)
            if st is None or st.get("stage") == "inactive":
                continue
            role = st["role"]
            ag = sim.agent(cs)
            dly = float(cfg.get("fire_delay_s", 6.5))

            try:
                if role in ("catapult", "stobar_deck"):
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

                elif role == "stobar_skijump":
                    stage = st["stage"]
                    if stage == "climb":
                        continue
                    own = ag.ownship()
                    if bool(getattr(own, "crashed", False)):
                        st["stage"] = "inactive"
                        continue
                    launch_hdg = float(st["launch_hdg_rad"])
                    phi = float(own.euler_rad[0])
                    theta = float(own.euler_rad[1])
                    psi = float(own.euler_rad[2])
                    hdg_err = _wrap_pi(launch_hdg - psi)
                    alt_msl = float(own.altitude_msl_m)
                    tas = float(own.airspeed_true_ms)
                    on_gnd = bool(getattr(own, "on_ground", alt_msl < 28.0))

                    if stage == "spool":
                        if t >= dly:
                            st["stage"] = "roll"
                            stage = "roll"
                            if not st["fired"]:
                                sim.fire_catapult(cs)
                                st["fired"] = True
                        else:
                            thr = 0.35 if t < dly - 0.8 else min(1.0, 0.35 + 0.65 * ((t - (dly - 0.8)) / 0.8))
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
                            continue

                    if stage == "roll":
                        if (not on_gnd and tas > 44.0) or alt_msl > 30.0:
                            st["stage"] = "bow_clear"
                            stage = "bow_clear"
                        else:
                            aero_blend = max(0.0, min(1.0, (tas - 14.0) / 20.0))
                            steer_blend = max(0.0, min(1.0, (tas - 4.0) / 8.0))
                            rud = steer_blend * max(-0.28, min(0.28, -1.2 * hdg_err))
                            ail = aero_blend * max(-0.45, min(0.45, -1.8 * phi))
                            elev = -0.06 if tas > 45.0 else 0.0
                            ag.submit(
                                Level.ACTUATOR,
                                aileron=ail,
                                elevator=elev,
                                rudder=rud,
                                throttle=1.0,
                                flaps=0.5,
                                gear_down=1.0,
                                brake_left=0.0,
                                brake_right=0.0,
                            )
                            continue

                    if stage == "bow_clear":
                        if alt_msl >= 55.0 and tas >= 75.0:
                            st["stage"] = "climb"
                            ag.submit_hsa(
                                heading_rad=_wrap_pi(launch_hdg) % (2.0 * math.pi),
                                speed=175.0,
                                speed_reference=SpeedReference.TRUE_AIRSPEED,
                                altitude_m=max(450.0, float(cfg.get("complete_agl_m", 140.0)) + 260.0),
                                altitude_reference=AltitudeReference.MSL,
                            )
                        else:
                            pitch_err = math.radians(15.0) - theta
                            elev = max(-0.45, min(0.20, -1.6 * pitch_err))
                            ail = max(-0.5, min(0.5, -2.0 * phi))
                            gear_cmd = 0.0 if alt_msl > 38.0 else 1.0
                            ag.submit(
                                Level.ACTUATOR,
                                aileron=ail,
                                elevator=elev,
                                rudder=0.0,
                                throttle=1.0,
                                flaps=0.5,
                                gear_down=gear_cmd,
                                brake_left=0.0,
                                brake_right=0.0,
                            )
            except Rejected:
                st["stage"] = "inactive"
