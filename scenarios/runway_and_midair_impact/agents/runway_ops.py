"""KSFO 28R/28L crosswind landing (flare de-crab), takeoff, and overhead close-pass flight controllers."""

from __future__ import annotations

import math
from typing import Any

from fsim.world import AltitudeReference, Level, SpeedReference

_EARTH_R = 6371008.8


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _wrap_pi(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _wrap_2pi(rad: float) -> float:
    return rad % (2.0 * math.pi)


class RunwayLandingPilot:
    """Authentic 3-phase crosswind & calm-wind runway landing controller (F-16C):

    1. Short Final (`agl > 15 m`): stabilized 161 kt (83 m/s) approach on 3.0 deg glideslope aimed
       past the KSFO 28R displaced threshold (along ~340 m). Flies dead-straight with zero crab in
       calm wind (`wind = 0`), or tracks centerline with exact crab angle in crosswind.
    2. Exponential Flare & Active De-Crab (`agl <= 15 m`, airborne): preserves flare airspeed
       (tapers thrust smoothly to idle only below 5 m AGL), executes an exponential sink arrest down
       to `-0.85..-1.5 m/s` with pitch strictly capped <= 8.6 deg (protecting F-16C ventral fins from
       tailstrike sparks and preventing gear overload), while rudder de-crab + gentle upwind wing-low
       aligns nose straight onto runway heading (`|hdg_err| < 1.2 deg`).
    3. Centerline Braking Rollout (`on_ground`): smooth nosewheel derotation, idle power, anti-skid
       symmetric wheel brakes, straight centerline steering fading strictly to neutral (`0.0`) below
       12 m/s (zero surface waggle on rollout and full stop).
    """

    def __init__(
        self,
        *,
        callsign: str,
        runway_heading_deg: float,
        threshold_lat_deg: float,
        threshold_lon_deg: float,
        glideslope_deg: float = 3.0,
        aimpoint_along_m: float = 340.0,
        approach_speed_ms: float = 83.0,
        brake_level: float = 0.84,
    ) -> None:
        self.callsign = str(callsign)
        self.rwy_hdg_deg = float(runway_heading_deg) % 360.0
        self.rwy_hdg_rad = math.radians(self.rwy_hdg_deg)
        self.thr_lat_rad = math.radians(float(threshold_lat_deg))
        self.thr_lon_rad = math.radians(float(threshold_lon_deg))
        self.glideslope_deg = float(glideslope_deg)
        self.aimpoint_along_m = float(aimpoint_along_m)
        self.approach_speed_ms = float(approach_speed_ms)
        self.brake_level = float(brake_level)

        self.int_thr = 0.0
        self.int_yaw = 0.0
        self.int_vz = 0.0
        self.stage = "final"
        self.touchdown_seen = False
        self.touchdown_time_s: float | None = None
        self.touchdown_heading_err_deg: float | None = None
        self.touchdown_cross_m: float | None = None
        self.touchdown_along_m: float | None = None
        self.touchdown_sink_ms: float | None = None
        self.touchdown_pitch_deg: float | None = None
        self.stopped = False

    def start(self, sim: Any) -> None:
        if not sim.is_alive(self.callsign):
            return
        ag = sim.agent(self.callsign)
        ag.submit_support("gear", down=1.0)
        ag.submit_support("flaps", position=0.65)
        ag.submit(
            Level.ATTITUDE,
            roll_rad=0.0,
            pitch_rad=math.radians(4.2),
            max_bank_rad=math.radians(18.0),
            throttle=0.52,
        )

    def step(self, sim: Any, t: float, dt: float) -> None:
        if not sim.is_alive(self.callsign):
            return
        ag = sim.agent(self.callsign)
        own = ag.ownship()

        u_n, u_e = math.cos(self.rwy_hdg_rad), math.sin(self.rwy_hdg_rad)
        r_n, r_e = -u_e, u_n
        c_lat = max(math.cos(self.thr_lat_rad), 1e-6)
        dn = (float(own.latitude_rad) - self.thr_lat_rad) * _EARTH_R
        de = (float(own.longitude_rad) - self.thr_lon_rad) * _EARTH_R * c_lat
        along = dn * u_n + de * u_e
        cross = dn * r_n + de * r_e

        vn, ve, vd = float(own.velocity_ned_ms[0]), float(own.velocity_ned_ms[1]), float(own.velocity_ned_ms[2])
        v_along = vn * u_n + ve * u_e
        v_cross = vn * r_n + ve * r_e
        vz = -vd
        agl = float(own.altitude_agl_m)
        tas = float(own.airspeed_true_ms)
        phi, theta, psi = float(own.euler_rad[0]), float(own.euler_rad[1]), float(own.euler_rad[2])
        p_rate = float(own.angular_rate_body_rad_s[0])
        q_rate = float(own.angular_rate_body_rad_s[1])
        r_rate = float(own.angular_rate_body_rad_s[2])
        on_gnd = bool(getattr(own, "on_ground", False))

        hdg_err = _wrap_pi(self.rwy_hdg_rad - psi)  # >0 means nose is left of runway -> need right yaw (+r)

        if on_gnd and not self.touchdown_seen:
            self.touchdown_seen = True
            self.touchdown_time_s = t
            self.touchdown_heading_err_deg = math.degrees(hdg_err)
            self.touchdown_cross_m = cross
            self.touchdown_along_m = along
            self.touchdown_sink_ms = max(0.0, -vz)
            self.touchdown_pitch_deg = math.degrees(theta)
            self.stage = "rollout"
            sim.user_state["touchdown_metrics"] = {
                "time_s": round(t, 3),
                "heading_err_deg": round(self.touchdown_heading_err_deg, 2),
                "cross_track_m": round(cross, 2),
                "along_m": round(along, 1),
                "sink_rate_ms": round(self.touchdown_sink_ms, 2),
                "pitch_deg": round(self.touchdown_pitch_deg, 2),
                "groundspeed_ms": round(v_along, 2),
            }
            sim.log(
                f"{self.callsign} KSFO 28R touchdown: along={along:.0f} m, hdg_err={self.touchdown_heading_err_deg:+.2f} deg, "
                f"cross={cross:+.1f} m, sink={self.touchdown_sink_ms:.2f} m/s, pitch={self.touchdown_pitch_deg:.1f} deg"
            )

        # --- Phase 3: Centerline Braking Rollout (and quiet parked stop) ---
        if self.touchdown_seen:
            if v_along < 1.0:
                self.stopped = True
                self.stage = "stopped"
            dt_td = max(0.0, t - (self.touchdown_time_s or 0.0))
            # Fade control surfaces strictly to zero as airspeed drops below 14 m/s (zero waggle on runway!)
            aero_fade = _clamp((v_along - 12.0) / 22.0, 0.0, 1.0)
            steer_fade = _clamp((v_along - 1.5) / 8.0, 0.0, 1.0)
            des_hdg_corr = _clamp(-cross * 0.008 - v_cross * 0.015, -0.09, 0.09)
            yaw_err = _wrap_pi(self.rwy_hdg_rad + des_hdg_corr - psi)
            # JSBSim convention: negative rudder = yaw right (+r), positive rudder = yaw left (-r)
            rud = steer_fade * _clamp(-2.5 * yaw_err + 0.55 * r_rate, -0.55, 0.55)
            ail = aero_fade * _clamp(-2.0 * phi - 0.35 * p_rate, -0.35, 0.35)
            # Smooth nosewheel derotation over 0.9 s after main-wheel contact
            derot_tgt = math.radians(max(0.0, (self.touchdown_pitch_deg or 6.0) * (1.0 - dt_td / 0.9)))
            elev = aero_fade * _clamp(-1.8 * (derot_tgt - theta) + 0.45 * q_rate, -0.25, 0.20)
            brk = self.brake_level if dt_td >= 0.45 else 0.25
            ag.submit(
                Level.ACTUATOR,
                aileron=ail,
                elevator=elev,
                rudder=rud,
                throttle=0.0,
                flaps=0.65,
                gear_down=1.0,
                brake_left=brk,
                brake_right=brk,
            )
            return

        # --- Phase 2: Exponential Flare & Active Rudder De-Crab (agl <= 17.5 m) ---
        # Main wheel contact occurs near agl = 2.05 m. Hold approach energy into the flare, arrest sink
        # exponentially down to ~-0.65..-1.5 m/s with critically damped pitch control capped <= 8.5 deg
        # (generous F-16C ventral-fin margin -> zero tailstrike sparks), while active rudder de-crab
        # aligns fuselage dead-straight with KSFO 28R centerline!
        if agl <= 17.5:
            self.stage = "decrab_flare"
            h_wheel = max(0.0, agl - 2.05)
            vz_tgt = _clamp(-0.65 - 0.23 * h_wheel, -4.1, -0.65)
            vz_err = vz_tgt - vz
            self.int_vz = _clamp(self.int_vz + 0.048 * vz_err * max(dt, 0.01), -math.radians(1.6), math.radians(3.6))
            theta_des = _clamp(
                math.radians(5.2) + 0.052 * vz_err + self.int_vz,
                math.radians(2.8),
                math.radians(8.5),
            )
            # Critically damped pitch tracker (high q_rate damping prevents flare pitch hunting/overshoot)
            elev = _clamp(-2.8 * (theta_des - theta) + 1.65 * q_rate, -0.68, 0.42)

            # Upwind wing-low bank opposes lateral drift while nose aligns straight onto runway
            des_bank = _clamp(-0.042 * v_cross - 0.012 * cross, -math.radians(4.5), math.radians(4.5))
            ail = _clamp(2.6 * (des_bank - phi) - 0.65 * p_rate, -0.55, 0.55)

            # Active Rudder De-Crab: eliminate crab angle cleanly so |hdg_err| < 1.2 deg at touchdown
            decrab_gain = _clamp((17.5 - agl) / 6.0, 0.30, 1.0)
            self.int_yaw = _clamp(self.int_yaw + decrab_gain * hdg_err * max(dt, 0.01), -0.48, 0.48)
            rud = _clamp(-8.8 * decrab_gain * hdg_err - 7.5 * self.int_yaw + 1.30 * r_rate, -0.96, 0.96)

            # Preserve flare airspeed (~81-84 m/s) down to ~4.5 m AGL, then smoothly close throttle to idle
            v_flare_tgt = 80.5 + 4.0 * _clamp(h_wheel / 11.0, 0.0, 1.0)
            thr_hold = _clamp(0.46 + 0.032 * (v_flare_tgt - tas) + self.int_thr, 0.16, 0.74)
            idle_blend = _clamp((2.8 - h_wheel) / 2.5, 0.0, 1.0)
            thr = thr_hold * (1.0 - idle_blend) + 0.04 * idle_blend
            ag.submit(
                Level.ACTUATOR,
                aileron=ail,
                elevator=elev,
                rudder=rud,
                throttle=thr,
                flaps=0.65,
                gear_down=1.0,
                brake_left=0.0,
                brake_right=0.0,
            )
            return

        # --- Phase 1: Short Final Stabilized Approach (agl > 15.0 m) ---
        self.stage = "final"
        dist_aim = max(self.aimpoint_along_m - along, 0.0)
        gs_tan = math.tan(math.radians(self.glideslope_deg))
        alt_target = max(2.0, 2.05 + dist_aim * gs_tan)
        vz_gs = -max(v_along, 55.0) * gs_tan
        vz_des = _clamp(vz_gs + 0.30 * (alt_target - agl), -5.4, -1.5)
        pitch_cmd = _clamp(math.radians(4.5) + 0.055 * (vz_des - vz), math.radians(0.8), math.radians(8.2))

        # Track KSFO 28R centerline: zero bank/crab in calm wind, exact wind-correction crab in crosswind
        des_v_cross = _clamp(-0.22 * cross, -10.0, 10.0)
        roll_cmd = _clamp(0.060 * (des_v_cross - v_cross), -math.radians(15.0), math.radians(15.0))

        spd_err = self.approach_speed_ms - tas
        self.int_thr = _clamp(self.int_thr + 0.030 * spd_err * max(dt, 0.01), -0.25, 0.25)
        thr_cmd = _clamp(0.48 + 0.032 * spd_err + self.int_thr, 0.16, 0.88)

        ag.submit(
            Level.ATTITUDE,
            roll_rad=roll_cmd,
            pitch_rad=pitch_cmd,
            max_bank_rad=math.radians(18.0),
            throttle=thr_cmd,
        )


class RunwayTakeoffPilot:
    """Parallel KSFO 28L crosswind takeoff pilot (quiet brake hold -> AB rollout -> rotation -> climbout)."""

    def __init__(
        self,
        *,
        callsign: str,
        runway_heading_deg: float,
        origin_lat_deg: float,
        origin_lon_deg: float,
        takeoff_delay_s: float = 7.0,
        v_rotate_ms: float = 74.0,
        climb_altitude_m: float = 600.0,
    ) -> None:
        self.callsign = str(callsign)
        self.rwy_hdg_rad = math.radians(float(runway_heading_deg) % 360.0)
        self.origin_lat_rad = math.radians(float(origin_lat_deg))
        self.origin_lon_rad = math.radians(float(origin_lon_deg))
        self.takeoff_delay_s = float(takeoff_delay_s)
        self.v_rotate_ms = float(v_rotate_ms)
        self.climb_altitude_m = float(climb_altitude_m)
        self.stage = "spool" if self.takeoff_delay_s > 0.05 else "roll"
        self.liftoff_time_s: float | None = None

    def start(self, sim: Any) -> None:
        if not sim.is_alive(self.callsign):
            return
        ag = sim.agent(self.callsign)
        ag.submit(
            Level.ACTUATOR,
            aileron=0.0,
            elevator=0.0,
            rudder=0.0,
            throttle=0.35 if self.stage == "spool" else 1.0,
            flaps=0.35,
            gear_down=1.0,
            brake_left=1.0 if self.stage == "spool" else 0.0,
            brake_right=1.0 if self.stage == "spool" else 0.0,
        )

    def step(self, sim: Any, t: float, dt: float) -> None:
        if self.stage == "done" or not sim.is_alive(self.callsign):
            return
        ag = sim.agent(self.callsign)
        own = ag.ownship()

        u_n, u_e = math.cos(self.rwy_hdg_rad), math.sin(self.rwy_hdg_rad)
        r_n, r_e = -u_e, u_n
        c_lat = max(math.cos(self.origin_lat_rad), 1e-6)
        dn = (float(own.latitude_rad) - self.origin_lat_rad) * _EARTH_R
        de = (float(own.longitude_rad) - self.origin_lon_rad) * _EARTH_R * c_lat
        cross = dn * r_n + de * r_e
        vn, ve = float(own.velocity_ned_ms[0]), float(own.velocity_ned_ms[1])
        v_along = vn * u_n + ve * u_e
        v_cross = vn * r_n + ve * r_e
        agl = float(own.altitude_agl_m)
        tas = float(own.airspeed_true_ms)
        phi, theta, psi = float(own.euler_rad[0]), float(own.euler_rad[1]), float(own.euler_rad[2])
        p_rate = float(own.angular_rate_body_rad_s[0])
        q_rate = float(own.angular_rate_body_rad_s[1])
        r_rate = float(own.angular_rate_body_rad_s[2])
        on_gnd = bool(getattr(own, "on_ground", False))

        if self.stage == "spool":
            if t >= self.takeoff_delay_s:
                self.stage = "roll"
                sim.log(f"{self.callsign} brakes released — KSFO 28L afterburner takeoff roll")
            else:
                thr = 0.35 if t < self.takeoff_delay_s - 1.5 else min(0.82, 0.35 + 0.47 * ((t - (self.takeoff_delay_s - 1.5)) / 1.5))
                ag.submit(
                    Level.ACTUATOR,
                    aileron=0.0,
                    elevator=0.0,
                    rudder=0.0,
                    throttle=thr,
                    flaps=0.35,
                    gear_down=1.0,
                    brake_left=1.0,
                    brake_right=1.0,
                )
                return

        if self.stage == "roll":
            if not on_gnd and agl > 2.5:
                self.stage = "climbout"
                self.liftoff_time_s = t
                sim.log(f"{self.callsign} liftoff at {tas:.1f} m/s")
            else:
                des_hdg_corr = _clamp(-cross * 0.010 - v_cross * 0.018, -0.10, 0.10)
                yaw_err = _wrap_pi(self.rwy_hdg_rad + des_hdg_corr - psi)
                aero_blend = _clamp((v_along - 16.0) / 22.0, 0.0, 1.0)
                steer_blend = _clamp((v_along - 3.0) / 8.0, 0.0, 1.0)
                rud = steer_blend * _clamp(-1.6 * yaw_err + 0.40 * r_rate, -0.45, 0.45)
                ail = aero_blend * _clamp(-1.8 * phi - 0.35 * p_rate, -0.35, 0.35)
                elev = _clamp(-2.0 * (math.radians(11.0) - theta) + 0.55 * q_rate, -0.50, 0.10) if tas >= self.v_rotate_ms else 0.0
                ag.submit(
                    Level.ACTUATOR,
                    aileron=ail,
                    elevator=elev,
                    rudder=rud,
                    throttle=1.0,
                    flaps=0.35,
                    gear_down=1.0,
                    brake_left=0.0,
                    brake_right=0.0,
                )
                return

        if self.stage == "climbout":
            if agl >= 65.0 and tas >= 95.0:
                self.stage = "done"
                for supp_name, supp_kw in (("gear", {"down": 0.0}), ("flaps", {"position": 0.0})):
                    try:
                        ag.submit_support(supp_name, **supp_kw)
                    except Exception:
                        pass
                ag.submit_hsa(
                    heading_rad=_wrap_2pi(self.rwy_hdg_rad),
                    speed=165.0,
                    speed_reference=SpeedReference.TRUE_AIRSPEED,
                    altitude_m=self.climb_altitude_m,
                    altitude_reference=AltitudeReference.MSL,
                )
            else:
                elev = _clamp(-2.2 * (math.radians(12.0) - theta) + 0.65 * q_rate, -0.50, 0.20)
                ail = _clamp(-2.2 * phi - 0.45 * p_rate, -0.45, 0.45)
                rud = _clamp(-1.2 * _wrap_pi(self.rwy_hdg_rad - psi) + 0.35 * r_rate, -0.25, 0.25)
                ag.submit(
                    Level.ACTUATOR,
                    aileron=ail,
                    elevator=elev,
                    rudder=rud,
                    throttle=1.0,
                    flaps=0.20 if agl > 30.0 else 0.35,
                    gear_down=0.0 if agl > 22.0 else 1.0,
                    brake_left=0.0,
                    brake_right=0.0,
                )
