"""Recordings (docs/sdk/world.md): the .fsrec files a World writes with
``record_path``, read back frame by frame without copying, plus standard
Tacview ACMI 2.2 export."""
import math
from pathlib import Path

import numpy as np

from . import _native
from ._state import recorded_sample_dtype


def _sanitize_acmi_field(value):
    return str(value).replace("\r", " ").replace("\n", " ").replace("\\", "\\\\").replace(",", "\\,").replace("|", "\\|")


def _strip_type_prefix(type_name):
    s = str(type_name or "")
    for prefix in ("jsbsim:", "missile:", "weapon:"):
        if s.startswith(prefix):
            s = s[len(prefix):]
    return s


def _classify_acmi_type(type_name, callsign):
    t = str(type_name or "").lower()
    n = str(callsign or "").lower()
    if any(k in t for k in ("aim-", "aim9", "aim120", "aim7", "aim54", "pl-", "r-77", "r-73", "r-27", "r-37",
                            "agm-", "kh-", "mim-", "48n6", "40n6", "9m3", "hq-9", "meteor", "mica",
                            "iris-t", "python", "asraam", "missile", "harm", "aargm")) or any(
        k in n for k in ("aim-", "pl-", "r-77", "r-73", "agm-", "mim-", "missile", "msl")
    ):
        return "Weapon+Missile"
    if any(k in t for k in ("gbu-", "mk-", "mk82", "mk84", "jdam", "sdb", "fab-", "kab-", "bomb", "lgb")) or any(
        k in n for k in ("gbu-", "mk82", "mk84", "jdam", "bomb")
    ):
        return "Weapon+Bomb"
    if any(k in t for k in ("cvn", "carrier", "nimitz", "ford", "kuznetsov", "liaoning", "shandong", "fujian")) or any(
        k in n for k in ("cvn", "carrier", "nimitz", "ford", "liaoning", "shandong", "fujian")
    ):
        return "Sea+Watercraft+AircraftCarrier"
    if any(k in t for k in ("patriot", "s400", "s-400", "s300", "s-300", "buk", "tor", "pantsir", "sa-",
                            "sam_", "ewr", "radar_site", "ground", "launcher", "battery")) or any(
        k in n for k in ("patriot", "s400", "s-400", "sam-", "sam_", "ewr", "battery")
    ):
        return "Ground+AntiAircraft"
    if any(k in t for k in ("ah-64", "uh-60", "mh-60", "ch-47", "ka-52", "mi-28", "mi-8", "z-10", "z-20", "heli", "rotor")):
        return "Air+Rotorcraft"
    if any(k in t for k in ("mq-", "rq-", "wingloong", "ch-4", "ch-5", "gj-", "uav", "ucav", "drone")):
        return "Air+FixedWing+Unmanned"
    return "Air+FixedWing"


def _classify_acmi_color(callsign, type_name):
    n = str(callsign or "").lower()
    t = str(type_name or "").lower()
    if any(k in n for k in ("blue", "usn", "usaf", "uss", "cvn", "nimitz", "ford", "nato", "eagle", "viper", "raptor",
                            "hornet", "growler", "lightning", "hawkeye", "sentry", "stratotanker", "patriot")):
        return "Blue"
    if any(k in n for k in ("red", "pla", "plaf", "plan", "liaoning", "shandong", "fujian", "kuznetsov", "ruaf", "opfor",
                            "hostile", "flanker", "fulcrum", "felon", "dragon", "firebird", "s400", "s-400", "hq9", "hq-9")):
        return "Red"
    if any(k in t for k in ("f-15", "f15", "f-16", "f16", "f-18", "f18", "f-22", "f22", "f-35", "f35", "cvn", "nimitz", "ford",
                            "ea-18", "e-2", "e-3", "kc-135", "kc-46", "b-1", "b-2", "b-52", "aim-", "mim-", "gbu-")):
        return "Blue"
    if any(k in t for k in ("j-10", "j10", "j-11", "j11", "j-15", "j15", "j-16", "j16", "j-20", "j20", "j-35", "j35",
                            "su-27", "su27", "su-30", "su30", "su-35", "su35", "su-57", "su57", "mig-",
                            "liaoning", "shandong", "fujian", "kuznetsov",
                            "kj-", "y-20", "pl-", "r-77", "r-73", "r-27", "s400", "48n6")):
        return "Red"
    return "Green"


def _fmt_num(value, decimals):
    text = f"{float(value):.{decimals}f}"
    if "." in text:
        text = text.rstrip("0").rstrip(".")
    return "0" if text == "-0" else text


def _wrap_deg_360(deg):
    r = math.fmod(deg, 360.0)
    return r + 360.0 if r < 0.0 else r


def _wrap_deg_signed180(deg):
    r = math.fmod(deg + 180.0, 360.0)
    if r < 0.0:
        r += 360.0
    return r - 180.0


def _make_acmi_id(slot, row):
    low = int(row.get("id", 0)) or (int(slot) + 1)
    gen = int(row.get("generation", 0)) & 0xFFFF
    combined = (gen << 32) | low
    return combined or (int(slot) + 1)


def export_acmi(
    recording_or_path,
    output_path,
    *,
    reference_time_utc="2026-01-01T00:00:00Z",
    title=None,
    data_source="Super-DDCCSS-WWorld",
):
    """Export an ``fsim.Recording`` or ``.fsrec`` path (raw FSREC or FSZ1) to Tacview ACMI 2.2.

    Returns a summary dict with ``output_path``, ``frames_exported``, ``unique_objects``,
    and ``bytes_written``.
    """
    rec = recording_or_path if isinstance(recording_or_path, Recording) else Recording(recording_or_path)
    if rec.frame_count <= 0:
        raise ValueError("Cannot export an empty Recording to Tacview ACMI.")

    out_path = Path(output_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    title_str = title if title else (rec.world_name or "Super-DDCCSS-WWorld Replay")
    t0 = float(rec.frame_time(0))

    rad_to_deg = 180.0 / math.pi
    slots = {}
    unique_objects = 0
    lines = [
        "FileType=text/acmi/tacview",
        "FileVersion=2.2",
        f"0,ReferenceTime={_sanitize_acmi_field(reference_time_utc)}",
        f"0,DataSource={_sanitize_acmi_field(data_source)}",
        f"0,Title={_sanitize_acmi_field(title_str)}",
    ]

    for fi in range(rec.frame_count):
        sim_t = float(rec.frame_time(fi))
        frame_lines = []

        for ev in rec.events(fi):
            slot = int(ev["slot"])
            alive = bool(ev["alive"])
            next_id = _make_acmi_id(slot, ev)
            st = slots.get(slot)
            if st is not None and st["alive"] and st["born"] and (not alive or st["acmi_id"] != next_id):
                frame_lines.append(f"-{st['acmi_id']:X}")
                st["born"] = False
                st["last_pose"] = None
            if alive:
                callsign = str(ev.get("name") or f"v{slot}")
                vtype = _strip_type_prefix(ev.get("type") or "")
                is_new = st is None or (not st["alive"]) or st["acmi_id"] != next_id
                slots[slot] = {
                    "alive": True,
                    "born": False if is_new else st["born"],
                    "acmi_id": next_id,
                    "callsign": callsign,
                    "type": vtype,
                    "acmi_type": _classify_acmi_type(vtype, callsign),
                    "color": _classify_acmi_color(callsign, vtype),
                    "last_pose": None if is_new else st["last_pose"],
                }
            elif st is not None:
                st["alive"] = False
                st["last_pose"] = None

        samples = rec.samples(fi)
        for sample in samples:
            slot = int(sample["slot"])
            st = slots.get(slot)
            if st is None or not st["alive"]:
                continue
            state = sample["state"]
            lat_rad = float(state["latitude_rad"])
            lon_rad = float(state["longitude_rad"])
            alt_m = float(state["altitude_msl_m"])
            if not (math.isfinite(lat_rad) and math.isfinite(lon_rad) and math.isfinite(alt_m)):
                continue
            euler = state["euler_rad"]
            lon_deg = lon_rad * rad_to_deg
            lat_deg = lat_rad * rad_to_deg
            roll_deg = _wrap_deg_signed180(float(euler[0]) * rad_to_deg) if math.isfinite(float(euler[0])) else 0.0
            pitch_deg = max(-90.0, min(90.0, float(euler[1]) * rad_to_deg)) if math.isfinite(float(euler[1])) else 0.0
            yaw_deg = _wrap_deg_360(float(euler[2]) * rad_to_deg) if math.isfinite(float(euler[2])) else 0.0
            cur = (lon_deg, lat_deg, alt_m, roll_deg, pitch_deg, yaw_deg)

            if not st["born"]:
                st["born"] = True
                st["last_pose"] = list(cur)
                unique_objects += 1
                parts = [
                    f"{st['acmi_id']:X}",
                    "T=" + "|".join((
                        _fmt_num(lon_deg, 7),
                        _fmt_num(lat_deg, 7),
                        _fmt_num(alt_m, 2),
                        _fmt_num(roll_deg, 2),
                        _fmt_num(pitch_deg, 2),
                        _fmt_num(yaw_deg, 2),
                    )),
                    f"Type={st['acmi_type']}",
                    f"Color={st['color']}",
                ]
                if st["type"]:
                    parts.append(f"Name={_sanitize_acmi_field(st['type'])}")
                if st["callsign"]:
                    parts.append(f"CallSign={_sanitize_acmi_field(st['callsign'])}")
                frame_lines.append(",".join(parts))
            else:
                prev = st["last_pose"]
                chg_lon = prev is None or abs(cur[0] - prev[0]) >= 1e-7
                chg_lat = prev is None or abs(cur[1] - prev[1]) >= 1e-7
                chg_alt = prev is None or abs(cur[2] - prev[2]) >= 0.05
                chg_roll = prev is None or abs(_wrap_deg_signed180(cur[3] - prev[3])) >= 0.05
                chg_pitch = prev is None or abs(cur[4] - prev[4]) >= 0.05
                chg_yaw = prev is None or abs(_wrap_deg_signed180(cur[5] - prev[5])) >= 0.05
                if chg_lon or chg_lat or chg_alt or chg_roll or chg_pitch or chg_yaw:
                    if prev is None:
                        prev = list(cur)
                        st["last_pose"] = prev
                    c_lon = _fmt_num(cur[0], 7) if chg_lon else ""
                    c_lat = _fmt_num(cur[1], 7) if chg_lat else ""
                    c_alt = _fmt_num(cur[2], 2) if chg_alt else ""
                    if chg_lon:
                        prev[0] = cur[0]
                    if chg_lat:
                        prev[1] = cur[1]
                    if chg_alt:
                        prev[2] = cur[2]
                    if chg_roll or chg_pitch or chg_yaw:
                        c_roll = _fmt_num(cur[3], 2) if chg_roll else ""
                        c_pitch = _fmt_num(cur[4], 2) if chg_pitch else ""
                        c_yaw = _fmt_num(cur[5], 2) if chg_yaw else ""
                        if chg_roll:
                            prev[3] = cur[3]
                        if chg_pitch:
                            prev[4] = cur[4]
                        if chg_yaw:
                            prev[5] = cur[5]
                        t_val = f"{c_lon}|{c_lat}|{c_alt}|{c_roll}|{c_pitch}|{c_yaw}"
                    else:
                        t_val = f"{c_lon}|{c_lat}|{c_alt}"
                    frame_lines.append(f"{st['acmi_id']:X},T={t_val}")

        if frame_lines:
            lines.append(f"#{max(0.0, sim_t - t0):.3f}")
            lines.extend(frame_lines)

    payload = "\n".join(lines) + "\n"
    out_path.write_text(payload, encoding="utf-8")
    return {
        "output_path": str(out_path),
        "frames_exported": rec.frame_count,
        "unique_objects": unique_objects,
        "bytes_written": len(payload.encode("utf-8")),
    }


class Recording:
    """``Recording(path)``: frames of samples (one per live vehicle: slot, state,
    control inputs) and vehicle events (created, removed, renamed)."""

    def __init__(self, path):
        self._h = _native.Recording(str(path))
        info = self._h.info()
        self.frame_count = info["frame_count"]
        self.world_name = info["world_name"]
        self.dt = info["dt"]
        self.frame_skip = info["frame_skip"]

    def __len__(self):
        return self.frame_count

    def frame_time(self, frame):
        """Simulation seconds of a frame."""
        return self._h.frame_time(frame)

    def samples(self, frame):
        """The frame's samples as a structured array (fsim.recorded_sample_dtype)
        viewing the recording's memory: ``s["state"]["altitude_msl_m"]``."""
        return np.frombuffer(self._h.samples(frame), dtype=recorded_sample_dtype)

    def events(self, frame):
        """Vehicle events of a frame, as dicts."""
        return self._h.events(frame)

    def export_acmi(self, output_path, *, reference_time_utc="2026-01-01T00:00:00Z", title=None, data_source="Super-DDCCSS-WWorld"):
        """Export this recording directly to a Tacview ACMI 2.2 file."""
        return export_acmi(
            self,
            output_path,
            reference_time_utc=reference_time_utc,
            title=title,
            data_source=data_source,
        )

    def __iter__(self):
        """(time, samples) for every frame."""
        for f in range(self.frame_count):
            yield self.frame_time(f), self.samples(f)
