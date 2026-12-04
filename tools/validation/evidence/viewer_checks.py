"""Fail-closed Viewer diagnostic evidence verifiers (HC-47, HC-52).

Enforces strict typed required fields, fail-closed OS probe parsing (unknown results are never
accepted as passing absent states), strict reconnect event-order checks, and exact 7-frame
resize size/client-match/spread validation.
"""

from __future__ import annotations

import csv
import io
import math
import re
from typing import Any


def _is_strict_int(val: Any) -> bool:
    return isinstance(val, int) and not isinstance(val, bool)


def _is_strict_number(val: Any) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(val)


def require_int(record: dict, key: str, failures: list[str]) -> int | None:
    if key not in record or record[key] is None:
        failures.append(f"missing-or-null:{key}")
        return None
    val = record[key]
    if not _is_strict_int(val):
        failures.append(f"invalid-type-int:{key}")
        return None
    return val


def require_bool(record: dict, key: str, failures: list[str]) -> bool | None:
    if key not in record or record[key] is None:
        failures.append(f"missing-or-null:{key}")
        return None
    val = record[key]
    if not isinstance(val, bool):
        failures.append(f"invalid-type-bool:{key}")
        return None
    return val


def require_str(record: dict, key: str, failures: list[str]) -> str | None:
    if key not in record or record[key] is None:
        failures.append(f"missing-or-null:{key}")
        return None
    val = record[key]
    if not isinstance(val, str) or not val.strip():
        failures.append(f"invalid-type-str:{key}")
        return None
    return val


def require_int_list(record: dict, key: str, failures: list[str]) -> list[int] | None:
    if key not in record or record[key] is None:
        failures.append(f"missing-or-null:{key}")
        return None
    val = record[key]
    if not isinstance(val, list) or not all(_is_strict_int(x) for x in val):
        failures.append(f"invalid-type-int-list:{key}")
        return None
    return val


def require_uint32_nonzero(record: dict, key: str, failures: list[str]) -> int | None:
    val = require_int(record, key, failures)
    if val is None:
        return None
    if val <= 0 or val > 0xFFFFFFFF:
        failures.append(f"out-of-range-uint32:{key}")
        return None
    return val


def require_size_pair(val: Any, label: str, failures: list[str]) -> tuple[int, int] | None:
    if not isinstance(val, (list, tuple)) or len(val) != 2:
        failures.append(f"invalid-size-pair:{label}")
        return None
    w, h = val[0], val[1]
    if not (_is_strict_int(w) and _is_strict_int(h)) or w <= 0 or h <= 0:
        failures.append(f"invalid-size-values:{label}")
        return None
    return (w, h)


def parse_tasklist(returncode: int, stdout: str, image_name: str) -> list[int] | None:
    """Parse `tasklist /FI "IMAGENAME eq <name>" /FO CSV /NH` fail-closed.

    Returns None (unknown) on non-zero returncode or unparseable output so probe failure is
    NEVER mistaken for "no running processes".
    """
    if not _is_strict_int(returncode) or returncode != 0 or not isinstance(stdout, str):
        return None
    text = stdout.strip()
    if not text:
        return None
    if text.startswith("INFO: No tasks are running"):
        return []
    pids: list[int] = []
    reader = csv.reader(io.StringIO(text))
    for row in reader:
        if len(row) < 2:
            return None
        if row[0].strip().casefold() != image_name.casefold():
            return None
        try:
            pid = int(row[1].strip())
        except ValueError:
            return None
        if pid <= 0:
            return None
        pids.append(pid)
    return pids


def classify_segment_probe(exists: bool | None, error_code: int | None) -> bool | None:
    """Interpret a Win32 OpenFileMapping/shm probe fail-closed.

    Returns:
      True  - segment definitely exists
      False - segment explicitly reported not found (ERROR_FILE_NOT_FOUND == 2)
      None  - probe failed or returned any other error code (never accepted as released!)
    """
    if exists is True:
        return True
    if exists is False and error_code == 2:
        return False
    return None


def verify_demo_capture(record: dict, *, expected_size: tuple[int, int] = (3840, 2160)) -> list[str]:
    """Validate a standalone `--demo` capture record fail-closed (HC-47)."""
    failures: list[str] = []
    if not isinstance(record, dict):
        return ["record-not-dict"]

    exit_code = require_int(record, "viewer_exit_code", failures)
    viewer_pid = require_int(record, "viewer_pid", failures)
    world = require_str(record, "demo_world", failures)
    pubs_before = require_int_list(record, "publishers_before", failures)
    pubs_after = require_int_list(record, "publishers_after", failures)
    world_seg = require_bool(record, "world_segment_exists_after", failures)
    ctrl_seg = require_bool(record, "control_segment_exists_after", failures)
    frame_logged = require_bool(record, "frame_log_present", failures)

    if exit_code is not None and exit_code != 0:
        failures.append(f"nonzero-viewer-exit:{exit_code}")
    if viewer_pid is not None and viewer_pid <= 0:
        failures.append("invalid-viewer-pid")
    if world is not None and viewer_pid is not None and world != f"demo-{viewer_pid}":
        failures.append(f"demo-world-mismatch:{world}")
    if pubs_before is not None and len(pubs_before) != 0:
        failures.append("stray-publishers-before")
    if pubs_after is not None and len(pubs_after) != 0:
        failures.append("stray-publishers-after")
    if world_seg is True:
        failures.append("world-segment-leaked")
    if ctrl_seg is True:
        failures.append("control-segment-leaked")
    if frame_logged is False:
        failures.append("missing-frame-log")

    if "frame_size" not in record or record["frame_size"] is None:
        failures.append("missing-or-null:frame_size")
    else:
        pair = require_size_pair(record["frame_size"], "frame_size", failures)
        if pair is not None and pair != expected_size:
            failures.append(f"unexpected-frame-size:{pair}")

    return failures


def order_failures(events: list[str]) -> list[str]:
    """Enforce reconnect event sequence: attach -> frames -> one replacement -> reattach -> frames."""
    failures: list[str] = []
    if not isinstance(events, list) or not all(isinstance(e, str) for e in events):
        return ["invalid-events-list"]

    # State machine:
    # 0: initial -> expect "attach"
    # 1: attached phase 1 -> expect >=1 "frame", then "replace"
    # 2: saw frame in phase 1 -> allow "frame" or single "replace"
    # 3: saw "replace" -> MUST see "reattach" before any "frame"
    # 4: reattached phase 2 -> expect >=1 "frame"
    # 5: saw frame in phase 2 -> allow more "frame" only
    state = 0
    replacements = 0
    for idx, ev in enumerate(events):
        if ev == "attach":
            if state == 0:
                state = 1
            elif state == 3:
                state = 4
            else:
                failures.append(f"unexpected-attach-at:{idx}")
        elif ev == "frame":
            if state == 1:
                state = 2
            elif state == 2:
                pass
            elif state == 4:
                state = 5
            elif state == 5:
                pass
            else:
                failures.append(f"frame-before-attach-or-reattach-at:{idx}")
        elif ev == "replace":
            replacements += 1
            if state == 2 and replacements == 1:
                state = 3
            else:
                failures.append(f"invalid-replace-at:{idx}")
        else:
            failures.append(f"unknown-event:{ev}")

    if replacements != 1:
        failures.append(f"replacement-count:{replacements}")
    if state != 5:
        failures.append(f"incomplete-sequence:state={state}")
    return failures


def verify_reconnect_check(
    record: dict,
    *,
    expected_size: tuple[int, int] = (3840, 2160),
    min_frames_per_phase: int = 8,
) -> list[str]:
    """Validate a same-name World replacement reconnect check fail-closed (HC-47)."""
    failures: list[str] = []
    if not isinstance(record, dict):
        return ["record-not-dict"]

    exit_code = require_int(record, "viewer_exit_code", failures)
    seg_after = require_bool(record, "segment_exists_after", failures)
    if exit_code is not None and exit_code != 0:
        failures.append(f"nonzero-viewer-exit:{exit_code}")
    if seg_after is True:
        failures.append("segment-leaked")

    incarnations: list[int] = []
    for phase_key in ("phase_old", "phase_new"):
        phase = record.get(phase_key)
        if not isinstance(phase, dict):
            failures.append(f"missing-or-invalid:{phase_key}")
            continue
        require_str(phase, "vehicle", failures)
        steps = require_int(phase, "steps", failures)
        if steps is not None and steps <= 0:
            failures.append(f"nonpositive-steps:{phase_key}")
        inc = require_uint32_nonzero(phase, "incarnation", failures)
        if inc is not None:
            incarnations.append(inc)
        frames = phase.get("frame_sizes")
        if not isinstance(frames, list) or len(frames) < min_frames_per_phase:
            failures.append(f"insufficient-frames:{phase_key}")
        else:
            for i, sz in enumerate(frames):
                pair = require_size_pair(sz, f"{phase_key}.frame_sizes[{i}]", failures)
                if pair is not None and pair != expected_size:
                    failures.append(f"unexpected-frame-size:{phase_key}[{i}]")

    if len(incarnations) == 2 and incarnations[0] == incarnations[1]:
        failures.append("incarnations-not-distinct")

    if "events" not in record or record["events"] is None:
        failures.append("missing-or-null:events")
    else:
        failures.extend(order_failures(record["events"]))

    return failures


def verify_resize_capture(record: dict, *, expected_count: int = 7, min_spread: float = 1.0) -> list[str]:
    """Validate windowed resize/minimize/maximize/restore evidence fail-closed (HC-52)."""
    failures: list[str] = []
    if not isinstance(record, dict):
        return ["record-not-dict"]

    exit_code = require_int(record, "viewer_exit_code", failures)
    if exit_code is not None and exit_code != 0:
        failures.append(f"nonzero-viewer-exit:{exit_code}")

    t0 = record.get("sim_time_before")
    t1 = record.get("sim_time_after")
    if not _is_strict_number(t0) or not _is_strict_number(t1):
        failures.append("invalid-sim-times")
    elif t1 <= t0:
        failures.append("sim-time-did-not-advance")

    frame_sizes = record.get("frame_sizes")
    client_sizes = record.get("client_sizes")
    spreads = record.get("spreads")

    if not isinstance(frame_sizes, list):
        failures.append("missing-or-invalid:frame_sizes")
    elif len(frame_sizes) != expected_count:
        failures.append(f"frame-sizes-count:{len(frame_sizes)}!={expected_count}")
    if not isinstance(client_sizes, list):
        failures.append("missing-or-invalid:client_sizes")
    elif len(client_sizes) != expected_count:
        failures.append(f"client-sizes-count:{len(client_sizes)}!={expected_count}")
    if not isinstance(spreads, list):
        failures.append("missing-or-invalid:spreads")
    elif len(spreads) != expected_count:
        failures.append(f"spreads-count:{len(spreads)}!={expected_count}")

    if (
        isinstance(frame_sizes, list)
        and isinstance(client_sizes, list)
        and len(frame_sizes) == expected_count
        and len(client_sizes) == expected_count
    ):
        for i in range(expected_count):
            fs = require_size_pair(frame_sizes[i], f"frame_sizes[{i}]", failures)
            cs = require_size_pair(client_sizes[i], f"client_sizes[{i}]", failures)
            if fs is not None and cs is not None and fs != cs:
                failures.append(f"client-size-mismatch[{i}]:{fs}!={cs}")

    if isinstance(spreads, list) and len(spreads) == expected_count:
        for i, sp in enumerate(spreads):
            if not _is_strict_number(sp):
                failures.append(f"invalid-spread[{i}]")
            elif sp < min_spread:
                failures.append(f"blank-or-flat-frame[{i}]:{sp}")

    return failures
