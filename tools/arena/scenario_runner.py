#!/usr/bin/env python3
"""Live real-time Python scenario execution process for `flightsim-viewer.exe`, MCP, and CLI.

Executes any first-class Live Scenario project (`scenarios/<id>/main.py` or legacy
`scenarios/<id>/scenario.py`), prepending the project directory to `sys.path` for multi-file
imports, publishing a real 60 Hz IPC World (`ipc::WorldRegistry`, including empty 0-entity
full-Earth worlds) with live interactive control (`pause`, `resume`, `step`, `inject_command`,
`set_environment`, `focus`, `stop`) and optional strict child replay recording inside
`scenarios/<id>/runs/<run_id>.fsrec`.

Examples::

    python -B tools/arena/scenario_runner.py plan_carrier_group --ipc-name live-plan --realtime
    python -B tools/arena/scenario_runner.py usn_dual_carriers --seed 42 --record --duration 20
    python -B tools/arena/scenario_runner.py bvr_awacs_combat --control-port 19545 --status-file status.json
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import queue
import signal
import socket
import sys
import threading
import time
from typing import Any


def _arm_win32_realtime_scheduling() -> tuple[Any, bool]:
    """Opt out of Windows 11 EcoQoS/timer-coalescing throttling and enable 1 ms timer resolution."""
    if sys.platform != "win32":
        return (None, False)
    winmm = None
    armed = False
    try:
        import ctypes

        class _PowerThrottlingState(ctypes.Structure):
            _fields_ = [
                ("Version", ctypes.c_ulong),
                ("ControlMask", ctypes.c_ulong),
                ("StateMask", ctypes.c_ulong),
            ]

        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        k32.GetCurrentProcess.restype = ctypes.c_void_p
        k32.GetCurrentThread.restype = ctypes.c_void_p
        k32.SetProcessInformation.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_ulong]
        k32.SetProcessInformation.restype = ctypes.c_int
        k32.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        k32.SetPriorityClass.restype = ctypes.c_int
        k32.SetThreadInformation.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p, ctypes.c_ulong]
        k32.SetThreadInformation.restype = ctypes.c_int
        cur = k32.GetCurrentProcess()
        # Disable EXECUTION_SPEED (EcoQoS) and IGNORE_TIMER_RESOLUTION throttling
        state = _PowerThrottlingState(1, 0x1 | 0x4, 0)
        if not k32.SetProcessInformation(cur, 4, ctypes.byref(state), ctypes.sizeof(state)):
            state = _PowerThrottlingState(1, 0x1, 0)
            k32.SetProcessInformation(cur, 4, ctypes.byref(state), ctypes.sizeof(state))
        # Also opt the simulation main thread out of ThreadPowerThrottling (EXECUTION_SPEED)
        t_state = _PowerThrottlingState(1, 0x1, 0)
        k32.SetThreadInformation(k32.GetCurrentThread(), 1, ctypes.byref(t_state), ctypes.sizeof(t_state))
        # Ensure ABOVE_NORMAL_PRIORITY_CLASS (0x8000) so fullscreen GPU viewer cannot starve physics
        k32.SetPriorityClass(cur, 0x00008000)
        winmm = ctypes.WinDLL("winmm")
        winmm.timeBeginPeriod.argtypes = [ctypes.c_uint]
        winmm.timeBeginPeriod.restype = ctypes.c_uint
        winmm.timeEndPeriod.argtypes = [ctypes.c_uint]
        winmm.timeEndPeriod.restype = ctypes.c_uint
        if winmm.timeBeginPeriod(1) == 0:
            armed = True
    except Exception:
        pass
    return (winmm, armed)


def _disarm_win32_realtime_scheduling(token: tuple[Any, bool]) -> None:
    winmm, armed = token
    if armed and winmm is not None:
        try:
            winmm.timeEndPeriod(1)
        except Exception:
            pass


def _repo_root() -> Path:
    return Path(__file__).resolve().parent.parent.parent


def _configure_python_sdk_path(extra_path: str | None) -> None:
    candidates: list[Path] = []
    if extra_path:
        candidates.append(Path(extra_path).resolve())
    env_dir = os.environ.get("FSIM_PYTHON_DIR")
    if env_dir:
        candidates.append(Path(env_dir).resolve())
    root = _repo_root()
    candidates.extend([
        root / "python",
        root / "build" / "ucrt64-release" / "python",
        root / "build" / "ucrt64-headless" / "python",
    ])
    for cand in candidates:
        if (cand / "fsim" / "_native.pyd").is_file():
            cand_str = str(cand)
            if cand_str in sys.path:
                sys.path.remove(cand_str)
            sys.path.insert(0, cand_str)
            bin_dir = cand / "fsim" / "bin"
            build_bin = cand.parent / "bin"
            if bin_dir.is_dir() and (bin_dir / "libfsim.dll").is_file():
                if not os.environ.get("FSIM_DLL_DIR"):
                    os.environ["FSIM_DLL_DIR"] = str(bin_dir)
            elif build_bin.is_dir() and (build_bin / "libfsim.dll").is_file() and not os.environ.get("FSIM_DLL_DIR"):
                os.environ["FSIM_DLL_DIR"] = str(build_bin)
            break

    repo_py = root / "python"
    if repo_py.is_dir() and str(repo_py) not in sys.path:
        sys.path.append(str(repo_py))


def _atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    os.replace(tmp, path)


class _ControlFilePoller:
    """Polls a live control file supporting both append-only JSONL and atomic single-JSON overwrite."""

    def __init__(self, path: Path):
        self.path = path
        self._offset = 0
        self._last_mtime_ns = 0
        self._last_seq: int | None = None

    def poll(self) -> list[dict[str, Any]]:
        if not self.path.is_file():
            return []
        try:
            st = self.path.stat()
        except OSError:
            return []
        if st.st_size == 0:
            self._offset = 0
            return []

        commands: list[dict[str, Any]] = []
        try:
            raw = self.path.read_bytes()
        except OSError:
            return []

        # If file shrank or was atomically rewritten with a single JSON object carrying `seq`
        if len(raw) < self._offset or (st.st_mtime_ns != self._last_mtime_ns and len(raw) == self._offset):
            self._offset = 0

        chunk = raw[self._offset:]
        self._offset = len(raw)
        self._last_mtime_ns = st.st_mtime_ns
        if not chunk:
            return []

        text = chunk.decode("utf-8", errors="replace").strip()
        if not text:
            return []

        # Try single JSON object first (e.g., atomic overwrite mode)
        if text.startswith("{") and "\n" not in text:
            try:
                obj = json.loads(text)
                if isinstance(obj, dict):
                    seq = obj.get("seq")
                    if seq is not None:
                        if self._last_seq is not None and int(seq) <= self._last_seq:
                            return []
                        self._last_seq = int(seq)
                    return [obj]
            except ValueError:
                pass

        for line in text.splitlines():
            line = line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line)
                if isinstance(obj, dict):
                    seq = obj.get("seq")
                    if seq is not None:
                        if self._last_seq is not None and int(seq) <= self._last_seq:
                            continue
                        self._last_seq = int(seq)
                    commands.append(obj)
            except ValueError:
                continue
        return commands


class _TcpControlServer:
    """Lightweight loopback TCP JSON-line server (`127.0.0.1:<port>`) for low-latency live commands."""

    def __init__(self, port: int, cmd_queue: queue.Queue[tuple[dict[str, Any], queue.Queue[dict[str, Any]] | None]]):
        self._queue = cmd_queue
        self._stop_event = threading.Event()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("127.0.0.1", int(port)))
        self._sock.listen(8)
        self._sock.settimeout(0.15)
        self.port = int(self._sock.getsockname()[1])
        self._thread = threading.Thread(target=self._serve, name="fsim-live-ctrl", daemon=True)
        self._thread.start()

    def _serve(self) -> None:
        while not self._stop_event.is_set():
            try:
                conn, _addr = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(target=self._handle_client, args=(conn,), daemon=True).start()

    def _handle_client(self, conn: socket.socket) -> None:
        with conn:
            conn.settimeout(5.0)
            buf = b""
            while not self._stop_event.is_set():
                try:
                    data = conn.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not data:
                    break
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    raw = line.decode("utf-8", errors="replace").strip()
                    if not raw:
                        continue
                    try:
                        payload = json.loads(raw)
                        if not isinstance(payload, dict):
                            reply = {"ok": False, "error": "expected JSON object"}
                        else:
                            reply_q: queue.Queue[dict[str, Any]] = queue.Queue(maxsize=1)
                            self._queue.put((payload, reply_q))
                            try:
                                reply = reply_q.get(timeout=5.0)
                            except queue.Empty:
                                reply = {"ok": False, "error": "runner command timeout"}
                    except ValueError as exc:
                        reply = {"ok": False, "error": f"invalid JSON: {exc}"}
                    try:
                        conn.sendall((json.dumps(reply, ensure_ascii=False) + "\n").encode("utf-8"))
                    except OSError:
                        return

    def close(self) -> None:
        self._stop_event.set()
        try:
            self._sock.close()
        except OSError:
            pass
        self._thread.join(timeout=1.0)


def _build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="scenario_runner",
        description="Live real-time Python scenario runner with 60 Hz IPC publication and child run recording.",
    )
    p.add_argument("scenario", help="Live scenario ID (e.g. plan_carrier_group), project dir, or entry script (main.py / scenario.py)")
    p.add_argument("--scenarios-dir", default=None, help="Root scenarios directory (default: <repo>/scenarios)")
    p.add_argument("--ipc-name", "--world", dest="ipc_name", default=None, help="Published IPC world name in WorldRegistry")
    p.add_argument("--no-publish", action="store_true", help="Disable live IPC shared-memory publication")
    p.add_argument("--seed", type=int, default=None, help="Deterministic RNG seed (omit or < 0 for fresh random seed)")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--realtime", action="store_true", help="Pace simulation at 1x wall-clock speed (default when publishing)")
    mode.add_argument("--fast", action="store_true", help="Run as fast as CPU allows without 1x pacing")
    p.add_argument("--duration", type=float, default=None, help="Optional maximum simulation duration in seconds")
    p.add_argument("--max-steps", type=int, default=None, help="Optional maximum world step count")
    p.add_argument("--record", action="store_true", help="Record child replay strictly under scenarios/<id>/runs/")
    p.add_argument("--record-run", default=None, help="Explicit child replay path strictly inside scenarios/<id>/runs/<run_id>.fsrec")
    p.add_argument("--record-interval", type=float, default=0.05, help="Recording sample interval in seconds (default 0.05)")
    p.add_argument("--live-carriers", default=None, help="Path to atomic fsim.carriers.v1 JSON polled by Viewer")
    p.add_argument("--control-file", default=None, help="JSON/JSONL control inbox file polled every tick")
    p.add_argument("--control-port", type=int, default=None, help="Loopback TCP JSON-line control port (0 = auto-assign)")
    p.add_argument("--status-file", default=None, help="Atomic JSON runtime status snapshot file")
    p.add_argument("--python-path", default=None, help="Staged build/*/python path containing fsim._native")
    p.add_argument("--weather", default=None, help="Optional weather preset override")
    p.add_argument("--dt", type=float, default=1.0 / 120.0, help="FDM integration step in seconds (default 1/120)")
    p.add_argument("--frame-skip", type=int, default=2, help="FDM substeps per world step (default 2 -> 60 Hz)")
    p.add_argument("--step-batch", type=int, default=1, help="World steps per runner loop iteration (default 1 -> 60 Hz pacing)")
    p.add_argument("--terrain", action="store_true", help="Enable terrain elevation tiles")
    p.add_argument("--json", action="store_true", help="Print final structured run summary as JSON on stdout")
    return p


def main(argv: list[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)
    _configure_python_sdk_path(args.python_path)

    import importlib.util  # noqa: E402
    import fsim  # noqa: E402
    repo_fsim = _repo_root() / "python" / "fsim"
    if repo_fsim.is_dir():
        pkg_path = getattr(fsim, "__path__", None)
        if isinstance(pkg_path, list):
            repo_fsim_str = str(repo_fsim)
            if repo_fsim_str in pkg_path:
                pkg_path.remove(repo_fsim_str)
            pkg_path.insert(0, repo_fsim_str)
        repo_ls = (repo_fsim / "live_scenario.py").resolve()
        stale_ls = sys.modules.get("fsim.live_scenario")
        if repo_ls.is_file() and (
            stale_ls is None or Path(getattr(stale_ls, "__file__", "")).resolve() != repo_ls
        ):
            spec = importlib.util.spec_from_file_location("fsim.live_scenario", str(repo_ls))
            if spec is not None and spec.loader is not None:
                mod = importlib.util.module_from_spec(spec)
                sys.modules["fsim.live_scenario"] = mod
                spec.loader.exec_module(mod)
                setattr(fsim, "live_scenario", mod)

    from fsim.live_scenario import LiveSimulation, ScenarioStore  # noqa: E402

    store = ScenarioStore(args.scenarios_dir)
    try:
        scenario_id, script_path = store.resolve_scenario_script(args.scenario)
    except Exception as exc:
        print(f"scenario_runner error: {exc}", file=sys.stderr)
        return 2

    # Ensure multi-file project submodules (e.g. `from carriers.fleet import ...`) resolve reliably
    project_dir_str = str(script_path.resolve().parent)
    while project_dir_str in sys.path:
        sys.path.remove(project_dir_str)
    sys.path.insert(0, project_dir_str)

    publish = not bool(args.no_publish)
    realtime = bool(args.realtime) or (publish and not bool(args.fast))

    # Determine seed upfront so auto-allocated child run filenames carry the exact seed
    seed = args.seed
    if seed is None or int(seed) < 0:
        import secrets
        seed = secrets.randbelow(0x7FFFFFFF) + 1
    else:
        seed = int(seed)

    # Resolve & validate child recording path (NEVER allow orphan replays outside scenarios/<id>/runs/)
    record_path: Path | None = None
    if args.record_run:
        try:
            record_path = store.validate_child_run_path(scenario_id, args.record_run)
        except Exception as exc:
            print(f"scenario_runner error: {exc}", file=sys.stderr)
            return 2
    elif args.record:
        record_path = store.allocate_run_path(scenario_id, seed=seed)

    stop_requested = False

    def _handle_signal(_signum: int, _frame: Any) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _handle_signal)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _handle_signal)

    cmd_queue: queue.Queue[tuple[dict[str, Any], queue.Queue[dict[str, Any]] | None]] = queue.Queue()
    tcp_server: _TcpControlServer | None = None
    if args.control_port is not None:
        tcp_server = _TcpControlServer(args.control_port, cmd_queue)

    file_poller = _ControlFilePoller(Path(args.control_file)) if args.control_file else None
    ack_path = Path(str(args.control_file) + ".ack.json") if args.control_file else None
    status_path = Path(args.status_file) if args.status_file else None

    sim = LiveSimulation.from_script(
        script_path,
        scenarios_dir=store.root,
        seed=seed,
        ipc_name=args.ipc_name,
        publish=publish,
        publish_interval_s=1.0 / 60.0,
        record_path=record_path,
        record_interval_s=args.record_interval,
        live_carriers_path=args.live_carriers,
        weather_override=args.weather or None,
        dt=args.dt,
        frame_skip=args.frame_skip,
        terrain=True,
        auto_start=False,
    )

    paused = False
    pending_manual_steps = 0
    steps_done = 0
    wall_start = time.perf_counter()
    pace_wall_anchor = wall_start
    pace_sim_anchor = 0.0
    last_status_write = 0.0
    command_history: list[dict[str, Any]] = []
    final_summary: dict[str, Any] = {}

    win_sched_token = _arm_win32_realtime_scheduling() if realtime else (None, False)

    def _write_status(*, state: str = "running") -> None:
        nonlocal last_status_write
        if status_path is None:
            return
        st = sim.status()
        st.update(
            {
                "state": state,
                "pid": os.getpid(),
                "paused": paused,
                "realtime": realtime,
                "steps_executed": steps_done,
                "control_port": tcp_server.port if tcp_server else None,
                "live_carriers_path": args.live_carriers,
                "wall_seconds": round(time.perf_counter() - wall_start, 3),
            }
        )
        try:
            _atomic_write_json(status_path, st)
            last_status_write = time.perf_counter()
        except OSError:
            pass

    def _process_command(payload: dict[str, Any]) -> dict[str, Any]:
        nonlocal paused, pending_manual_steps, stop_requested, pace_wall_anchor, pace_sim_anchor
        raw_cmd = str(payload.get("cmd") or payload.get("command") or "").strip().lower()

        if raw_cmd == "status":
            st = sim.status()
            st["ok"] = True
            st["paused"] = paused
            st["steps_executed"] = steps_done
            st["control_port"] = tcp_server.port if tcp_server else None
            return st

        if raw_cmd == "pause":
            paused = True
            sim.log("simulation paused")
            _write_status(state="paused")
            return {"ok": True, "paused": True, "sim_time": sim.time}

        if raw_cmd == "resume":
            paused = False
            pace_wall_anchor = time.perf_counter()
            pace_sim_anchor = sim.time
            sim.log("simulation resumed")
            _write_status(state="running")
            return {"ok": True, "paused": False, "sim_time": sim.time}

        if raw_cmd == "step":
            n = max(1, int(payload.get("steps", 1)))
            if paused:
                pending_manual_steps += n
            else:
                sim.step(n, return_status=False)
            return {"ok": True, "queued_steps": n, "paused": paused, "sim_time": sim.time}

        if raw_cmd == "stop":
            stop_requested = True
            sim.stop("stopped_by_control")
            return {"ok": True, "stopping": True, "sim_time": sim.time}

        if raw_cmd == "inject_command":
            sub = {
                "entity": payload.get("entity") or payload.get("callsign") or "",
                "command": payload.get("action") or payload.get("sub_command") or payload.get("target_cmd") or payload.get("command") or "",
                "params": payload.get("params") if isinstance(payload.get("params"), dict) else {},
            }
            # Allow {"cmd": "inject_command", "entity": "...", "command": "launch", "params": {...}}
            if not sub["command"] and "name" in payload:
                sub["command"] = payload["name"]
            res = sim.handle_command(sub)
            return res

        return sim.handle_command(payload)

    try:
        sim.start()
        pace_wall_anchor = time.perf_counter()
        pace_sim_anchor = sim.time
        _write_status(state="running")

        if not args.json:
            ctrl_note = f" ctrl_port={tcp_server.port}" if tcp_server else ""
            rec_note = f" record={record_path}" if record_path else ""
            st0 = sim.status()
            globe_note = " empty_globe=True" if st0.get("empty_globe") else ""
            print(
                f"[live-scenario] id={scenario_id} entry={script_path.name} ipc={sim.ipc_name} seed={sim.seed} "
                f"realtime={realtime}{globe_note}{ctrl_note}{rec_note}",
                flush=True,
            )

        step_s = max(1e-4, sim.step_seconds)
        batch = max(1, int(args.step_batch))
        if args.max_steps is not None:
            max_steps: int | None = max(1, int(args.max_steps))
        elif args.duration is not None:
            max_steps = max(1, int(round(float(args.duration) / step_s)))
        elif not realtime:
            max_steps = max(1, int(round(float(sim.meta.get("duration_s", 240.0)) / step_s)))
        else:
            max_steps = None  # Continuous live real-time calculation until stopped

        while not stop_requested and not sim.stop_requested:
            # 1. Drain control file commands
            if file_poller is not None:
                for fcmd in file_poller.poll():
                    ack = _process_command(fcmd)
                    command_history.append({"input": fcmd, "result": ack})
                    if ack_path is not None:
                        try:
                            _atomic_write_json(ack_path, ack)
                        except OSError:
                            pass

            # 2. Drain TCP control commands
            while True:
                try:
                    tcmd, reply_q = cmd_queue.get_nowait()
                except queue.Empty:
                    break
                ack = _process_command(tcmd)
                command_history.append({"input": tcmd, "result": ack})
                if reply_q is not None:
                    reply_q.put(ack)

            if stop_requested or sim.stop_requested:
                break

            if max_steps is not None and steps_done >= max_steps:
                break

            # 3. Advance simulation (respecting pause & manual single-step)
            if paused:
                if pending_manual_steps > 0:
                    take = min(batch, pending_manual_steps)
                    sim.step(take, return_status=False)
                    steps_done += take
                    pending_manual_steps -= take
                    if sim.published and sim._world is not None:
                        try:
                            sim._world.publish_now()
                        except Exception:
                            pass
                    _write_status(state="paused")
                else:
                    time.sleep(0.015)
                continue

            chunk = batch if max_steps is None else min(batch, max_steps - steps_done)
            sim.step(chunk, return_status=False)
            steps_done += chunk

            # Write status_path on state transitions (startup/pause/resume/stop) rather than thrashing
            # %TEMP% with atomic file creation/rename 4x/sec during steady-state 60 Hz simulation.
            if realtime:
                now_wall = time.perf_counter()
                sim_elapsed = sim.time - pace_sim_anchor
                target_wall = pace_wall_anchor + sim_elapsed
                sleep_s = target_wall - now_wall
                if sleep_s < -0.12:
                    # Re-anchor cleanly after any transient OS hiccup or breakup spike so we resume
                    # silky 60 Hz publishing immediately instead of blasting catch-up ticks that drop IPC frames.
                    pace_wall_anchor = now_wall
                    pace_sim_anchor = sim.time
                elif sleep_s > 0.0025:
                    time.sleep(min(sleep_s - 0.0015, 0.015))
                    spin_end = min(target_wall, time.perf_counter() + 0.0025)
                    while time.perf_counter() < spin_end:
                        pass
                elif sleep_s > 0.0001:
                    spin_end = min(target_wall, now_wall + 0.0025)
                    while time.perf_counter() < spin_end:
                        pass
    finally:
        _disarm_win32_realtime_scheduling(win_sched_token)
        if tcp_server is not None:
            tcp_server.close()
        final_summary = sim.close()
        final_summary["steps_executed"] = steps_done
        final_summary["wall_seconds"] = round(time.perf_counter() - wall_start, 3)
        final_summary["commands_handled"] = len(command_history)
        if status_path is not None:
            try:
                final_copy = dict(final_summary)
                final_copy["state"] = "stopped"
                final_copy["pid"] = os.getpid()
                _atomic_write_json(status_path, final_copy)
            except OSError:
                pass

    if args.json:
        print(json.dumps(final_summary, ensure_ascii=False, indent=2), flush=True)
    else:
        print(
            f"[live-scenario] finished id={scenario_id} sim_time={final_summary.get('sim_time', 0.0):.2f}s "
            f"steps={steps_done} seed={seed}",
            flush=True,
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
