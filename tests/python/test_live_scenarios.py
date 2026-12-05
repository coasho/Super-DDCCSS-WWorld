"""Fast, comprehensive tests for Live Python Scenarios (`fsim.live_scenario` & `tools/arena/scenario_runner.py`).

Verifies:
1. AST-only `SCENARIO_META` parsing (< 1 ms, zero code execution) & code validation.
2. `ScenarioStore` CRUD (`create`, `list`, `get`, `update`, `clone`, `delete`) and strict
   `1 Live Scenario -> 0..N Child Runs` hierarchy with orphan replay rejection & purging.
3. Additive C ABI / Python SDK hooks (`published_worlds`, `World.publish_now`,
   `World.release_carrier_arrestment`, strict Agent boundary refusal).
4. Live 60 Hz IPC publication discoverable in `ipc::WorldRegistry`, live carriers JSON,
   and child `.fsrec` + `.carriers.json` + `.run.json` recording inside `scenarios/<id>/runs/`.
5. Real `tools/arena/scenario_runner.py` subprocess with live TCP + file control (`pause`, `step`,
   `inject_command`, `resume`, `stop`) and clean child run finalization.
6. Real native 6-DOF physics smoke check across all 6 flagship `scenarios/<id>/scenario.py` scripts.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import unittest

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
SCENARIOS_DIR = REPO_ROOT / "scenarios"
RUNNER_PATH = REPO_ROOT / "tools" / "arena" / "scenario_runner.py"

FLAGSHIP_IDS = (
    "bvr_awacs_combat",
    "honest_aerial_refuel",
    "plan_carrier_group",
    "runway_and_midair_impact",
    "usn_dual_carriers",
    "wvr_dogfight_acm",
)

MINIMAL_VALID_SCRIPT = '''"""Unit test scenario."""

SCENARIO_META = {
    "title": "测试实时场景",
    "description": "最小可行实时物理推演场景",
    "tags": ["test", "live"],
    "origin_lat": 37.6,
    "origin_lon": -122.4,
    "local_solar_hour": 14.0,
    "weather": "few",
    "sea_state": 2,
    "default_view": "realistic",
    "duration_s": 30.0,
}


def setup(sim):
    sim.user_state["cmds"] = []
    sim.set_wind(270.0, 5.0 + sim.rng.uniform(0.0, 3.0))
    sim.add_aircraft(
        "blue-1",
        "jsbsim:f16c",
        side="blue",
        latitude_deg=37.6,
        longitude_deg=-122.4,
        altitude_msl_m=3000.0,
        heading_deg=90.0,
        airspeed_ms=220.0,
        behavior="hsa",
    )


def on_step(sim, t, dt):
    sim.user_state["last_t"] = t


def on_command(sim, cmd):
    sim.user_state["cmds"].append(cmd.get("command"))
    if cmd.get("command") == "ping":
        return {"pong": True, "seed": sim.seed}
    return None
'''


def _find_native_python_dir() -> Path | None:
    candidates: list[Path] = []
    env_dir = os.environ.get("FSIM_PYTHON_DIR")
    if env_dir:
        candidates.append(Path(env_dir))
    candidates.extend([
        Path("D:/ENV/tmp/fsim-live-py-build/python"),
        REPO_ROOT / "build" / "ucrt64-headless" / "python",
        REPO_ROOT / "build" / "ucrt64-release" / "python",
    ])
    for cand in candidates:
        if (cand / "fsim" / "_native.pyd").is_file():
            return cand.resolve()
    return None


def _import_live_scenario_module():
    native_dir = _find_native_python_dir()
    if native_dir is not None:
        pkg_bin = native_dir / "fsim" / "bin"
        bin_dir = native_dir.parent / "bin"
        if pkg_bin.is_dir() and (pkg_bin / "libfsim.dll").is_file():
            os.environ["FSIM_DLL_DIR"] = str(pkg_bin)
        elif bin_dir.is_dir() and (bin_dir / "libfsim.dll").is_file():
            os.environ["FSIM_DLL_DIR"] = str(bin_dir)
        if str(native_dir) not in sys.path:
            sys.path.insert(0, str(native_dir))
        import fsim  # noqa: E402

        wt_pkg = str(REPO_ROOT / "python" / "fsim")
        pkg_paths = getattr(fsim, "__path__", [])
        if wt_pkg not in pkg_paths:
            pkg_paths.insert(0, wt_pkg)
        from fsim import live_scenario  # noqa: E402

        return fsim, live_scenario, native_dir

    # Pure-Python fallback when native extension has not been built yet
    import importlib.util

    spec = importlib.util.spec_from_file_location(
        "fsim_live_scenario_standalone",
        str(REPO_ROOT / "python" / "fsim" / "live_scenario.py"),
    )
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return None, mod, None


_FSIM, _LIVE, _NATIVE_DIR = _import_live_scenario_module()


def _send_tcp_cmd(port: int, payload: dict, timeout: float = 5.0) -> dict:
    with socket.create_connection(("127.0.0.1", port), timeout=timeout) as sock:
        sock.settimeout(timeout)
        sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
        data = b""
        while b"\n" not in data:
            chunk = sock.recv(4096)
            if not chunk:
                break
            data += chunk
        return json.loads(data.decode("utf-8").strip())


class TestScenarioStoreAndValidation(unittest.TestCase):
    def test_all_six_flagship_scenarios_discoverable_and_fast_ast_parsed(self) -> None:
        store = _LIVE.ScenarioStore(SCENARIOS_DIR)
        t0 = time.perf_counter()
        records = store.list_scenarios()
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        ids = tuple(sorted(r.id for r in records))
        self.assertEqual(ids, FLAGSHIP_IDS)
        self.assertLess(elapsed_ms, 250.0, f"AST scan unexpectedly slow: {elapsed_ms:.1f} ms")

        for rec in records:
            detail = store.get_scenario(rec.id)
            val = store.validate_scenario_code(detail.python_code)
            self.assertTrue(val.valid, f"{rec.id} failed validation: {val.errors}")
            self.assertIn("setup", val.hooks)
            self.assertIn("on_command", val.hooks)
            self.assertTrue(rec.title)
            self.assertTrue(rec.description)
            self.assertIn(rec.default_view, _LIVE.VALID_VIEW_MODES)
            self.assertIn(rec.weather, _LIVE.VALID_WEATHER_PRESETS)

    def test_validator_rejects_broken_and_non_literal_scripts(self) -> None:
        bad_syntax = "SCENARIO_META = {'title': 'x'}\ndef setup(sim):\n    if True print(1)\n"
        res1 = _LIVE.validate_scenario_code(bad_syntax)
        self.assertFalse(res1.valid)
        self.assertTrue(any("syntax" in e.lower() for e in res1.errors))

        non_literal = "import os\nSCENARIO_META = {'title': os.getcwd()}\ndef setup(sim): pass\n"
        res2 = _LIVE.validate_scenario_code(non_literal)
        self.assertFalse(res2.valid)
        self.assertTrue(any("literal" in e.lower() for e in res2.errors))

        missing_setup = "SCENARIO_META = {'title': 'No Setup'}\n"
        res3 = _LIVE.validate_scenario_code(missing_setup)
        self.assertFalse(res3.valid)
        self.assertTrue(any("setup" in e.lower() for e in res3.errors))

    def test_store_crud_child_runs_and_orphan_rejection(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "scenarios"
            store = _LIVE.ScenarioStore(root)

            # Create -> List -> Get -> Update -> Clone
            created = store.create_scenario("alpha_ops", MINIMAL_VALID_SCRIPT)
            self.assertEqual(created.id, "alpha_ops")
            self.assertEqual(created.title, "测试实时场景")
            self.assertEqual(len(store.list_scenarios()), 1)

            updated_code = MINIMAL_VALID_SCRIPT.replace("测试实时场景", "更新后的场景")
            updated = store.update_scenario("alpha_ops", updated_code)
            self.assertEqual(updated.title, "更新后的场景")

            cloned = store.clone_scenario("alpha_ops", "alpha_copy", new_title="克隆场景")
            self.assertEqual(cloned.id, "alpha_copy")
            self.assertEqual(cloned.title, "克隆场景")

            # Valid child run inside scenarios/alpha_ops/runs/
            run_fsrec = store.allocate_run_path("alpha_ops", seed=77, run_id="run_test_01")
            run_fsrec.write_bytes(b"FSREC")
            run_fsrec.with_suffix(".carriers.json").write_text("{}", encoding="utf-8")
            Path(str(run_fsrec) + ".tact").write_bytes(b"TACT")
            run_fsrec.with_suffix(".run.json").write_text(
                json.dumps(
                    {
                        "scenario_id": "alpha_ops",
                        "run_id": "run_test_01",
                        "created_at": "2026-12-05T15:00:00Z",
                        "seed": 77,
                        "duration_s": 12.5,
                        "script_sha256": updated.script_sha256,
                    }
                ),
                encoding="utf-8",
            )

            # Plant ORPHAN replays (root-level .fsrec AND directory without scenario.py)
            orphan_root = root / "stray_orphan.fsrec"
            orphan_root.write_bytes(b"ORPHAN1")
            orphan_dir_run = root / "deleted_parent" / "runs" / "orphan_child.fsrec"
            orphan_dir_run.parent.mkdir(parents=True, exist_ok=True)
            orphan_dir_run.write_bytes(b"ORPHAN2")

            # list_scenarios must strictly ignore orphans and only report alpha_copy & alpha_ops
            listed = store.list_scenarios()
            self.assertEqual([r.id for r in listed], ["alpha_copy", "alpha_ops"])
            alpha_rec = next(r for r in listed if r.id == "alpha_ops")
            self.assertEqual(alpha_rec.derived_run_count, 1)
            self.assertEqual(alpha_rec.derived_runs[0].run_id, "run_test_01")
            self.assertTrue(alpha_rec.derived_runs[0].has_carriers_sidecar)

            # validate_child_run_path rejects orphan paths
            with self.assertRaises(ValueError):
                store.validate_child_run_path("alpha_ops", root / "orphan.fsrec")
            with self.assertRaises(ValueError):
                store.validate_child_run_path("alpha_ops", root / "alpha_copy" / "runs" / "wrong_parent.fsrec")

            # find_orphan_runs & purge_orphan_runs catch and purge BOTH orphans without touching valid child run
            orphans = store.find_orphan_runs()
            self.assertEqual(len(orphans), 2)
            purged = store.purge_orphan_runs()
            self.assertEqual(len(purged), 2)
            self.assertFalse(orphan_root.exists())
            self.assertFalse(orphan_dir_run.exists())
            self.assertTrue(run_fsrec.is_file())

            # delete_run cleans fsrec + all sidecars
            self.assertTrue(store.delete_run("alpha_ops", "run_test_01"))
            self.assertFalse(run_fsrec.exists())
            self.assertFalse(run_fsrec.with_suffix(".carriers.json").exists())
            self.assertFalse(Path(str(run_fsrec) + ".tact").exists())
            self.assertEqual(store.list_runs("alpha_ops"), [])

            # delete_scenario removes folder + runs/ completely
            run2 = store.allocate_run_path("alpha_ops", seed=99, run_id="run_test_02")
            run2.write_bytes(b"FSREC2")
            self.assertTrue(store.delete_scenario("alpha_ops"))
            self.assertFalse((root / "alpha_ops").exists())
            self.assertEqual(store.find_orphan_runs(), [])


class TestLiveNativeExecution(unittest.TestCase):
    def setUp(self) -> None:
        if _FSIM is None or _NATIVE_DIR is None:
            self.skipTest("native fsim._native extension not built in this worktree")

    def test_live_ipc_world_registry_carriers_and_child_recording(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "scenarios"
            src_plan = SCENARIOS_DIR / "plan_carrier_group" / "scenario.py"
            store = _LIVE.ScenarioStore(root)
            store.create_scenario("plan_carrier_group", src_plan.read_text(encoding="utf-8"))

            ipc_name = f"test-live-plan-{os.getpid()}"
            live_carriers = Path(tmp) / "live_carriers.json"
            rec_path = store.allocate_run_path("plan_carrier_group", seed=1234, run_id="child_run_01")

            # Reject orphan recording path outside scenarios/<id>/runs/
            with self.assertRaises(ValueError):
                _LIVE.LiveSimulation.from_script(
                    "plan_carrier_group",
                    scenarios_dir=root,
                    publish=False,
                    record_path=Path(tmp) / "illegal_orphan.fsrec",
                )

            with _LIVE.LiveSimulation.from_script(
                "plan_carrier_group",
                scenarios_dir=root,
                seed=1234,
                ipc_name=ipc_name,
                publish=True,
                record_path=rec_path,
                live_carriers_path=live_carriers,
            ) as sim:
                self.assertTrue(sim.published)
                self.assertTrue(sim.recording)

                # Verify real ipc::WorldRegistry discovery via fsim_ipc_list_worlds
                discovered = _FSIM.published_worlds()
                names = [w.name for w in discovered if w.alive]
                self.assertIn(ipc_name, names)

                # Verify new C ABI functions strictly enforce Range-only boundary (refuse Agent handles)
                ag = sim.agent("red-shark-3")
                with self.assertRaises(_FSIM.Error):
                    ag._world._h.publish_now()
                with self.assertRaises(_FSIM.Error):
                    ag._world._h.release_carrier_arrestment(ag.vehicle_id)
                del ag

                # Step real 6-DOF physics & inject live command
                sim.step(6)
                ack = sim.handle_command({"command": "launch", "entity": "red-shark-3"})
                self.assertTrue(ack["ok"])
                sim.step(6)

                # Verify live carriers snapshot for Viewer's CarrierPlaybackTrack::pollLiveCarriers
                self.assertTrue(live_carriers.is_file())
                live_doc = json.loads(live_carriers.read_text(encoding="utf-8"))
                self.assertEqual(live_doc["schema"], "fsim.carriers.v1")
                self.assertEqual(len(live_doc["frames"][0]["carriers"]), 3)

            # After close: IPC world removed from WorldRegistry, child run + sidecars persisted
            after_names = [w.name for w in _FSIM.published_worlds() if w.alive]
            self.assertNotIn(ipc_name, after_names)

            self.assertTrue(rec_path.is_file())
            self.assertGreater(rec_path.stat().st_size, 100)
            self.assertTrue(rec_path.with_suffix(".carriers.json").is_file())
            run_json = rec_path.with_suffix(".run.json")
            self.assertTrue(run_json.is_file())
            meta = json.loads(run_json.read_text(encoding="utf-8"))
            self.assertEqual(meta["scenario_id"], "plan_carrier_group")
            self.assertEqual(meta["run_id"], "child_run_01")
            self.assertEqual(meta["seed"], 1234)
            self.assertGreater(meta["duration_s"], 0.1)
            self.assertEqual(len(meta["script_sha256"]), 64)

            runs = store.list_runs("plan_carrier_group")
            self.assertEqual(len(runs), 1)
            self.assertEqual(runs[0].run_id, "child_run_01")

    def test_scenario_runner_subprocess_live_tcp_control_and_recording(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "scenarios"
            store = _LIVE.ScenarioStore(root)
            store.create_scenario("minimal_live", MINIMAL_VALID_SCRIPT)

            status_file = Path(tmp) / "status.json"
            ctrl_file = Path(tmp) / "control.jsonl"
            ipc_name = f"runner-live-{os.getpid()}"

            proc = subprocess.Popen(
                [
                    sys.executable,
                    "-B",
                    str(RUNNER_PATH),
                    "minimal_live",
                    "--scenarios-dir",
                    str(root),
                    "--python-path",
                    str(_NATIVE_DIR),
                    "--ipc-name",
                    ipc_name,
                    "--seed",
                    "4242",
                    "--realtime",
                    "--record",
                    "--control-port",
                    "0",
                    "--control-file",
                    str(ctrl_file),
                    "--status-file",
                    str(status_file),
                    "--json",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            try:
                # Wait up to 6 s for runner to bind TCP control port & publish IPC world
                deadline = time.perf_counter() + 6.0
                st: dict = {}
                while time.perf_counter() < deadline:
                    if status_file.is_file():
                        try:
                            st = json.loads(status_file.read_text(encoding="utf-8"))
                            if st.get("state") == "running" and st.get("control_port"):
                                break
                        except (OSError, ValueError):
                            pass
                    time.sleep(0.05)

                self.assertEqual(st.get("state"), "running", f"runner did not start cleanly: {st}")
                port = int(st["control_port"])
                self.assertIn(ipc_name, [w.name for w in _FSIM.published_worlds() if w.alive])

                # Pause -> Step -> Inject custom command -> Resume -> File control -> Stop
                r_pause = _send_tcp_cmd(port, {"cmd": "pause"})
                self.assertTrue(r_pause["ok"] and r_pause["paused"])
                t_paused = float(r_pause["sim_time"])

                r_step = _send_tcp_cmd(port, {"cmd": "step", "steps": 3})
                self.assertTrue(r_step["ok"])
                time.sleep(0.08)

                r_inj = _send_tcp_cmd(port, {"cmd": "inject_command", "entity": "blue-1", "command": "ping"})
                self.assertTrue(r_inj["ok"])
                self.assertEqual(r_inj["hook_result"], {"pong": True, "seed": 4242})

                r_stat = _send_tcp_cmd(port, {"cmd": "status"})
                self.assertGreater(float(r_stat["sim_time"]), t_paused)

                r_res = _send_tcp_cmd(port, {"cmd": "resume"})
                self.assertTrue(r_res["ok"] and not r_res["paused"])

                # Send stop via --control-file to verify file-based control channel too
                ctrl_file.write_text(json.dumps({"seq": 1, "cmd": "stop"}) + "\n", encoding="utf-8")

                stdout, stderr = proc.communicate(timeout=6.0)
                self.assertEqual(proc.returncode, 0, f"runner failed: stderr={stderr}")
                summary = json.loads(stdout)
                self.assertEqual(summary["scenario_id"], "minimal_live")
                self.assertEqual(summary["seed"], 4242)
                self.assertGreater(summary["steps_executed"], 0)

                runs = store.list_runs("minimal_live")
                self.assertEqual(len(runs), 1)
                self.assertTrue(runs[0].fsrec_path.is_file())
                self.assertTrue(runs[0].run_json_path.is_file())
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait(timeout=3.0)

    def test_all_six_flagship_scenarios_step_cleanly_with_seed_variance(self) -> None:
        for sid in FLAGSHIP_IDS:
            with _LIVE.LiveSimulation.from_script(
                sid,
                scenarios_dir=SCENARIOS_DIR,
                seed=101,
                publish=False,
            ) as sim:
                sim.step(6)
                st = sim.status()
                self.assertEqual(st["scenario_id"], sid)
                self.assertGreater(st["sim_time"], 0.05)
                self.assertGreaterEqual(len(st["entities"]), 4)
                # Strict Agent isolation check: radar tracks carry truth == 0
                for ag in sim.agents.values():
                    for p in ag.payloads:
                        if p.family == "air_radar":
                            for trk in ag.amti_tracks(p.index):
                                self.assertEqual(getattr(trk, "truth", 0), 0)

        # Confirm two different seeds produce real environment/initial variance on plan_carrier_group
        with _LIVE.LiveSimulation.from_script("plan_carrier_group", scenarios_dir=SCENARIOS_DIR, seed=11, publish=False) as s1:
            w1 = s1.user_state["base_wind"]
        with _LIVE.LiveSimulation.from_script("plan_carrier_group", scenarios_dir=SCENARIOS_DIR, seed=22, publish=False) as s2:
            w2 = s2.user_state["base_wind"]
        self.assertNotAlmostEqual(w1, w2, places=4)


if __name__ == "__main__":
    unittest.main()
