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
    "buddy_lasing_lgb_strike",
    "bvr_awacs_combat",
    "bvr_coldwar_sarh",
    "bvr_ramjet_vs_dualpulse",
    "honest_aerial_refuel",
    "missile_bvr_guidance_range",
    "missile_sarh_illumination_test",
    "missile_wvr_ir_eccm_test",
    "plan_carrier_group",
    "runway_and_midair_impact",
    "sead_sam_suppression",
    "usn_dual_carriers",
    "vlraam_hvaa_intercept",
    "wvr_dogfight_acm",
    "wvr_multigen_furball",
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
        REPO_ROOT / "build" / "ucrt64-release" / "python",
        REPO_ROOT / "build" / "ucrt64-headless" / "python",
        Path("D:/ENV/tmp/fsim-live-py-build/python"),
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

        import importlib.util

        wt_pkg = str(REPO_ROOT / "python" / "fsim")
        pkg_paths = getattr(fsim, "__path__", [])
        if wt_pkg in pkg_paths:
            pkg_paths.remove(wt_pkg)
        pkg_paths.insert(0, wt_pkg)
        wt_ls = (REPO_ROOT / "python" / "fsim" / "live_scenario.py").resolve()
        spec = importlib.util.spec_from_file_location("fsim.live_scenario", str(wt_ls))
        assert spec is not None and spec.loader is not None
        live_scenario = importlib.util.module_from_spec(spec)
        sys.modules["fsim.live_scenario"] = live_scenario
        spec.loader.exec_module(live_scenario)
        setattr(fsim, "live_scenario", live_scenario)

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
            self.assertTrue(rec.files)
            self.assertEqual(rec.files[0], rec.entry_file)

        by_id = {r.id: r for r in records}
        # Flagship scenarios all use main.py cleanly without leaking runs/ artifacts; multi-file packages keep >= 2 modules
        single_file_flagships = {"buddy_lasing_lgb_strike", "sead_sam_suppression"}
        for upgraded in FLAGSHIP_IDS:
            self.assertEqual(by_id[upgraded].entry_file, "main.py")
            if upgraded in single_file_flagships:
                self.assertGreaterEqual(len(by_id[upgraded].files), 1)
            else:
                self.assertGreaterEqual(len(by_id[upgraded].files), 2)
            self.assertFalse(any(f.startswith("runs/") for f in by_id[upgraded].files))
        self.assertIn("carriers/fleet.py", by_id["plan_carrier_group"].files)
        self.assertIn("agents/airwing.py", by_id["plan_carrier_group"].files)
        self.assertIn("agents/carrier_ops.py", by_id["plan_carrier_group"].files)
        self.assertIn("carriers/fleet.py", by_id["usn_dual_carriers"].files)
        self.assertIn("agents/carrier_ops.py", by_id["usn_dual_carriers"].files)
        self.assertIn("agents/tankers.py", by_id["honest_aerial_refuel"].files)
        self.assertIn("agents/receivers.py", by_id["honest_aerial_refuel"].files)
        self.assertIn("agents/runway_ops.py", by_id["runway_and_midair_impact"].files)
        self.assertIn("tactics/bvr_fighter.py", by_id["bvr_awacs_combat"].files)
        self.assertIn("tactics/awacs_c2.py", by_id["bvr_awacs_combat"].files)
        self.assertIn("tactics/ew_soj.py", by_id["bvr_awacs_combat"].files)
        self.assertIn("tactics/acm_bfm.py", by_id["wvr_dogfight_acm"].files)
        self.assertIn("tactics/bvr_fighter.py", by_id["bvr_ramjet_vs_dualpulse"].files)
        self.assertIn("tactics/sarh_fighter.py", by_id["bvr_coldwar_sarh"].files)
        self.assertIn("tactics/interceptor.py", by_id["vlraam_hvaa_intercept"].files)
        self.assertIn("tactics/hvaa_orbit.py", by_id["vlraam_hvaa_intercept"].files)
        self.assertIn("tactics/acm_bfm.py", by_id["wvr_multigen_furball"].files)

    def test_sdk_live_scenario_has_no_hardcoded_scenario_logic(self) -> None:
        sdk_src = (REPO_ROOT / "python" / "fsim" / "live_scenario.py").read_text(encoding="utf-8")
        for forbidden in (
            '"carrier_case1"',
            '"tanker_orbit"',
            '"bvr_patrol"',
            '"awacs_orbit"',
            '"runway_landing"',
            '"runway_takeoff"',
            '"midair_pass"',
            '"dogfight"',
            "def _step_behavior(",
        ):
            self.assertNotIn(forbidden, sdk_src, f"SDK live_scenario.py must not contain scenario policy {forbidden}")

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

    def test_multifile_project_crud_blank_earth_and_path_guards(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "scenarios"
            store = _LIVE.ScenarioStore(root)

            # Blank scenario creation (code=None) defaults to main.py with empty setup/on_step
            blank = store.create_scenario("blank_earth", title="全球基准地球")
            self.assertEqual(blank.entry_file, "main.py")
            self.assertEqual(blank.files, ("main.py",))
            self.assertEqual(blank.title, "全球基准地球")
            self.assertTrue((root / "blank_earth" / "main.py").is_file())
            self.assertIn("def setup(sim):", blank.python_code)
            self.assertIn("def on_step(sim, t, dt):", blank.python_code)
            self.assertEqual(_LIVE.resolve_entry_script(root / "blank_earth"), (root / "blank_earth" / "main.py").resolve())

            # Multi-file CRUD: write nested Python submodule + JSON config
            w_res = store.write_project_file("blank_earth", "carriers/fleet.py", "CARRIER_SPEED = 13.0\n")
            self.assertEqual(w_res["path"], "carriers/fleet.py")
            self.assertFalse(w_res["is_entry"])
            store.write_project_file("blank_earth", "params.json", '{"sea_state": 3}\n')

            files = store.list_project_files("blank_earth")
            self.assertEqual(files, ["main.py", "carriers/fleet.py", "params.json"])
            self.assertEqual(store.read_project_file("blank_earth", "carriers/fleet.py"), "CARRIER_SPEED = 13.0\n")

            # Syntax validation rejects invalid submodule Python & invalid entry SCENARIO_META
            with self.assertRaises(ValueError):
                store.write_project_file("blank_earth", "carriers/broken.py", "def bad(:\n")
            self.assertFalse((root / "blank_earth" / "carriers" / "broken.py").exists())
            with self.assertRaises(ValueError):
                store.write_project_file("blank_earth", "main.py", "def setup(sim): pass\n")  # missing SCENARIO_META

            # Strict path guards: reject traversal, absolute paths, .codex, hidden files, runs/
            for bad_path in (
                "../escape.py",
                "carriers/../../escape.py",
                "/abs/path.py",
                "C:/Windows/system.ini",
                ".codex/secret.py",
                "sub/.codex/secret.py",
                ".hidden.py",
                "__pycache__/mod.py",
                "runs/hijack.py",
                "runs/run_01.fsrec",
            ):
                with self.assertRaises(ValueError, msg=f"expected rejection for write {bad_path!r}"):
                    store.write_project_file("blank_earth", bad_path, "x = 1\n")
                with self.assertRaises(ValueError, msg=f"expected rejection for read {bad_path!r}"):
                    store.read_project_file("blank_earth", bad_path)
                with self.assertRaises(ValueError, msg=f"expected rejection for delete {bad_path!r}"):
                    store.delete_project_file("blank_earth", bad_path)

            # Clone preserves all multi-file submodules without copying runs/
            cloned = store.clone_scenario("blank_earth", "blank_clone", new_title="克隆工程")
            self.assertEqual(cloned.files, ("main.py", "carriers/fleet.py", "params.json"))
            self.assertEqual(store.read_project_file("blank_clone", "carriers/fleet.py"), "CARRIER_SPEED = 13.0\n")

            # Refuse deleting entry script, allow deleting submodule (and prune empty subdir)
            with self.assertRaises(ValueError):
                store.delete_project_file("blank_earth", "main.py")
            self.assertTrue(store.delete_project_file("blank_earth", "carriers/fleet.py"))
            self.assertFalse((root / "blank_earth" / "carriers").exists())
            self.assertEqual(store.list_project_files("blank_earth"), ["main.py", "params.json"])

            # Legacy scenario.py fallback remains 100% supported
            legacy_dir = root / "legacy_single"
            legacy_dir.mkdir(parents=True)
            (legacy_dir / "scenario.py").write_text(MINIMAL_VALID_SCRIPT, encoding="utf-8")
            self.assertEqual(_LIVE.resolve_entry_script(legacy_dir), (legacy_dir / "scenario.py").resolve())
            leg_det = store.get_scenario("legacy_single")
            self.assertEqual(leg_det.entry_file, "scenario.py")
            with self.assertRaises(ValueError):
                store.delete_project_file("legacy_single", "scenario.py")
            sid_res, path_res = store.resolve_scenario_script(legacy_dir / "scenario.py")
            self.assertEqual(sid_res, "legacy_single")
            self.assertEqual(path_res, (legacy_dir / "scenario.py").resolve())


class TestLiveNativeExecution(unittest.TestCase):
    def setUp(self) -> None:
        if _FSIM is None or _NATIVE_DIR is None:
            self.skipTest("native fsim._native extension not built in this worktree")

    def test_live_ipc_world_registry_carriers_and_child_recording(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "scenarios"
            src_store = _LIVE.ScenarioStore(SCENARIOS_DIR)
            src_detail = src_store.get_scenario("plan_carrier_group")
            extra_files = {
                rel: src_store.read_project_file("plan_carrier_group", rel)
                for rel in src_detail.files
                if rel != src_detail.entry_file
            }
            store = _LIVE.ScenarioStore(root)
            store.create_scenario(
                "plan_carrier_group",
                src_detail.python_code,
                files=extra_files,
                entry_file=src_detail.entry_file,
            )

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

    def test_multifile_submodule_import_and_reload_freshness(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "scenarios"
            store = _LIVE.ScenarioStore(root)
            entry_code = (
                'SCENARIO_META = {"title": "多文件模块导入测试", "origin_lat": 22.0, "origin_lon": 115.0}\n'
                "from helpers.tuning import WIND_MS\n"
                "def setup(sim):\n"
                '    sim.user_state["wind"] = WIND_MS\n'
                "    sim.set_wind(90.0, WIND_MS)\n"
            )
            store.create_scenario("reload_proj", entry_code, files={"helpers/tuning.py": "WIND_MS = 7.5\n"})

            with _LIVE.LiveSimulation.from_script("reload_proj", scenarios_dir=root, seed=1, publish=False) as s1:
                self.assertAlmostEqual(s1.user_state["wind"], 7.5)

            # Edit submodule on disk and reload in the SAME Python process: stale cache must be evicted!
            store.write_project_file("reload_proj", "helpers/tuning.py", "WIND_MS = 14.25\n")
            with _LIVE.LiveSimulation.from_script("reload_proj", scenarios_dir=root, seed=1, publish=False) as s2:
                self.assertAlmostEqual(s2.user_state["wind"], 14.25)

    def test_empty_earth_zero_entity_live_run_and_runner(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "scenarios"
            store = _LIVE.ScenarioStore(root)
            store.create_scenario("empty_globe_ops", title="空地球视图")

            ipc_name = f"test-empty-globe-{os.getpid()}"
            with _LIVE.LiveSimulation.from_script(
                "empty_globe_ops",
                scenarios_dir=root,
                seed=7,
                ipc_name=ipc_name,
                publish=True,
            ) as sim:
                self.assertTrue(sim.published)
                self.assertIn(ipc_name, [w.name for w in _FSIM.published_worlds() if w.alive])
                sim.step(6)
                st = sim.status()
                self.assertTrue(st["empty_globe"])
                self.assertEqual(st["entity_count"], 0)
                self.assertEqual(st["carrier_count"], 0)
                self.assertEqual(st["entities"], [])
                self.assertEqual(st["carriers"], [])
                self.assertGreater(st["sim_time"], 0.05)

            # Also verify scenario_runner.py CLI runs empty-Earth scenario cleanly with status JSON
            status_file = Path(tmp) / "empty_status.json"
            proc = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(RUNNER_PATH),
                    "empty_globe_ops",
                    "--scenarios-dir",
                    str(root),
                    "--python-path",
                    str(_NATIVE_DIR),
                    "--no-publish",
                    "--fast",
                    "--max-steps",
                    "4",
                    "--status-file",
                    str(status_file),
                    "--json",
                ],
                capture_output=True,
                text=True,
                timeout=12,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, f"empty runner failed: {proc.stderr}")
            summary = json.loads(proc.stdout)
            self.assertTrue(summary["empty_globe"])
            self.assertEqual(summary["entity_count"], 0)
            self.assertEqual(summary["carrier_count"], 0)
            st_doc = json.loads(status_file.read_text(encoding="utf-8"))
            self.assertTrue(st_doc["empty_globe"])

    def test_ksfo_airborne_approach_touchdown_and_delayed_takeoff(self) -> None:
        with _LIVE.LiveSimulation.from_script(
            "runway_and_midair_impact", scenarios_dir=SCENARIOS_DIR, seed=101, publish=False
        ) as sim:
            init_land = sim.referee_state("blue-touchdown-1")
            init_to = sim.referee_state("blue-takeoff-2")
            self.assertFalse(init_land.on_ground, "blue-touchdown-1 must spawn airborne on short final")
            self.assertGreater(float(init_land.altitude_agl_m), 65.0)
            self.assertTrue(init_to.on_ground)

            # At t = 5.0 s: landing jet still on final approach, takeoff jet still holding on brakes
            sim.step(300)
            mid_land = sim.referee_state("blue-touchdown-1")
            mid_to = sim.referee_state("blue-takeoff-2")
            self.assertFalse(mid_land.on_ground)
            self.assertGreater(float(mid_land.altitude_agl_m), 30.0)
            self.assertTrue(mid_to.on_ground)

            # Step to t = 24.0 s: F-16C executes gentle flare de-crab touchdown inside KSFO 28R TDZ, F/A-18C rotates & climbs
            sim.step(1140)
            end_land = sim.referee_state("blue-touchdown-1")
            end_to = sim.referee_state("blue-takeoff-2")
            self.assertTrue(end_land.on_ground, "blue-touchdown-1 must touch down cleanly on KSFO 28R")
            self.assertFalse(end_land.crashed)
            td = sim.user_state.get("touchdown_metrics")
            self.assertIsNotNone(td, "blue-touchdown-1 must record touchdown_metrics")
            self.assertGreaterEqual(
                float(td["along_m"]),
                120.0,
                f"KSFO 28R touchdown must be past 91.4 m displaced threshold, got along={td['along_m']} m",
            )
            self.assertLessEqual(
                float(td["sink_rate_ms"]),
                2.6,
                f"KSFO 28R flare must arrest sink safely (< 2.6 m/s, zero tire burst/tailstrike), got {td['sink_rate_ms']} m/s",
            )
            self.assertLessEqual(
                float(td["pitch_deg"]),
                9.2,
                f"F-16C touchdown pitch must preserve ventral-fin clearance, got {td['pitch_deg']} deg",
            )
            self.assertLessEqual(
                abs(float(td["heading_err_deg"])),
                1.8,
                f"KSFO 28R crosswind flare must de-crab straight onto centerline, got hdg_err={td['heading_err_deg']} deg",
            )
            self.assertFalse(end_to.on_ground, "blue-takeoff-2 must lift off after 7.0 s hold & roll")
            self.assertFalse(end_to.crashed)
            self.assertGreater(float(end_to.altitude_agl_m), 80.0)

            # Continue rollout to t = 40.0 s: decelerates cleanly on runway centerline to near-stop without crash
            sim.step(960)
            stop_land = sim.referee_state("blue-touchdown-1")
            self.assertTrue(stop_land.on_ground)
            self.assertFalse(stop_land.crashed)
            self.assertLess(
                float(stop_land.airspeed_true_ms),
                20.0,
                "blue-touchdown-1 must decelerate cleanly on KSFO 28R rollout",
            )

    def test_ksfo_manual_zero_wind_viewer_command_flies_straight(self) -> None:
        # Exact top-level JSON command sent by Viewer UI when user drags sea/wind level to 0
        with _LIVE.LiveSimulation.from_script(
            "runway_and_midair_impact", scenarios_dir=SCENARIOS_DIR, seed=101, publish=False
        ) as sim:
            ack = sim.handle_command({"cmd": "set_environment", "sea_state": 0})
            self.assertTrue(ack["ok"])
            self.assertEqual(ack["sea_state"], 0)
            self.assertAlmostEqual(float(ack["wind_speed_ms"]), 0.0, places=4)
            self.assertTrue(sim.manual_wind_override)

            # Advance past multiple gust intervals (t = 24.0 s): gusts MUST NOT overwrite user wind=0!
            for _ in range(48):
                sim.step(30)
                self.assertAlmostEqual(
                    sim.wind_speed_ms,
                    0.0,
                    places=4,
                    msg="step_ksfo_gusts must never overwrite manual sea_state=0 / zero-wind override",
                )
            st = sim.referee_state("blue-touchdown-1")
            self.assertTrue(st.on_ground)
            self.assertFalse(st.crashed)
            td = sim.user_state.get("touchdown_metrics")
            self.assertIsNotNone(td)
            self.assertLessEqual(
                abs(float(td["heading_err_deg"])),
                0.35,
                f"Zero-wind landing must be dead-straight (< 0.35 deg), got {td['heading_err_deg']} deg",
            )
            self.assertLessEqual(
                abs(float(td["cross_track_m"])),
                1.5,
                f"Zero-wind landing must stay dead-center (< 1.5 m), got {td['cross_track_m']} m",
            )
            self.assertLessEqual(
                float(td["sink_rate_ms"]),
                2.2,
                f"Zero-wind flare must touch down gently (< 2.2 m/s), got {td['sink_rate_ms']} m/s",
            )

    def test_carrier_staggered_launches_and_clean_case1_traps(self) -> None:
        # PLAN three-carrier group: staggered EMALS + STOBAR launches & Case-I wire trap (zero crashes)
        with _LIVE.LiveSimulation.from_script(
            "plan_carrier_group", scenarios_dir=SCENARIOS_DIR, seed=101, publish=False
        ) as sim:
            # At t = 5.0 s all three deck shooters still holding for engine spool-up
            sim.step(300)
            for cs in ("red-shark-1", "red-shark-2", "red-shark-3"):
                self.assertTrue(sim.referee_state(cs).on_ground, f"{cs} launched prematurely before t=5s")

            # Step to t = 31.0 s: all 3 shooters airborne cleanly, Case-I approach trapped on wire
            sim.step(1560)
            for cs in ("red-shark-1", "red-shark-2", "red-shark-3"):
                st = sim.referee_state(cs)
                self.assertFalse(st.on_ground, f"{cs} failed to launch cleanly")
                self.assertFalse(st.crashed, f"{cs} crashed during launch")
                self.assertGreater(float(st.altitude_msl_m), 100.0)
            s4 = sim.referee_state("red-shark-4")
            tel4 = sim._world.carrier_deck_telemetry(sim._vehicle_ids["red-shark-4"])
            self.assertFalse(s4.crashed, "red-shark-4 crashed during Case-I recovery")
            self.assertIsNotNone(tel4)
            self.assertGreater(int(tel4.wire_caught), 0, "red-shark-4 failed to catch arresting wire")

        # USN dual carriers: staggered EMALS/steam launches & dual Case-I traps (zero crashes)
        with _LIVE.LiveSimulation.from_script(
            "usn_dual_carriers", scenarios_dir=SCENARIOS_DIR, seed=101, publish=False
        ) as sim:
            sim.step(300)
            for cs in ("blue-ford-1", "blue-nimitz-2"):
                self.assertTrue(sim.referee_state(cs).on_ground, f"{cs} launched prematurely before t=5s")

            sim.step(1680)  # t = 33.0 s
            for cs in ("blue-ford-1", "blue-nimitz-2"):
                st = sim.referee_state(cs)
                self.assertFalse(st.on_ground)
                self.assertFalse(st.crashed)
                self.assertGreater(float(st.altitude_msl_m), 100.0)
            for cs in ("blue-ford-3", "blue-nimitz-4"):
                st = sim.referee_state(cs)
                tel = sim._world.carrier_deck_telemetry(sim._vehicle_ids[cs])
                self.assertFalse(st.crashed, f"{cs} crashed during Case-I recovery")
                self.assertIsNotNone(tel)
                self.assertGreater(int(tel.wire_caught), 0, f"{cs} failed to catch arresting wire")

    def test_bvr_awacs_real_fox3_launches_and_tactics(self) -> None:
        with _LIVE.LiveSimulation.from_script(
            "bvr_awacs_combat", scenarios_dir=SCENARIOS_DIR, seed=101, publish=False
        ) as sim:
            # Step 38 s: AWACS radar + Growler SOJ jammer operate, both sides sort targets & execute BVR Fox-3 + crank
            sim.step(2280)
            ctrls = sim.user_state["bvr_controllers"]
            self.assertTrue(ctrls["blue-magic-1"].radar_searching)
            self.assertTrue(ctrls["blue-growler-1"].jam_active)

            weapons = sim.referee.weapons()
            stores = {w.store for w in weapons}
            self.assertGreaterEqual(len(weapons), 4, f"expected real BVR Fox-3 launches, got {len(weapons)}")
            self.assertIn("aim-120d", stores)
            self.assertTrue("pl-15" in stores or "r-77m" in stores, f"expected Red Fox-3 launch, got {stores}")
            tel = sim.user_state.get("bvr_telemetry", {})
            total_cranks = sum(int(s.get("cranks", 0)) for s in tel.values())
            self.assertGreater(total_cranks, 0, "expected F-pole cranks after Fox-3 launch")

            # Strict Agent truth isolation check across radar, Link-16, and ESM contacts
            for ag in sim.agents.values():
                for p in ag.payloads:
                    if p.family == "air_radar":
                        for trk in ag.amti_tracks(p.index):
                            self.assertEqual(getattr(trk, "truth", 0), 0)
                    elif p.family == "esm":
                        for c in ag.contacts(p.index):
                            self.assertEqual(getattr(c, "truth", 0), 0)
                for lt in ag.link_tracks():
                    self.assertEqual(getattr(lt, "truth", 0), 0)

    def test_wvr_dogfight_merge_high_g_and_fox2_launches(self) -> None:
        with _LIVE.LiveSimulation.from_script(
            "wvr_dogfight_acm", scenarios_dir=SCENARIOS_DIR, seed=101, publish=False
        ) as sim:
            # At t = 5.0 s (pre-merge): strictly ZERO premature head-on missile spam!
            sim.step(300)
            self.assertEqual(len(sim.referee.weapons()), 0, "no pre-merge head-on Fox-2 spam permitted")

            # Step to t = 35.0 s: head-on merge (~9 s) -> Engaged/Support 3-D lift-vector 6G BFM -> post-merge Fox-2 / guns
            sim.step(1800)
            tel = sim.user_state.get("wvr_telemetry", {})
            merged_count = sum(1 for s in tel.values() if s.get("merged"))
            self.assertEqual(merged_count, 4, "all 4 WVR fighters must complete head-on merge")
            peak_g = max(float(s.get("max_g", 0.0)) for s in tel.values())
            self.assertGreaterEqual(peak_g, 4.0, f"expected real >= 4G ACM maneuvering, got {peak_g:.1f}G")

            weapons = sim.referee.weapons()
            stores = {w.store for w in weapons}
            self.assertGreaterEqual(len(weapons), 2, f"expected real post-merge WVR Fox-2 launches, got {len(weapons)}")
            self.assertTrue("aim-9x" in stores or "r-73" in stores, f"expected AIM-9X/R-73 launches, got {stores}")
            for cs in sim.agents:
                if sim.is_alive(cs):
                    self.assertFalse(sim.referee_state(cs).crashed, f"{cs} crashed during WVR ACM")

    def test_four_new_randomized_combat_scenarios_smoke_and_isolation(self) -> None:
        # Lightweight smoke + Agent truth-isolation verification for all 4 randomized combat scenarios
        cases = (
            ("bvr_ramjet_vs_dualpulse", 42, 900),
            ("bvr_coldwar_sarh", 42, 900),
            ("vlraam_hvaa_intercept", 42, 720),
            ("wvr_multigen_furball", 202, 480),
        )
        for sid, seed, steps in cases:
            with self.subTest(scenario=sid, seed=seed):
                with _LIVE.LiveSimulation.from_script(
                    sid, scenarios_dir=SCENARIOS_DIR, seed=seed, publish=False, terrain=False, frame_skip=4
                ) as sim:
                    self.assertGreaterEqual(len(sim.agents), 4)
                    sim.step(steps)
                    weapons = sim.referee.weapons()
                    self.assertGreaterEqual(len(weapons), 1, f"{sid} produced zero weapon launches")
                    for ag in sim.agents.values():
                        for p in ag.payloads:
                            if p.family == "air_radar":
                                for trk in ag.amti_tracks(p.index):
                                    self.assertEqual(getattr(trk, "truth", 0), 0)
                            elif p.family == "esm":
                                for c in ag.contacts(p.index):
                                    self.assertEqual(getattr(c, "truth", 0), 0)
                        for lt in ag.link_tracks():
                            self.assertEqual(getattr(lt, "truth", 0), 0)


    def test_three_missile_strike_test_ranges_guidance_chains_and_isolation(self) -> None:
        # 1) SARH continuous STT illumination vs broken illumination control group
        with _LIVE.LiveSimulation.from_script(
            "missile_sarh_illumination_test", scenarios_dir=SCENARIOS_DIR, seed=42, publish=False, terrain=False, frame_skip=5
        ) as sim:
            for _ in range(240):  # ~40 s
                sim.step(4)
            sb = sim.user_state.get("range_scoreboard", {})
            self.assertIn("blue-eagle-hold", sb)
            self.assertIn("blue-eagle-drop", sb)
            self.assertIn("blue-flanker-hold", sb)
            self.assertGreaterEqual(sb["blue-eagle-hold"]["supported_pct"], 90.0)
            self.assertEqual(sb["blue-eagle-hold"]["end"], "detonated")
            self.assertLessEqual(sb["blue-eagle-drop"]["supported_pct"], 20.0)
            self.assertNotEqual(sb["blue-eagle-drop"]["end"], "detonated")
            self.assertGreaterEqual(sb["blue-flanker-hold"]["supported_pct"], 90.0)
            self.assertEqual(sb["blue-flanker-hold"]["end"], "detonated")

        # 2) BVR ARH midcourse datalink ON vs datalink OFF control group (fast check past launch + DL divergence)
        with _LIVE.LiveSimulation.from_script(
            "missile_bvr_guidance_range", scenarios_dir=SCENARIOS_DIR, seed=42, publish=False, terrain=False, frame_skip=5
        ) as sim:
            for _ in range(180):  # ~30 s: all 4 lanes launched, Lane 3 severed DL, Lanes 1/2/4 sustained DL
                sim.step(4)
            sb = sim.user_state.get("range_scoreboard", {})
            self.assertGreaterEqual(len(sb), 4)
            self.assertGreaterEqual(sb["blue-pl15-dl"]["supported_pct"], 85.0)
            self.assertGreaterEqual(sb["blue-r37m-dl"]["supported_pct"], 85.0)
            self.assertLessEqual(sb["blue-pl15-nodl"]["supported_pct"], 25.0)
            for ag in sim.agents.values():
                for p in ag.payloads:
                    if p.family == "air_radar":
                        for trk in ag.amti_tracks(p.index):
                            self.assertEqual(getattr(trk, "truth", 0), 0)

        # 3) WVR IIR vs classic IR flare rejection & HOBS
        with _LIVE.LiveSimulation.from_script(
            "missile_wvr_ir_eccm_test", scenarios_dir=SCENARIOS_DIR, seed=42, publish=False, terrain=False, frame_skip=5
        ) as sim:
            for _ in range(150):  # ~25 s
                sim.step(4)
            sb = sim.user_state.get("range_scoreboard", {})
            self.assertGreaterEqual(len(sb), 4)
            self.assertEqual(sb["blue-viper-9x"]["end"], "detonated")
            self.assertGreaterEqual(sb["blue-viper-9x"]["tracking_pct"], 85.0)
            self.assertEqual(sb["blue-typhoon-hobs"]["end"], "detonated")
            self.assertGreaterEqual(sb["blue-typhoon-hobs"]["tracking_pct"], 85.0)
            self.assertLessEqual(sb["blue-eagle-9m"]["tracking_pct"], 40.0)
            self.assertLessEqual(sb["blue-flanker-73"]["tracking_pct"], 40.0)


if __name__ == "__main__":
    unittest.main()
