"""Lightweight unit tests for fsim.arena and tools/arena/fsim_arena_cli.py."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
SCENARIOS_DIR = REPO_ROOT / "tests" / "python" / "fixtures" / "scenarios_v1"
CLI_PATH = REPO_ROOT / "tools" / "arena" / "fsim_arena_cli.py"

sys.path.insert(0, str(REPO_ROOT / "tools" / "arena"))
import fsim_arena_cli  # noqa: E402


def _try_import_native_arena():
    """Import python/fsim/arena.py backed by the staged native SDK if available."""
    if "fsim" not in sys.modules:
        candidates = [
            REPO_ROOT / "build" / "ucrt64-release" / "python",
            REPO_ROOT / "build" / "ucrt64-headless" / "python",
        ]
        env_py_dir = os.environ.get("FSIM_PYTHON_DIR")
        if env_py_dir:
            candidates.insert(0, Path(env_py_dir))
        for c in candidates:
            pyd = c / "fsim" / "_native.pyd"
            if pyd.is_file():
                bin_dir = c.parent / "bin"
                if bin_dir.is_dir() and not os.environ.get("FSIM_DLL_DIR"):
                    os.environ["FSIM_DLL_DIR"] = str(bin_dir)
                if str(c) not in sys.path:
                    sys.path.append(str(c))
                break

    # Ensure worktree's python/fsim/arena.py is loaded cleanly even when _native lives in build/*/python/fsim
    try:
        import fsim  # noqa: F401
        worktree_arena = REPO_ROOT / "python" / "fsim" / "arena.py"
        if worktree_arena.is_file():
            pkg_paths = getattr(fsim, "__path__", [])
            wt_pkg = str(REPO_ROOT / "python" / "fsim")
            if wt_pkg not in pkg_paths:
                pkg_paths.insert(0, wt_pkg)
        from fsim import arena
        return arena
    except Exception:
        return None


class TestScenarioSpecsAndCli(unittest.TestCase):
    def test_all_nine_flagship_scenarios_valid(self) -> None:
        files = sorted(SCENARIOS_DIR.glob("*.json"))
        self.assertEqual(len(files), 9, f"Expected 9 flagship scenarios in {SCENARIOS_DIR}")
        ids = set()
        for f in files:
            spec = json.loads(f.read_text(encoding="utf-8"))
            errs = fsim_arena_cli.validate_spec_standalone(spec)
            self.assertEqual(errs, [], f"{f.name} validation errors: {errs}")
            ids.add(spec["id"])
        self.assertEqual(
            ids,
            {
                "bvr_1v1_fox3",
                "bvr_4v4_awacs_ew",
                "carrier_case1_ops",
                "tanker_refuel_wing",
                "dogfight_wvr_2v2",
                "rcs_engineering_proving_ground",
                "plan_carrier_strike_group",
                "fujian_cv18_emals_ops",
                "usn_nimitz_ford_duel_ops",
            },
        )

    def test_validator_rejects_broken_specs(self) -> None:
        bad_schema = {"schema": "wrong.v0", "id": "x", "title_zh": "t", "summary_zh": "", "aircraft": []}
        errs = fsim_arena_cli.validate_spec_standalone(bad_schema)
        self.assertTrue(any("schema" in e for e in errs))
        self.assertTrue(any("aircraft" in e for e in errs))

        bad_dl = {
            "schema": "fsim.scenario.v1",
            "id": "dup",
            "title_zh": "test",
            "summary_zh": "s",
            "recommended_view_mode": "tacview",
            "duration_s": 60.0,
            "aircraft": [
                {
                    "callsign": "blue-1",
                    "type": "jsbsim:f16c",
                    "side": "blue",
                    "latitude_deg": 37.6,
                    "longitude_deg": -122.4,
                    "altitude_msl_m": 5000.0,
                    "airspeed_ms": 240.0,
                    "fuel_fraction": 0.8,
                    "behavior": "bvr_patrol",
                },
                {
                    "callsign": "blue-1",
                    "type": "jsbsim:f16c",
                    "side": "blue",
                    "latitude_deg": 37.61,
                    "longitude_deg": -122.4,
                    "altitude_msl_m": 5000.0,
                    "airspeed_ms": 240.0,
                    "fuel_fraction": 0.8,
                    "behavior": "bvr_patrol",
                },
            ],
            "datalinks": [{"name": "net", "members": ["ghost-9"]}],
        }
        errs2 = fsim_arena_cli.validate_spec_standalone(bad_dl)
        self.assertTrue(any("duplicate" in e for e in errs2))
        self.assertTrue(any("unknown callsign" in e for e in errs2))

    def test_cli_list_and_validate_subcommands(self) -> None:
        proc_list = subprocess.run(
            [sys.executable, "-B", str(CLI_PATH), "list", "--dir", str(SCENARIOS_DIR), "--json"],
            capture_output=True,
            text=True,
            check=False,
            timeout=10,
        )
        self.assertEqual(proc_list.returncode, 0, proc_list.stderr)
        rows = json.loads(proc_list.stdout)
        self.assertEqual(len(rows), 9)

        proc_val = subprocess.run(
            [sys.executable, "-B", str(CLI_PATH), "validate", str(SCENARIOS_DIR), "--json"],
            capture_output=True,
            text=True,
            check=False,
            timeout=10,
        )
        self.assertEqual(proc_val.returncode, 0, proc_val.stderr)
        report = json.loads(proc_val.stdout)
        self.assertEqual(report["checked"], 9)
        self.assertEqual(report["failures"], 0)


class TestArenaNativeRuntime(unittest.TestCase):
    def test_arena_env_agent_isolation_and_recording(self) -> None:
        arena = _try_import_native_arena()
        if arena is None:
            self.skipTest("Native fsim._native extension not staged in this worktree")

        listed = arena.list_scenarios(SCENARIOS_DIR)
        self.assertEqual(len(listed), 9)

        with tempfile.TemporaryDirectory() as tmp:
            rec_path = Path(tmp) / "bvr_1v1_test.fsrec"
            with arena.load_scenario(
                "bvr_1v1_fox3",
                world_name="test-arena-bvr",
                publish=False,
                record_path=rec_path,
                weather_override="clear",
                scenarios_dir=SCENARIOS_DIR,
            ) as env:
                self.assertEqual(set(env.agents.keys()), {"blue-viper-1", "red-flanker-1"})
                obs0 = env.observe_all()
                self.assertIn("blue-viper-1", obs0)
                self.assertIn("red-flanker-1", obs0)

                # Step 15 ticks (~0.25 s) — super fast (< 2 s wall time)
                obs, debrief, done, info = env.step(steps=15)
                self.assertFalse(done)
                self.assertGreater(debrief["sim_time"], 0.1)
                self.assertTrue(debrief["recording"])
                self.assertEqual(info["scenario_id"], "bvr_1v1_fox3")

                # Strict truth == 0 enforcement across every Agent observation track & contact!
                for cs, ac_obs in obs.items():
                    self.assertIn("ownship", ac_obs)
                    self.assertNotIn("referee", ac_obs)
                    self.assertGreater(ac_obs["ownship"]["altitude_msl_m"], 5000.0)
                    for trk in ac_obs["radar_tracks"]:
                        self.assertEqual(trk["truth"], 0, f"{cs} radar track leaked truth!")
                    for lt in ac_obs["link_tracks"]:
                        self.assertEqual(lt["truth"], 0, f"{cs} link track leaked truth!")
                    for ct in ac_obs["contacts"]:
                        self.assertEqual(ct["truth"], 0, f"{cs} contact leaked truth!")

            self.assertTrue(rec_path.is_file(), "Expected .fsrec recording to be written")
            self.assertGreater(rec_path.stat().st_size, 0)

    def test_world_carrier_python_api_and_agent_refusal(self) -> None:
        arena = _try_import_native_arena()
        if arena is None:
            self.skipTest("Native fsim._native extension not staged in this worktree")
        import math
        import fsim

        with fsim.World(name="test-carrier-api", dt=1.0 / 60.0) as world:
            cid = world.add_carrier(
                "CVN-78 Test",
                latitude_deg=36.8,
                longitude_deg=-122.4,
                heading_deg=300.0,
                speed_ms=10.0,
                sea_state=2,
            )
            self.assertGreater(cid, 0)
            carriers = world.carriers()
            self.assertEqual([c.id for c in carriers], [cid])
            st = world.carrier_state(cid)
            self.assertIsNotNone(st)
            self.assertEqual(st.id, cid)
            self.assertEqual(st.name, "CVN-78 Test")
            self.assertAlmostEqual(math.degrees(st.latitude_rad), 36.8, places=4)
            self.assertAlmostEqual(st.steady_speed_ms, 10.0, places=3)
            self.assertGreater(st.deck_height_msl_m, 15.0)
            ov = world.carrier_overlay(cid)
            self.assertIsNotNone(ov)
            self.assertEqual(ov.carrier_id, cid)
            self.assertEqual(len(ov.wire_engaged), 4)
            self.assertEqual(len(ov.catapult_firing), 4)

            # Agent handles must NOT expose World carrier truth APIs.
            v = world.create_vehicle(
                name="blue-test",
                type="jsbsim:fa18c",
                latitude_deg=36.8,
                longitude_deg=-122.4,
                altitude_msl_m=500.0,
                heading_deg=300.0,
                airspeed_ms=120.0,
            )
            agent = world.create_agent(v, "blue-test")
            self.assertFalse(hasattr(agent, "add_carrier"))
            self.assertTrue(world.remove_carrier(cid))
            self.assertEqual(world.carriers(), [])

    def test_carrier_ops_scenario_spawns_cvn_launches_catapult_and_writes_sidecars(self) -> None:
        arena = _try_import_native_arena()
        if arena is None:
            self.skipTest("Native fsim._native extension not staged in this worktree")

        with tempfile.TemporaryDirectory() as tmp:
            rec_path = Path(tmp) / "carrier_ops_test.fsrec"
            live_carriers_path = Path(tmp) / "carrier_ops.live.json"
            with arena.load_scenario(
                "carrier_case1_ops",
                world_name="test-arena-cvn",
                publish=False,
                record_path=rec_path,
                live_carriers_path=live_carriers_path,
                weather_override="clear",
                scenarios_dir=SCENARIOS_DIR,
            ) as env:
                self.assertEqual(len(env.carriers), 1)
                self.assertIn("blue-hornet-1", env.agents)
                self.assertIn("blue-hornet-2", env.agents)

                # Step 90 ticks (~1.5 s): Catapult #1 fires at t=1.0 s and accelerates blue-hornet-2.
                obs, debrief, _done, _info = env.step(steps=90)
                self.assertEqual(len(debrief["carriers"]), 1)
                self.assertEqual(debrief["carriers"][0]["name"], "CVN-78 Gerald R. Ford")
                self.assertGreaterEqual(debrief["catapult_launches"], 1)
                self.assertTrue(live_carriers_path.is_file(), "Expected live carriers sync JSON")
                live_doc = json.loads(live_carriers_path.read_text(encoding="utf-8"))
                self.assertGreaterEqual(len(live_doc.get("frames", [])), 1)
                self.assertEqual(len(live_doc["frames"][0].get("carriers", [])), 1)

                # Strict Agent isolation even on carrier ops
                for ac_obs in obs.values():
                    self.assertNotIn("referee", ac_obs)
                    for trk in ac_obs["radar_tracks"]:
                        self.assertEqual(trk["truth"], 0)

            self.assertTrue(rec_path.is_file())
            self.assertTrue(rec_path.with_suffix(".carriers.json").is_file())

    def test_tanker_refuel_wing_deploys_boom_and_transfers_fuel(self) -> None:
        arena = _try_import_native_arena()
        if arena is None:
            self.skipTest("Native fsim._native extension not staged in this worktree")
        import math

        with arena.load_scenario(
            "tanker_refuel_wing",
            world_name="test-arena-refuel",
            publish=False,
            weather_override="clear",
            scenarios_dir=SCENARIOS_DIR,
        ) as env:
            # Verify honest kilometer-scale initial separation (ZERO 30 m contact-box pre-spawn cheat!).
            obs0 = env.observe_all()
            self.assertIn("blue-eagle-1", obs0)
            self.assertIn("blue-hornet-1", obs0)
            for tanker_cs, rec_cs in (("blue-shell-1", "blue-eagle-1"), ("blue-texaco-2", "blue-hornet-1")):
                t_o = obs0[tanker_cs]["ownship"]
                r_o = obs0[rec_cs]["ownship"]
                d_n = (r_o["latitude_rad"] - t_o["latitude_rad"]) * 6371000.0
                d_e = (r_o["longitude_rad"] - t_o["longitude_rad"]) * 6371000.0 * math.cos(t_o["latitude_rad"])
                sep0_m = math.hypot(d_n, d_e)
                self.assertGreater(
                    sep0_m,
                    900.0,
                    f"Receiver {rec_cs} must start >= 1 km away from {tanker_cs}, got {sep0_m:.1f} m",
                )

            # Step honest multi-phase Link-16 PPLI rendezvous (Astern -> PreContact -> Cleared -> Contact -> Fuel Transfer)
            # in chunks up to 75 s sim time (4,500 ticks), exiting early once BOTH Boom & Drogue transfer > 15 kg.
            obs = obs0
            debrief: dict = {}
            for _ in range(15):
                obs, debrief, _done, _info = env.step(steps=300)
                rows = {r["tanker"]: r for r in debrief.get("refuel_status", [])}
                if (
                    rows.get("blue-shell-1", {}).get("total_transferred_kg", 0.0) > 15.0
                    and rows.get("blue-texaco-2", {}).get("total_transferred_kg", 0.0) > 15.0
                ):
                    break

            refuel_rows = debrief.get("refuel_status", [])
            self.assertGreaterEqual(len(refuel_rows), 2, f"Expected KC-135R & KC-46A refuel rows: {refuel_rows}")
            by_tanker = {r["tanker"]: r for r in refuel_rows}
            self.assertNotEqual(by_tanker["blue-shell-1"]["state"], "Stowed", f"KC-135R stayed stowed: {refuel_rows}")
            self.assertNotEqual(by_tanker["blue-texaco-2"]["state"], "Stowed", f"KC-46A stayed stowed: {refuel_rows}")
            self.assertGreater(
                by_tanker["blue-shell-1"]["total_transferred_kg"],
                0.0,
                f"Expected live KC-135R Flying Boom fuel transfer after >1 km rendezvous: {refuel_rows}",
            )
            self.assertGreater(
                by_tanker["blue-texaco-2"]["total_transferred_kg"],
                0.0,
                f"Expected live KC-46A Hose & Drogue fuel transfer after >1 km rendezvous: {refuel_rows}",
            )
            self.assertGreater(
                debrief.get("fuel_transferred_kg", 0.0),
                10.0,
                f"Expected combined live fuel transfer > 10 kg in tanker_refuel_wing: {refuel_rows}",
            )
            # Strict Agent isolation check on receiver observations
            for ac_obs in obs.values():
                self.assertNotIn("referee", ac_obs)
                for lt in ac_obs["link_tracks"]:
                    self.assertEqual(lt["truth"], 0)


if __name__ == "__main__":
    unittest.main()
