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
SCENARIOS_DIR = REPO_ROOT / "scenarios"
CLI_PATH = REPO_ROOT / "tools" / "arena" / "fsim_arena_cli.py"

sys.path.insert(0, str(REPO_ROOT / "tools" / "arena"))
import fsim_arena_cli  # noqa: E402


def _try_import_native_arena():
    """Import python/fsim/arena.py backed by the staged native SDK if available."""
    candidates = [
        REPO_ROOT / "build" / "ucrt64-headless" / "python",
        REPO_ROOT / "build" / "ucrt64-release" / "python",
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
    def test_all_six_flagship_scenarios_valid(self) -> None:
        files = sorted(SCENARIOS_DIR.glob("*.json"))
        self.assertEqual(len(files), 6, f"Expected 6 flagship scenarios in {SCENARIOS_DIR}")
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
        self.assertEqual(len(rows), 6)

        proc_val = subprocess.run(
            [sys.executable, "-B", str(CLI_PATH), "validate", str(SCENARIOS_DIR), "--json"],
            capture_output=True,
            text=True,
            check=False,
            timeout=10,
        )
        self.assertEqual(proc_val.returncode, 0, proc_val.stderr)
        report = json.loads(proc_val.stdout)
        self.assertEqual(report["checked"], 6)
        self.assertEqual(report["failures"], 0)


class TestArenaNativeRuntime(unittest.TestCase):
    def test_arena_env_agent_isolation_and_recording(self) -> None:
        arena = _try_import_native_arena()
        if arena is None:
            self.skipTest("Native fsim._native extension not staged in this worktree")

        listed = arena.list_scenarios(SCENARIOS_DIR)
        self.assertEqual(len(listed), 6)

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


if __name__ == "__main__":
    unittest.main()
