"""Targeted unit tests for multi-seed Arena evaluation and VecEnv benchmark harness."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
CLI_PATH = REPO_ROOT / "tools" / "arena" / "run_arena_benchmark.py"


def _import_arena_benchmark():
    candidates = [
        REPO_ROOT / "build" / "ucrt64-release" / "python",
        REPO_ROOT / "build" / "ucrt64-headless" / "python",
    ]
    env_py = os.environ.get("FSIM_PYTHON_DIR")
    if env_py:
        candidates.insert(0, Path(env_py))
    for c in candidates:
        if (c / "fsim" / "_native.pyd").is_file():
            bin_dir = c.parent / "bin"
            if bin_dir.is_dir() and not os.environ.get("FSIM_DLL_DIR"):
                os.environ["FSIM_DLL_DIR"] = str(bin_dir)
            if str(c) not in sys.path:
                sys.path.insert(0, str(c))
            break
    try:
        import fsim  # noqa: F401
        wt_pkg = str(REPO_ROOT / "python" / "fsim")
        if wt_pkg not in fsim.__path__:
            fsim.__path__.insert(0, wt_pkg)
        from fsim import arena_benchmark

        return arena_benchmark
    except Exception:
        return None


class TestArenaBenchmark(unittest.TestCase):
    def test_multi_seed_live_scenario_eval_and_determinism(self) -> None:
        ab = _import_arena_benchmark()
        if ab is None:
            self.skipTest("Native fsim._native extension not staged")

        rep = ab.evaluate_live_scenario(
            "sead_sam_suppression",
            seeds=(1001, 1002),
            duration_s=50.0,
            step_s=1.0,
            scenarios_dir=REPO_ROOT / "scenarios",
            workers=1,
            terrain=False,
        )
        self.assertEqual(rep.scenario_id, "sead_sam_suppression")
        self.assertEqual(len(rep.episodes), 2)
        self.assertGreater(rep.total_weapons_released, 0)
        self.assertGreater(rep.mean_throughput_x_rt, 1.0)
        for ep in rep.episodes:
            self.assertEqual(ep.blue_total, 2)
            self.assertEqual(ep.red_total, 2)
            self.assertIn(ep.winner, ("blue", "red", "draw"))
            self.assertGreater(ep.weapons_released, 0)
            self.assertIsNotNone(ep.first_launch_s)

        # Deterministic repeatability check on identical seed with workers=1.
        rep_repeat = ab.evaluate_live_scenario(
            "sead_sam_suppression",
            seeds=(1001,),
            duration_s=50.0,
            step_s=1.0,
            scenarios_dir=REPO_ROOT / "scenarios",
            workers=1,
            terrain=False,
        )
        ep0 = rep.episodes[0]
        ep_r = rep_repeat.episodes[0]
        self.assertEqual(ep0.weapons_released, ep_r.weapons_released)
        self.assertEqual(ep0.weapon_hits, ep_r.weapon_hits)
        self.assertEqual(ep0.blue_losses, ep_r.blue_losses)
        self.assertEqual(ep0.red_losses, ep_r.red_losses)
        self.assertEqual(ep0.first_launch_s, ep_r.first_launch_s)

        # Verify JSON & Markdown serialization.
        doc = rep.to_dict()
        self.assertEqual(doc["schema"], ab.ARENA_EVAL_SCHEMA)
        self.assertEqual(doc["episode_count"], 2)
        md = ab.format_arena_markdown(rep)
        self.assertIn("# Arena Multi-Seed Evaluation: `sead_sam_suppression`", md)
        self.assertIn("## Weapons Breakdown", md)

    def test_vecenv_throughput_benchmark_and_cli_export(self) -> None:
        ab = _import_arena_benchmark()
        if ab is None:
            self.skipTest("Native fsim._native extension not staged")

        rep = ab.benchmark_vecenv(
            num_envs=4,
            vehicles_per_env=1,
            steps=100,
            warmup_steps=4,
            workers=1,
            seed=7,
        )
        self.assertEqual(rep.num_vehicles, 4)
        self.assertEqual(rep.total_env_steps, 400)
        self.assertGreater(rep.env_steps_per_sec, 100.0)
        self.assertGreater(rep.x_realtime_total, 5.0)
        self.assertTrue(rep.finite_observations)
        self.assertTrue(rep.finite_rewards)

        with tempfile.TemporaryDirectory() as tmp:
            jpath = Path(tmp) / "vec_bench.json"
            mpath = Path(tmp) / "vec_bench.md"
            proc = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(CLI_PATH),
                    "vecenv",
                    "--num-envs",
                    "2",
                    "--steps",
                    "40",
                    "--workers",
                    "1",
                    "--json-out",
                    str(jpath),
                    "--md-out",
                    str(mpath),
                ],
                capture_output=True,
                text=True,
                check=False,
                timeout=30,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertTrue(jpath.is_file())
            self.assertTrue(mpath.is_file())
            parsed = json.loads(jpath.read_text(encoding="utf-8"))
            self.assertEqual(parsed["schema"], ab.VECENV_BENCH_SCHEMA)
            self.assertEqual(parsed["config"]["num_envs"], 2)
            self.assertTrue(parsed["metrics"]["finite_observations"])
            self.assertIn("Vectorized `VecEnv` Throughput Benchmark", mpath.read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
