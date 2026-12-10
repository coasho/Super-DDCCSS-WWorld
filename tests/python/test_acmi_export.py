"""Unit tests for Tacview ACMI 2.2 export via fsim.recording.export_acmi."""
import tempfile
import unittest
from pathlib import Path

import fsim
import fsim.recording as fsim_rec


class TestAcmiExport(unittest.TestCase):
    def test_world_recording_to_acmi_2_2(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            fsrec_path = tmp_dir / "sortie.fsrec"
            acmi_path = tmp_dir / "sortie.txt.acmi"

            with fsim.World(name="acmi_py_test", dt=0.05, record_path=str(fsrec_path), record_interval_s=0.1) as world:
                v = world.create_vehicle(
                    name="blue-viper-1",
                    type="jsbsim:f16c",
                    latitude_deg=37.62,
                    longitude_deg=-122.38,
                    altitude_msl_m=6000.0,
                    heading_deg=90.0,
                    airspeed_ms=220.0,
                )
                self.assertIsNotNone(v)
                world.step(12)
                del v

            self.assertTrue(fsrec_path.exists())
            rec = fsim.Recording(str(fsrec_path))
            self.assertGreaterEqual(len(rec), 4)

            summary = fsim_rec.export_acmi(
                rec,
                acmi_path,
                reference_time_utc="2026-12-10T01:00:00Z",
            )
            self.assertEqual(summary["frames_exported"], len(rec))
            self.assertEqual(summary["unique_objects"], 1)
            self.assertGreater(summary["bytes_written"], 100)
            self.assertTrue(acmi_path.exists())

            text = acmi_path.read_text(encoding="utf-8")
            self.assertTrue(text.startswith("FileType=text/acmi/tacview\nFileVersion=2.2\n"))
            self.assertIn("0,ReferenceTime=2026-12-10T01:00:00Z\n", text)
            self.assertIn("0,Title=acmi_py_test\n", text)
            self.assertIn("Type=Air+FixedWing,Color=Blue,Name=f16c,CallSign=blue-viper-1", text)
            self.assertIn("#0.000\n", text)

            # Method form on Recording instance produces matching output
            acmi_path2 = tmp_dir / "sortie_method.txt.acmi"
            summary2 = rec.export_acmi(acmi_path2, reference_time_utc="2026-12-10T01:00:00Z")
            self.assertEqual(summary2["bytes_written"], summary["bytes_written"])
            del rec

    def test_world_fsz_compressed_recording_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            raw_path = tmp_dir / "sortie.fsrec"
            fsz_path = tmp_dir / "sortie.fsz"
            acmi_path = tmp_dir / "sortie_fsz.txt.acmi"

            for rec_path in (raw_path, fsz_path):
                with fsim.World(name="fsz_py_test", dt=0.05, record_path=str(rec_path), record_interval_s=0.1) as world:
                    v = world.create_vehicle(
                        name="blue-eagle-1",
                        type="jsbsim:f15c",
                        latitude_deg=37.62,
                        longitude_deg=-122.38,
                        altitude_msl_m=8000.0,
                        heading_deg=90.0,
                        airspeed_ms=250.0,
                    )
                    self.assertIsNotNone(v)
                    world.step(40)
                    del v

            self.assertTrue(fsz_path.read_bytes().startswith(b"FSZ1\x00"))
            self.assertLess(fsz_path.stat().st_size, raw_path.stat().st_size * 0.5)

            rec = fsim.Recording(str(fsz_path))
            self.assertGreaterEqual(len(rec), 15)
            summary = rec.export_acmi(acmi_path)
            self.assertEqual(summary["unique_objects"], 1)
            self.assertIn("CallSign=blue-eagle-1", acmi_path.read_text(encoding="utf-8"))
            del rec

    def test_buddy_lasing_lgb_strike_scenario_runs_cleanly(self):
        from fsim.arena_benchmark import evaluate_live_scenario
        from fsim.live_scenario import validate_scenario_code

        repo_root = Path(__file__).resolve().parents[2]
        scenario_path = repo_root / "scenarios" / "buddy_lasing_lgb_strike" / "main.py"
        self.assertTrue(scenario_path.exists())
        code = scenario_path.read_text(encoding="utf-8")
        val = validate_scenario_code(code)
        self.assertTrue(val.valid, msg=str(val.errors))

        rep = evaluate_live_scenario(
            "buddy_lasing_lgb_strike",
            seeds=(2026,),
            duration_s=85.0,
            step_s=0.5,
            scenarios_dir=repo_root / "scenarios",
            workers=1,
            terrain=False,
        )
        self.assertEqual(len(rep.episodes), 1)
        ep = rep.episodes[0]
        self.assertEqual(ep.blue_total, 2)
        self.assertEqual(ep.red_total, 1)
        self.assertGreaterEqual(ep.weapons_released, 1, msg="F-16C should release GBU-12 once F-35A EOTS lases target")
        self.assertGreaterEqual(ep.weapon_hits, 1, msg="GBU-12 should genuinely guide onto F-35A Buddy Laser spot and hit")
        self.assertEqual(ep.red_alive, 0, msg="red-patriot-1 must actually be destroyed by Buddy-Lased GBU-12, not missed")


if __name__ == "__main__":
    unittest.main()
