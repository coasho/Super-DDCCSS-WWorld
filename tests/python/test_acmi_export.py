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


if __name__ == "__main__":
    unittest.main()
