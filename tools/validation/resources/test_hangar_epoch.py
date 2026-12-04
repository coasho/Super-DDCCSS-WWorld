"""Unit tests for the Hangar producer-epoch provenance checker."""
import hashlib
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest


target = Path(__file__).with_name("check_hangar_epoch.py")
spec = importlib.util.spec_from_file_location("check_hangar_epoch", target)
checker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(checker)


class HangarEpochTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        for rel in list(checker.TRACKED_PRODUCER_PATHS.values()) + list(checker.NORMAL_STAGE_BY_NAME.values()):
            p = self.root / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(f"# {rel}\n", encoding="utf-8")
        self.jet = self.root / "aircraft" / "testjet"
        self.jet.mkdir(parents=True)
        (self.jet / "testjet.toml").write_text('[aircraft]\nname = "testjet"\ncategory = "fighter"\n', encoding="utf-8")
        (self.jet / "testjet.glb").write_bytes(b"glb-bytes")
        self.write_liquid()

    def write_liquid(self, override=None):
        def sha(p: Path) -> str:
            return hashlib.sha256(p.read_bytes()).hexdigest()

        sources = [
            {"role": "design", "path": "testjet.toml", "sha256": sha(self.jet / "testjet.toml")},
            {"role": "glb", "path": "testjet.glb", "sha256": sha(self.jet / "testjet.glb")},
            {"role": "normal_model_stage", "path": "pipeline.py",
             "sha256": sha(self.root / checker.NORMAL_STAGE_BY_NAME["pipeline.py"])},
        ]
        for role, rel in checker.TRACKED_PRODUCER_PATHS.items():
            sources.append({"role": role, "path": Path(rel).name, "sha256": sha(self.root / rel)})
        if override:
            for item in sources:
                if item["role"] == override:
                    item["sha256"] = "0" * 64
        (self.jet / "testjet.liquid-v1.json").write_text(json.dumps({"sources": sources}), encoding="utf-8")

    def test_matching_epoch_passes(self):
        res = checker.audit_repo(self.root)
        self.assertTrue(res["passed"])
        self.assertEqual(res["checked"], 1)
        self.assertEqual(res["stale_count"], 0)

    def test_stale_breakup_hash_fails(self):
        self.write_liquid(override="native_partition_method")
        res = checker.audit_repo(self.root)
        self.assertFalse(res["passed"])
        self.assertEqual(res["stale_count"], 1)
        self.assertIn("native_partition_method", res["stale"][0]["mismatches"][0])

    def test_modified_glb_without_rebuild_fails(self):
        (self.jet / "testjet.glb").write_bytes(b"mutated-glb")
        res = checker.audit_repo(self.root)
        self.assertFalse(res["passed"])
        self.assertIn("glb", res["stale"][0]["mismatches"][0])


if __name__ == "__main__":
    unittest.main()
