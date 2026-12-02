"""The current model-anchor and manifest invariants in hangar/effects.py: exhausts, jet ratings, rocket lines,
propellers and lifting surfaces where the audit requires them. Rotorcraft exhaust and lifting-surface exceptions
remain explicit; empty missing lists do not prove complete physical effects or rendered appearance."""
import unittest

from hangar import effects


class EffectsTest(unittest.TestCase):
    def test_nothing_missing(self):
        rows = effects.audit()
        self.assertGreater(len(rows), 80)
        for r in rows:
            with self.subTest(r["name"]):
                self.assertEqual(r["missing"], [], "%s: python -m hangar %s model" % (r["name"], r["name"]))

    def test_jets_carry_their_ratings(self):
        # each `engine` line has its engine's thrust and fuel, the design's: what a reheat's flame is drawn from
        import os
        from hangar import pipeline
        root = os.path.join(pipeline.repo_root(), "aircraft")
        seen = 0
        for r in effects.audit():
            if not r["manifest"].get("engine"):
                continue
            with open(os.path.join(root, r["name"], r["name"] + ".glb.manifest"), encoding="utf-8") as f:
                for line in f:
                    if line.startswith("engine "):
                        fields = line.split()
                        seen += 1
                        self.assertIn(len(fields), (8, 9), "%s: %s" % (r["name"], line.strip()))
                        self.assertGreater(float(fields[4]), 0.0)                      # (its dry thrust)
                        self.assertEqual(float(fields[5]) > 0.0, fields[3] == "1")     # (reheat thrust where it has one)
                        if len(fields) == 9:
                            self.assertGreater(float(fields[8]), 300.0)                # (optional turbine exit K)
        self.assertGreater(seen, 30)


if __name__ == "__main__":
    unittest.main()
