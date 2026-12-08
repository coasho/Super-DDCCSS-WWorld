"""Retained V2 generation must preserve the original compatibility behavior."""
import hashlib
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location('weapon_v2_assets', Path(__file__).with_name('weapon_v2_assets.py'))
GENERATOR = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(GENERATOR)

# Canonical original fixture bytes, excluding descriptive source/calibration
# metadata. New production behavior requires a separate compatibility decision;
# regenerating a fixture must not silently change these retained inputs.
ORIGINAL_BEHAVIOR = {
    'aim-9m': '3c927b29b71cff8741361a4c3268b04ebd57e29f743e021da6b53639e52e5bbc',
    'aim-9x': '23786ed6078a56136cabbe26be95e64075b509ab5eee796dd65b81ed73025853',
    'aim-7m': '8358e6b41b4d33e46f4ed5d7623bc987b60f6e49e179c0cfaffc72f708f53543',
    'aim-120c': 'c9c5e6009146ba14cc85176f5629c0308f9d915e4d0db4660d383b55a59684a8',
}


def behavior_hash(card):
    retained = {key: value for key, value in card.items() if key not in ('sources', 'simulation_model')}
    return hashlib.sha256(json.dumps(retained, sort_keys=True, separators=(',', ':'),
                                    ensure_ascii=False, allow_nan=False).encode('utf-8')).hexdigest()


class RetainedV2Assets(unittest.TestCase):
    def test_frozen_v2_snapshots_preserve_original_behavior(self):
        frozen = Path(__file__).with_name('weapon-v2')
        for name, expected in ORIGINAL_BEHAVIOR.items():
            with self.subTest(model=name):
                card = json.loads((frozen / (name + '.json')).read_text(encoding='utf-8'))
                components = card['component_models']['components']
                self.assertTrue(components['seeker']['implementation_id'].endswith('.v2'))
                self.assertNotIn('reticle_pattern', components['seeker']['bindings'])
                self.assertNotIn('reticle_design', components['seeker']['bindings'])
                self.assertNotIn('target_detection_v1', components['fuze']['bindings'])
                self.assertEqual(behavior_hash(card), expected)

    def test_current_authored_cards_project_cleanly_to_v2_schema(self):
        source = ROOT/'assets'
        inputs = {name: (source/'stores'/(name+'.json')).read_bytes() for name in ORIGINAL_BEHAVIOR}
        with tempfile.TemporaryDirectory(prefix='m03-v2-fixture-test-', dir='D:/ENV/tmp') as temporary:
            destination = Path(temporary)/'weapon-v2-fixture/share/flightsim'
            GENERATOR.stage(source, destination)
            for name in ORIGINAL_BEHAVIOR:
                with self.subTest(model=name):
                    card = json.loads((destination/'stores'/(name+'.json')).read_text(encoding='utf-8'))
                    components = card['component_models']['components']
                    self.assertTrue(components['seeker']['implementation_id'].endswith('.v2'))
                    self.assertNotIn('reticle_pattern', components['seeker']['bindings'])
                    self.assertNotIn('reticle_design', components['seeker']['bindings'])
                    self.assertNotIn('target_detection_v1', components['fuze']['bindings'])
        for name, original in inputs.items():
            self.assertEqual((source/'stores'/(name+'.json')).read_bytes(), original)


if __name__ == '__main__':
    unittest.main(verbosity=2)
