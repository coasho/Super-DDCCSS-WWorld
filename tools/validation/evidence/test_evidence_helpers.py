"""Positive and negative unit tests for fail-closed evidence helpers (HC-44, HC-47, HC-52)."""

from __future__ import annotations

import copy
import os
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fingerprint as fp  # noqa: E402
import viewer_checks as vc  # noqa: E402


SCRATCH = Path(os.environ.get("TMP", "D:/ENV/tmp" if os.name == "nt" else tempfile.gettempdir()))


class FingerprintTests(unittest.TestCase):
    """HC-44: pre-descent `.codex` exclusion, full binary/plugin/Python/CTest metadata coverage."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix="fsim-evidence-", dir=SCRATCH)
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)

    def _make_build_tree(self) -> tuple[Path, dict]:
        b = self.root / "build"
        (b / "bin").mkdir(parents=True)
        (b / "tests").mkdir(parents=True)
        (b / "examples" / "plugin").mkdir(parents=True)
        (b / "python" / "fsim").mkdir(parents=True)
        (b / "bin" / "flightsim-viewer.exe").write_bytes(b"viewer-v1")
        (b / "tests" / "fsim_tests.exe").write_bytes(b"tests-v1")
        (b / "tests" / "fsim_extra_test.exe").write_bytes(b"extra-v1")
        (b / "examples" / "plugin" / "custom_plugin.dll").write_bytes(b"plugin-v1")
        (b / "python" / "fsim" / "__init__.py").write_text("VALUE = 1\n", encoding="utf-8")
        inv = {
            "tests": [
                {
                    "name": "contracts",
                    "command": ["tests/fsim_contracts_test.exe", "--flag"],
                    "properties": [
                        {"name": "LABELS", "value": ["architecture"]},
                        {"name": "TIMEOUT", "value": 60},
                    ],
                },
                {
                    "name": "training_vision",
                    "command": ["tests/fsim_training_vision_test.exe", "data"],
                    "properties": [
                        {"name": "LABELS", "value": ["render", "vision"]},
                        {"name": "SKIP_RETURN_CODE", "value": 77},
                    ],
                },
            ]
        }
        return b, inv

    def test_prunes_codex_before_descent_and_rejects_codex_root(self):
        (self.root / "visible.txt").write_text("ok", encoding="utf-8")
        (self.root / ".codex" / "nested").mkdir(parents=True)
        (self.root / ".codex" / "nested" / "secret.txt").write_text("never", encoding="utf-8")
        found = [p.as_posix() for p in fp.walk_files_pruned(self.root)]
        self.assertEqual(found, ["visible.txt"])
        with self.assertRaises(ValueError):
            fp.walk_files_pruned(self.root / ".codex")

    def test_fingerprint_detects_every_executed_input_and_ctest_metadata_change(self):
        b, inv = self._make_build_tree()
        base = fp.capture_build_fingerprint(b, inv)
        self.assertEqual(base["sections"]["test_executables"]["count"], 2)
        self.assertEqual(base["sections"]["example_plugins"]["count"], 1)
        self.assertEqual(base["sections"]["staged_python"]["count"], 1)
        self.assertEqual(base["sections"]["ctest_inventory"]["test_count"], 2)

        # Mutate a secondary test executable (previously omitted in HC-11).
        (b / "tests" / "fsim_extra_test.exe").write_bytes(b"extra-v2")
        after_exe = fp.capture_build_fingerprint(b, inv)
        self.assertNotEqual(base["overall_sha256"], after_exe["overall_sha256"])

        # Mutate an example plugin.
        (b / "examples" / "plugin" / "custom_plugin.dll").write_bytes(b"plugin-v2")
        after_plugin = fp.capture_build_fingerprint(b, inv)
        self.assertNotEqual(after_exe["overall_sha256"], after_plugin["overall_sha256"])

        # Mutate staged Python source.
        (b / "python" / "fsim" / "__init__.py").write_text("VALUE = 2\n", encoding="utf-8")
        after_py = fp.capture_build_fingerprint(b, inv)
        self.assertNotEqual(after_plugin["overall_sha256"], after_py["overall_sha256"])

        # Mutate a CTest command argument or property (previously omitted).
        inv_cmd = copy.deepcopy(inv)
        inv_cmd["tests"][0]["command"].append("--extra")
        self.assertNotEqual(
            after_py["sections"]["ctest_inventory"]["sha256"],
            fp.capture_build_fingerprint(b, inv_cmd)["sections"]["ctest_inventory"]["sha256"],
        )
        inv_prop = copy.deepcopy(inv)
        inv_prop["tests"][0]["properties"][1]["value"] = 120
        self.assertNotEqual(
            after_py["sections"]["ctest_inventory"]["sha256"],
            fp.capture_build_fingerprint(b, inv_prop)["sections"]["ctest_inventory"]["sha256"],
        )

    def test_malformed_or_empty_ctest_inventory_fails_closed(self):
        with self.assertRaises(ValueError):
            fp.digest_ctest_inventory({"tests": []})
        with self.assertRaises(ValueError):
            fp.digest_ctest_inventory({"tests": [{"name": "a", "command": [], "properties": []}]})
        with self.assertRaises(ValueError):
            fp.digest_ctest_inventory(
                {
                    "tests": [
                        {"name": "dup", "command": ["a"], "properties": []},
                        {"name": "dup", "command": ["b"], "properties": []},
                    ]
                }
            )


class ViewerCheckTests(unittest.TestCase):
    """HC-47 & HC-52: fail-closed typed demo/reconnect/resize verification."""

    def _valid_demo(self) -> dict:
        return {
            "viewer_exit_code": 0,
            "viewer_pid": 4242,
            "demo_world": "demo-4242",
            "publishers_before": [],
            "publishers_after": [],
            "world_segment_exists_after": False,
            "control_segment_exists_after": False,
            "frame_log_present": True,
            "frame_size": [3840, 2160],
        }

    def _valid_reconnect(self) -> dict:
        frames = [[3840, 2160]] * 8
        return {
            "viewer_exit_code": 0,
            "segment_exists_after": False,
            "phase_old": {"vehicle": "old-one", "steps": 10, "incarnation": 101, "frame_sizes": copy.deepcopy(frames)},
            "phase_new": {"vehicle": "new-one", "steps": 12, "incarnation": 202, "frame_sizes": copy.deepcopy(frames)},
            "events": ["attach", "frame", "frame", "replace", "attach", "frame", "frame"],
        }

    def _valid_resize(self) -> dict:
        sizes = [
            [1600, 900],
            [1280, 720],
            [1280, 720],
            [1920, 1080],
            [1280, 720],
            [1024, 768],
            [1600, 900],
        ]
        return {
            "viewer_exit_code": 0,
            "sim_time_before": 1.5,
            "sim_time_after": 6.2,
            "frame_sizes": copy.deepcopy(sizes),
            "client_sizes": copy.deepcopy(sizes),
            "spreads": [22.4, 21.8, 21.9, 23.1, 21.7, 20.5, 22.3],
        }

    def test_probes_are_fail_closed(self):
        self.assertEqual(vc.parse_tasklist(0, "INFO: No tasks are running which match the specified criteria.\n", "flightsim-demo.exe"), [])
        self.assertEqual(vc.parse_tasklist(0, '"flightsim-demo.exe","1234","Console","1","10,000 K"\n', "flightsim-demo.exe"), [1234])
        # Probe failure, empty output, or wrong image name returns None (never []).
        self.assertIsNone(vc.parse_tasklist(1, "", "flightsim-demo.exe"))
        self.assertIsNone(vc.parse_tasklist(0, "", "flightsim-demo.exe"))
        self.assertIsNone(vc.parse_tasklist(0, '"other.exe","1234","Console","1","10 K"\n', "flightsim-demo.exe"))
        # Segment probe: only ERROR_FILE_NOT_FOUND (2) is released; ERROR_ACCESS_DENIED (5) is None!
        self.assertIs(vc.classify_segment_probe(True, 0), True)
        self.assertIs(vc.classify_segment_probe(False, 2), False)
        self.assertIsNone(vc.classify_segment_probe(False, 5))
        self.assertIsNone(vc.classify_segment_probe(None, 2))

    def test_demo_capture_positive_and_negatives(self):
        self.assertEqual(vc.verify_demo_capture(self._valid_demo()), [])
        # Missing, null, bool-as-int, leaked segment, stray publisher, wrong size.
        for key in list(self._valid_demo()):
            bad = self._valid_demo()
            del bad[key]
            self.assertTrue(vc.verify_demo_capture(bad), f"missing {key} must fail")
            bad_null = self._valid_demo()
            bad_null[key] = None
            self.assertTrue(vc.verify_demo_capture(bad_null), f"null {key} must fail")

        bool_as_int = self._valid_demo()
        bool_as_int["viewer_exit_code"] = False  # isinstance(False, int) is True in Python!
        self.assertTrue(vc.verify_demo_capture(bool_as_int))

        leaked = self._valid_demo()
        leaked["control_segment_exists_after"] = True
        self.assertTrue(vc.verify_demo_capture(leaked))

        wrong_world = self._valid_demo()
        wrong_world["demo_world"] = "demo-9999"
        self.assertTrue(vc.verify_demo_capture(wrong_world))

    def test_reconnect_positive_and_order_negatives(self):
        self.assertEqual(vc.verify_reconnect_check(self._valid_reconnect()), [])

        # Late reattach (frames directly after replace without reattach) must fail!
        late_reattach = self._valid_reconnect()
        late_reattach["events"] = ["attach", "frame", "replace", "frame", "attach", "frame"]
        self.assertTrue(vc.verify_reconnect_check(late_reattach))

        # No replacement, double replacement, missing phase2 frames.
        for bad_events in (
            ["attach", "frame", "frame"],
            ["attach", "frame", "replace", "attach", "frame", "replace", "attach", "frame"],
            ["attach", "frame", "replace", "attach"],
            ["frame", "attach", "replace", "attach", "frame"],
        ):
            rec = self._valid_reconnect()
            rec["events"] = bad_events
            self.assertTrue(vc.verify_reconnect_check(rec), f"bad events {bad_events} must fail")

        same_inc = self._valid_reconnect()
        same_inc["phase_new"]["incarnation"] = same_inc["phase_old"]["incarnation"]
        self.assertTrue(vc.verify_reconnect_check(same_inc))

        zero_inc = self._valid_reconnect()
        zero_inc["phase_old"]["incarnation"] = 0
        self.assertTrue(vc.verify_reconnect_check(zero_inc))

    def test_resize_hc52_positive_and_all_four_false_accept_negatives(self):
        self.assertEqual(vc.verify_resize_capture(self._valid_resize()), [])

        # HC-52 exact reproduced false accepts: missing/empty/short size arrays & 1-element spread array!
        missing_sizes = self._valid_resize()
        del missing_sizes["frame_sizes"]
        self.assertTrue(vc.verify_resize_capture(missing_sizes))

        empty_sizes = self._valid_resize()
        empty_sizes["frame_sizes"] = []
        self.assertTrue(vc.verify_resize_capture(empty_sizes))

        short_sizes = self._valid_resize()
        short_sizes["frame_sizes"] = short_sizes["frame_sizes"][:3]
        self.assertTrue(vc.verify_resize_capture(short_sizes))

        one_spread = self._valid_resize()
        one_spread["spreads"] = [22.4]
        self.assertTrue(vc.verify_resize_capture(one_spread))

        # Client mismatch, blank frame, bool spread, non-advancing sim time.
        mismatch = self._valid_resize()
        mismatch["client_sizes"][3] = [1920, 1000]
        self.assertTrue(vc.verify_resize_capture(mismatch))

        blank = self._valid_resize()
        blank["spreads"][2] = 0.0
        self.assertTrue(vc.verify_resize_capture(blank))

        bool_spread = self._valid_resize()
        bool_spread["spreads"][0] = True
        self.assertTrue(vc.verify_resize_capture(bool_spread))

        frozen = self._valid_resize()
        frozen["sim_time_after"] = frozen["sim_time_before"]
        self.assertTrue(vc.verify_resize_capture(frozen))


if __name__ == "__main__":
    unittest.main()
