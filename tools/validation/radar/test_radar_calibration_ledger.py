"""Verify B-66 17-radar hardware accuracy provenance ledger against live assets/payloads/*.json."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import unittest


REPO = Path(__file__).resolve().parents[3]
LEDGER_PATH = REPO / "docs" / "data" / "radar-calibration-ledger.json"
PAYLOADS_DIR = REPO / "assets" / "payloads"


class RadarCalibrationLedgerTest(unittest.TestCase):
    def test_all_17_air_radar_cards_match_live_hashes_and_honest_calibration_status(self):
        self.assertTrue(LEDGER_PATH.is_file(), f"missing ledger: {LEDGER_PATH}")
        ledger = json.loads(LEDGER_PATH.read_text(encoding="utf-8"))
        self.assertEqual(ledger.get("schema"), "fsim.sim-m01.radar-calibration-ledger.v1")
        self.assertEqual(ledger.get("backlog_item"), "B-66")

        live_cards: dict[str, tuple[Path, str]] = {}
        for path in sorted(PAYLOADS_DIR.glob("*.json")):
            doc = json.loads(path.read_text(encoding="utf-8"))
            if doc.get("family") == "air_radar":
                canonical = path.read_bytes().replace(b"\r\n", b"\n")
                live_cards[doc["id"]] = (path, hashlib.sha256(canonical).hexdigest())

        self.assertEqual(len(live_cards), 17, "expected 17 maintained air_radar payload cards")
        self.assertEqual(ledger.get("total_air_radar_cards"), 17)

        records = ledger.get("records")
        self.assertIsInstance(records, list)
        self.assertEqual(len(records), 17)

        seen: set[str] = set()
        calibrated_count = 0
        for row in records:
            cid = row.get("card_id")
            self.assertIn(cid, live_cards, f"unknown card_id in ledger: {cid}")
            self.assertNotIn(cid, seen, f"duplicate card_id in ledger: {cid}")
            seen.add(cid)

            path, expected_sha = live_cards[cid]
            self.assertEqual(row.get("card_path"), f"assets/payloads/{path.name}")
            self.assertEqual(row.get("card_sha256"), expected_sha, f"stale SHA-256 for {cid}")

            is_cal = row.get("equipment_calibrated")
            self.assertIsInstance(is_cal, bool)
            if is_cal:
                calibrated_count += 1
                self.assertIsNotNone(
                    row.get("equipment_calibration_receipt"),
                    f"{cid}: calibrated=true requires an independent hardware receipt",
                )
            else:
                self.assertEqual(row.get("status"), "engineering-complete-uncalibrated")
                self.assertIsNone(row.get("equipment_calibration_receipt"))

            tc = row.get("theoretical_cross_check", {})
            for key in (
                "estimated_beamwidth_3db_deg",
                "thermal_monopulse_sigma_deg_at_13db",
                "authored_angle_floor_deg",
                "floor_ratio_to_thermal_13db",
            ):
                val = tc.get(key)
                self.assertIsInstance(val, (int, float), f"{cid}: missing numeric {key}")
                self.assertTrue(math.isfinite(val) and val > 0.0, f"{cid}: non-positive {key}={val}")

            self.assertIsInstance(row.get("public_provenance_boundary"), str)
            self.assertTrue(len(row["public_provenance_boundary"]) >= 40)

        self.assertEqual(seen, set(live_cards))
        self.assertEqual(ledger.get("calibrated_count"), calibrated_count)
        self.assertEqual(ledger.get("uncalibrated_count"), 17 - calibrated_count)


if __name__ == "__main__":
    unittest.main()
