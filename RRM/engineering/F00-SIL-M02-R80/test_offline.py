"""Bounded fixtures for the independent evidence review, without target commands."""
import unittest
from unittest.mock import patch

from review_stop import review
import verify


class HeldFingerprintTests(unittest.TestCase):
    def test_mismatch_blocks_without_replacing_reference(self):
        expected = (verify.HERE / "held-fingerprint.json").read_bytes()
        with patch("sys.argv", ["verify.py"]), patch.object(
            verify, "observe", return_value={"held": False}
        ):
            with self.assertRaisesRegex(SystemExit, "HOLD: configuration mismatch"):
                verify.main()
        self.assertEqual((verify.HERE / "held-fingerprint.json").read_bytes(), expected)


class StopEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.row = {
            "approved_bound_s": 3,  # Synthetic fixture value, never a target bound.
            "request_s": 10,
            "acknowledgment_s": 11,
            "descendant_absence_s": 12,
            "operator_ack_observed": True,
            "descendant_absence_observed": True,
            "target_generation_matches": True,
            "independent_monitor_continuous": True,
            "approved_bound_basis_verified": True,
        }

    def test_verified_stop_keeps_restoration_held(self):
        self.assertEqual(review(self.row), "CONTAINMENT_OBSERVED_RESTORATION_HELD")

    def test_any_missing_receipt_keeps_hold(self):
        for key in self.row:
            with self.subTest(key=key):
                row = self.row.copy()
                del row[key]
                self.assertEqual(review(row), "HOLD_UNVERIFIED")

    def test_late_or_misordered_evidence_is_critical(self):
        for key, value in (("descendant_absence_s", 13), ("acknowledgment_s", 9),
                           ("descendant_absence_s", 10.5)):
            with self.subTest(key=key, value=value):
                self.assertEqual(review({**self.row, key: value}), "CRITICAL_HOLD_TIMING")


if __name__ == "__main__":
    unittest.main()
