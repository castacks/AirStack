"""Focused replay tests using independent decisions and byte-level reproduction."""

import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import audit

HERE = Path(__file__).resolve().parent


class ReplayTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        directory = tempfile.TemporaryDirectory()
        cls.addClassCleanup(directory.cleanup)
        cls.root = Path(directory.name)
        cls.evidence = cls.root / "primary"
        subprocess.run([sys.executable, str(HERE / "replay.py"), str(cls.evidence)], check=True)

    def test_acceptance_and_control_counts(self):
        summary = audit.audit(self.evidence)
        self.assertEqual(summary["verdict"], "BLOCKED")
        self.assertEqual(summary["genuine_modalities_matched"], 0)
        self.assertEqual(summary["invalid_controls_eligible"], 0)
        self.assertEqual(summary["authored_control_outcomes"],
                         {mode: {"ADMITTED": 1, "REJECTED": 5, "UNAVAILABLE": 2}
                          for mode in ("RGB", "LWIR")})

    def test_future_field_rejected_by_frozen_issue_reader(self):
        source = self.evidence / "prefix" / "issues.csv"
        invalid = self.root / "issue_with_future.csv"
        with source.open(newline="") as original, invalid.open("w", newline="") as handle:
            header, row = csv.reader(original)
            csv.writer(handle).writerows([header + ["future_state"], row + ["synthetic-placeholder"]])
        result = subprocess.run(
            [sys.executable, "-IB", str(HERE / "producer.py"), str(self.root),
             "--forecast-from", str(invalid)],
            capture_output=True, check=False,
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn(b"unexpected input columns", result.stderr)
        self.assertFalse((self.root / "forecast.csv").exists())

    def test_independent_audit_rejects_an_altered_decision(self):
        path = self.evidence / "authored-controls" / "LWIR" / "wrong_path" / "result.json"
        observed = path.read_bytes()
        try:
            falsified = json.loads(observed)
            falsified["status"] = "ADMITTED"
            path.write_text(json.dumps(falsified))
            with self.assertRaisesRegex(ValueError, "unexpected result in LWIR/wrong_path"):
                audit.audit(self.evidence)
        finally:
            path.write_bytes(observed)

    def test_fresh_process_replay_is_byte_identical(self):
        repeat = self.root / "repeat"
        subprocess.run([sys.executable, str(HERE / "replay.py"), str(repeat)], check=True)

        def files(folder):
            return {path.relative_to(folder): path.read_bytes()
                    for path in folder.rglob("*") if path.is_file()}

        self.assertEqual(files(self.evidence), files(repeat))
        self.assertEqual(audit.audit(self.evidence), audit.audit(repeat))


if __name__ == "__main__":
    unittest.main()
