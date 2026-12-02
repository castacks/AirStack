"""Exercise the observed transport and independent evidence checks."""

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import verify_capture

HERE = Path(__file__).resolve().parent


class CaptureTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        scratch = tempfile.TemporaryDirectory()
        cls.addClassCleanup(scratch.cleanup)
        cls.folder = Path(scratch.name) / "run"
        subprocess.run([sys.executable, str(HERE / "record.py"), "run", str(cls.folder)], check=True)

    def test_one_local_transfer_and_no_genuine_admission(self):
        result = verify_capture.verify(self.folder)
        self.assertEqual(result["verdict"], "BLOCKED")
        self.assertEqual(result["verified_host_transfers"], 1)
        self.assertEqual(result["genuine_receipts_submitted"], 0)
        self.assertEqual(result["genuine_modalities_admitted"], 0)
        self.assertEqual(result["invalid_controls_eligible"], 0)
        self.assertEqual(result["authored_control_outcomes"], {
            mode: {"ADMITTED": 1, "REJECTED": 5, "UNAVAILABLE": 2} for mode in ("RGB", "LWIR")
        })

    def test_audit_rejects_changed_received_bytes(self):
        path = self.folder / "transport" / "received.csv"
        original = path.read_bytes()
        self.addCleanup(path.write_bytes, original)
        path.write_bytes(original + b"\n")
        with self.assertRaisesRegex(ValueError, "forecast bytes changed"):
            verify_capture.verify(self.folder)

    def test_audit_rejects_wrong_epoch_and_clock_order(self):
        transport = self.folder / "transport"
        path = transport / "arrival.json"
        original = path.read_bytes()
        self.addCleanup(path.write_bytes, original)
        observed = json.loads(original)
        publication = json.loads((transport / "publication.json").read_bytes())
        for override, reason in (
            ({"host_epoch_sha256": "0" * 64}, "different clock epochs"),
            ({"pid": publication["pid"]}, "separate process witness"),
            ({"observed_ns": publication["observed_ns"] - 1}, "clock order invalid"),
        ):
            with self.subTest(reason=reason):
                path.write_text(json.dumps(observed | override))
                with self.assertRaisesRegex(ValueError, reason):
                    verify_capture.verify(self.folder)


if __name__ == "__main__":
    unittest.main()
