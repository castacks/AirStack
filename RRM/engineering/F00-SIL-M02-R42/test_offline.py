"""Only hermetic subprocess/file fixtures; never source the full entrypoint."""
from pathlib import Path
import subprocess
import tempfile
import unittest

from verify_archive import verify

ROOT = Path(__file__).resolve().parents[3]
EVIDENCE = ROOT / "RRM/evidence/F00-SIL-M02-R42"
ARCHIVE = ROOT / "RRM/evidence/F00-SIL-M02-R37/rrm-matched-r37-linux-x86_64.tar.gz"


class StartupHold(unittest.TestCase):
    def exercise(self, updates):
        # This is the exact observed branch, with inert substitutes for its calls.
        # No Docker socket, ROS import, complete entrypoint, or lifecycle operation.
        with tempfile.TemporaryDirectory(prefix="rrm-r42-fixture-") as directory:
            d = Path(directory)
            fake = d / "airstack.sh"
            fake.write_text('#!/bin/bash\nprintf "up:%s\\n" "$*" >> "$CALLS"\n')
            fake.chmod(0o700)
            calls = d / "calls"
            script = ('log() { :; }\n'
                      'reconcile_isaac_clock_epoch() { echo reconcile >> "$CALLS"; }\n'
                      + (EVIDENCE / "baked-start-hold-block.sh").read_text())
            env = {"PATH": "/usr/bin:/bin", "CALLS": str(calls),
                   "COMPOSE_PROFILES": "fixture", "NUM_ROBOTS": "1",
                   "ISAAC_SIM_LIVESTREAM": "false", **updates}
            subprocess.run(["/bin/bash", "-eu", "-c", script], cwd=d,
                           env=env, check=True, timeout=2, capture_output=True)
            return calls.read_text().splitlines() if calls.exists() else []

    def test_explicit_hold_skips_compose_and_reconcile(self):
        self.assertEqual(self.exercise({"OSMO_AIRSTACK_UP": "false"}), [])

    def test_hold_also_works_with_autolaunch_true(self):
        self.assertEqual(self.exercise({"OSMO_AIRSTACK_UP": "false", "AUTOLAUNCH": "true"}), [])

    def test_default_launches_and_reconciles(self):
        self.assertEqual(self.exercise({}), ["up:up", "reconcile"])

    def test_autolaunch_false_is_not_a_container_start_hold(self):
        self.assertEqual(self.exercise({"AUTOLAUNCH": "false"}), ["up:up", "reconcile"])


class ArchiveIntegrity(unittest.TestCase):
    def test_actual_r37_archive_and_every_member(self):
        self.assertGreater(verify(ARCHIVE)["verified_members"], 10)

    def test_truncated_archive_rejected_before_use(self):
        with tempfile.TemporaryDirectory() as d:
            damaged = Path(d) / "truncated.tar.gz"
            damaged.write_bytes(ARCHIVE.read_bytes()[:-64])
            with self.assertRaisesRegex(ValueError, "digest mismatch"):
                verify(damaged)

    def test_modified_archive_rejected_before_use(self):
        with tempfile.TemporaryDirectory() as d:
            damaged = Path(d) / "modified.tar.gz"
            data = bytearray(ARCHIVE.read_bytes())
            data[len(data) // 2] ^= 1
            damaged.write_bytes(data)
            with self.assertRaisesRegex(ValueError, "digest mismatch"):
                verify(damaged)


if __name__ == "__main__":
    unittest.main(verbosity=2)
