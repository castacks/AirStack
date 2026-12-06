"""Deterministic synthetic authorization and filesystem fault fixtures."""
from concurrent.futures import ThreadPoolExecutor
import base64
from pathlib import Path
import subprocess
import tempfile
import unittest

from release import Fingerprint, Release, State, digest, durable_record, encoded


DECISION = "RRM-C001-F00/M02-SIL-R81/STAGE-D"


def keypair(directory):
    private, public = directory / "private.pem", directory / "public.pem"
    subprocess.run(["openssl", "genpkey", "-algorithm", "ED25519", "-out", str(private)], check=True)
    subprocess.run(["openssl", "pkey", "-in", str(private), "-pubout", "-out", str(public)], check=True)
    return private, public


def synthetic_envelope(directory, private, payload):
    message = directory / "fixture-signing-input"
    message.write_bytes(encoded(payload))
    signature = subprocess.check_output(
        ["openssl", "pkeyutl", "-sign", "-inkey", str(private), "-rawin", "-in", str(message)]
    )
    return encoded({"payload": payload, "signature": base64.b64encode(signature).decode("ascii")})


class ReleaseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.key_dir = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.key_dir.cleanup)
        cls.private, cls.public = keypair(Path(cls.key_dir.name))

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)
        self.inbox = self.directory / "inbox"
        self.inbox.mkdir()
        self.auth = self.inbox / "stage-d.json"
        self.wall, self.mono = 100, 1000
        self.watched = self.directory / "watched"
        self.watched.write_bytes(b"synthetic configuration")
        manifest = self.directory / "fingerprint.json"
        manifest.write_bytes(encoded({str(self.watched): digest(self.watched.read_bytes())}))
        self.fingerprint = Fingerprint(digest(manifest.read_bytes()), manifest, {self.watched})
        self.release = self.launch("fixture-episode")

    def launch(self, episode, record=durable_record):
        return Release(self.directory, self.auth, episode, self.fingerprint, key=self.public,
                       wall=lambda: self.wall, mono=lambda: self.mono, record=record)

    def publish(self, **changes):
        row = dict(decision=DECISION, episode="fixture-episode",
                   configuration=self.fingerprint.expected, issued_unix_ns=100,
                   expires_unix_ns=150)
        self.auth.write_bytes(synthetic_envelope(self.directory, self.private, {**row, **changes}))

    def ready(self):
        self.release.observe(True)
        self.assertIs(self.release.state, State.STAGE_C_READY)

    def test_default_held_and_ready_do_not_release(self):
        self.publish()
        self.assertIs(self.release.state, State.HELD)
        self.assertFalse(self.release.offer())
        self.assertFalse(self.release.consume(True))
        self.auth.unlink()
        self.ready()
        self.assertFalse(self.release.offer())
        self.assertFalse(self.release.consume(True))
        self.assertFalse((self.directory / "stage-d-released.json").exists())

    def test_valid_one_shot_and_duplicate(self):
        self.ready()
        self.publish()
        self.assertTrue(self.release.offer())
        self.assertIs(self.release.state, State.STAGE_D_RELEASED)
        self.assertTrue((self.directory / "stage-d-released.json").is_file())
        self.assertFalse(self.release.offer())
        self.assertTrue(self.release.consume(True))
        self.assertFalse(self.release.consume(True))
        self.assertFalse(self.release.offer())
        self.assertIs(self.release.state, State.CONSUMED)

    def test_expiry_latches_and_cannot_revive(self):
        self.ready()
        self.publish(expires_unix_ns=105)
        self.wall = 105
        self.assertFalse(self.release.offer())
        self.assertIs(self.release.state, State.EXPIRED)
        self.publish(expires_unix_ns=150)
        self.assertFalse(self.release.offer())

    def test_elapsed_expiry_after_release(self):
        self.ready()
        self.publish(expires_unix_ns=105)
        self.assertTrue(self.release.offer())
        self.mono = 1005
        self.assertFalse(self.release.consume(True))
        self.assertIs(self.release.state, State.EXPIRED)

    def test_wrong_episode(self):
        self.ready()
        self.publish(episode="earlier-episode")
        self.assertFalse(self.release.offer())
        self.assertIs(self.release.state, State.DENIED)

    def test_authorization_predating_stage_c_readiness(self):
        self.wall = 110
        self.ready()
        self.publish(issued_unix_ns=109)
        self.assertFalse(self.release.offer())
        self.assertIs(self.release.state, State.DENIED)

    def test_wrong_fingerprint(self):
        self.ready()
        self.publish(configuration="other")
        self.assertFalse(self.release.offer())
        self.assertIs(self.release.state, State.DENIED)

    def test_bad_signature_or_malformed_payload(self):
        self.ready()
        self.auth.write_text('{"payload": {}, "payload": {}, "signature": ""}')
        self.assertFalse(self.release.offer())
        self.assertIs(self.release.state, State.DENIED)

    def test_unsigned_envelope(self):
        self.ready()
        self.publish()
        raw = self.auth.read_bytes().replace(b'"signature":"', b'"signature":"A')
        self.auth.write_bytes(raw)
        self.assertFalse(self.release.offer())
        self.assertIs(self.release.state, State.DENIED)

    def test_restart_refuses_existing_episode(self):
        self.ready()
        self.publish()
        self.assertTrue(self.release.offer())
        with self.assertRaises(FileExistsError):
            self.launch("new-instance")
        self.assertFalse((self.directory / "stage-d-consumed.json").exists())

    def test_abort_before_release(self):
        self.ready()
        self.publish()
        (self.inbox / "abort").touch()
        self.assertFalse(self.release.offer())
        self.assertIs(self.release.state, State.ABORTED)

    def test_abort_after_release(self):
        self.ready()
        self.publish()
        self.assertTrue(self.release.offer())
        self.release.abort("offline abort fixture")
        self.assertFalse(self.release.consume(True))
        self.assertIs(self.release.state, State.ABORTED)

    def test_dependency_loss_before_consumption(self):
        self.ready()
        self.publish()
        self.assertTrue(self.release.offer())
        self.assertFalse(self.release.consume(False))
        self.assertIs(self.release.state, State.ABORTED)
        self.release.observe(True)
        self.assertFalse(self.release.consume(True))

    def test_concurrent_attempts_consume_at_most_once(self):
        self.ready()
        self.publish()
        with ThreadPoolExecutor(max_workers=4) as pool:
            offered = list(pool.map(lambda _: self.release.offer(), range(8)))
            spent = list(pool.map(lambda _: self.release.consume(True), range(8)))
        self.assertEqual(sum(offered), 1)
        self.assertEqual(sum(spent), 1)

    def test_consumption_persistence_failure_latches(self):
        self.ready()
        self.publish()
        self.assertTrue(self.release.offer())

        def fail(path, value):
            durable_record(path, value)
            raise OSError("synthetic lost durability confirmation")

        self.release.record = fail
        self.assertFalse(self.release.consume(True))
        self.assertTrue((self.directory / "stage-d-consumed.json").exists())
        self.assertIs(self.release.state, State.DENIED)
        self.assertFalse(self.release.consume(True))

    def test_drift_after_offer_denies_consumption(self):
        self.ready()
        self.publish()
        self.assertTrue(self.release.offer())
        self.watched.write_text("changed configuration")
        self.assertFalse(self.release.consume(True))
        self.assertIs(self.release.state, State.DENIED)


if __name__ == "__main__":
    unittest.main()
