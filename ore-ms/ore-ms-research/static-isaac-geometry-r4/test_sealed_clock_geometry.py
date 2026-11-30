"""Synthetic worker-to-receipt replay with the production journal writer and verifier."""
import json
from pathlib import Path
import shutil
import struct
from tempfile import TemporaryDirectory
import unittest

import clock_geometry_r4 as audit
from explicit_clock_r4 import capture_epochs, seal_cadence
from recorder import append_record
from test_clock_cadence import CadenceRuntime
import test_clock_geometry


class SealedGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        scratch = TemporaryDirectory()
        cls.addClassCleanup(scratch.cleanup)
        cls.acquisition = Path(scratch.name)
        runtime = CadenceRuntime(cls.acquisition, None)
        # The runtime begins with three counted events from setup.
        for sequence in (1, 2, 3):
            append_record(cls.acquisition / "physics-post-steps.jsonl", {
                "sequence": sequence, "dt_s": 0.1, "valid": True, "monotonic_ns": sequence,
            })
        capture_epochs(cls.acquisition, runtime.wire, runtime.snapshot, runtime.resume,
                       runtime.step, runtime.render, monotonic=lambda: runtime.now,
                       cadence=True, native_event=lambda: runtime.event)
        seal_cadence(cls.acquisition)

    def setUp(self):
        geometry = test_clock_geometry.IntegrationTest()
        geometry.setUp()
        self.addCleanup(geometry.doCleanups)
        self.root, self.lock, self.lock_sha = geometry.root, geometry.lock, geometry.lock_sha
        for name in (*audit.JOURNALS, "cadence-result.json"):
            shutil.copyfile(self.acquisition / name, self.root / name)
        rows = list(audit.journal(self.root / "explicit-brackets.jsonl"))
        bindings = {"render_settings": geometry.brackets[0]["render_settings"]}
        for name, tick, bracket in (("issue", 10, geometry.brackets[0]),
                                    ("target", 30, geometry.brackets[-1])):
            stepped = next(row for row in rows if row["bracket"] == tick and row["boundary"] == "after_step")
            bindings[name] = bracket["frame"] | {
                "tick": tick, "native_event_sequence": stepped["native_count"],
                "writer_receipt_monotonic_ns": stepped["monotonic_ns"] + 1,
            }
            survey_path = f"{name}/survey.json"
            self.write(survey_path, self.read(survey_path) | {"pose_native_time_s": stepped["native_time_s"]})
        self.write("endpoint-bindings.json", bindings)
        receipt = self.read("receipt.json")
        receipt["files"]["clock"] = self.entry("clock-raw.jsonl")
        self.write("receipt.json", receipt)

    def read(self, name):
        return audit.receipt.read_json(self.root / name)

    def write(self, name, value):
        (self.root / name).write_bytes(audit.receipt.canonical(value))

    def entry(self, name):
        return {"path": name, "sha256": audit.receipt.digest((self.root / name).read_bytes())}

    def manifest(self):
        self.write("manifest.json", {name: self.entry(name) for name in audit.SEALED_EVIDENCE})
        return self.entry("manifest.json")["sha256"]

    def verify(self, pin=None):
        return audit.verify_bundle(self.root / "manifest.json", pin or self.manifest(),
                                   self.lock, self.lock_sha, synthetic=True)

    def update_seal(self):
        # A rewritten seal and outer manifest still cannot make invalid raw evidence pass.
        summary = self.read("cadence-result.json")
        summary["evidence_sha256"] = {name: self.entry(name)["sha256"] for name in audit.JOURNALS}
        self.write("cadence-result.json", summary)
        receipt = self.read("receipt.json")
        receipt["files"]["clock"] = self.entry("clock-raw.jsonl")
        self.write("receipt.json", receipt)

    def test_direct_worker_journals_admit_frozen_receipt_and_ignore_worker_verdict(self):
        summary = self.read("cadence-result.json")
        self.assertEqual(summary["result"], "PASS")
        baseline = self.verify()
        self.write("cadence-result.json", summary | {"result": "FAIL", "measured_epochs_ns": []})
        self.assertEqual(self.verify(), baseline)
        self.assertEqual(baseline["kind"], "synthetic_test")
        self.assertEqual(baseline["issue_binding"]["issue_ns"], 1_000_000_000)
        self.assertEqual(baseline["issue_binding"]["geometry"]["source_m"], [10, 0, 0])
        self.assertEqual(baseline["target_ns"], 3_000_000_000)

    def test_incomplete_cadence_rejected_with_valid_hashes(self):
        path = self.root / "explicit-brackets.jsonl"
        path.write_bytes(b"".join(path.read_bytes().splitlines(keepends=True)[:-5]))
        self.update_seal()
        with self.assertRaisesRegex(ValueError, "incomplete or misordered cadence brackets"):
            self.verify()

    def test_wrong_callback_rejected_despite_pass_claim(self):
        path = self.root / "clock-raw.jsonl"
        callbacks = list(audit.journal(path))
        # Tick 10 starts with the queued tick 9 callback, then two tick 10 messages.
        callbacks[28]["nanosec"] = 2
        path.write_bytes(b"".join(audit.receipt.canonical(row) for row in callbacks))
        self.update_seal()
        with self.assertRaisesRegex(ValueError, "INVALID_CLOCK_DATA|UNEXPECTED_CLOCK_TIMESTAMP"):
            self.verify()

    def test_wrong_intermediate_cadence_rejected_with_exact_endpoints(self):
        new_time = 1.100000002
        path = self.root / "explicit-brackets.jsonl"
        rows = list(audit.journal(path))
        for row in rows:
            if row["native_time_s"] == 1.1:
                row["native_time_s"] = row["native_monotonic_s"] = new_time
            ports = row["clock"]["graph"]["ports"]
            for key in ports:
                if ports[key] == 1.1:
                    ports[key] = new_time
        path.write_bytes(b"".join(audit.receipt.canonical(row) for row in rows))
        path = self.root / "clock-raw.jsonl"
        rows = list(audit.journal(path))
        for row in rows:
            if row == {"sec": 1, "nanosec": 100_000_000}:
                row["nanosec"] = 100_000_002
        path.write_bytes(b"".join(audit.receipt.canonical(row) for row in rows))
        self.update_seal()
        with self.assertRaisesRegex(ValueError, "frozen cadence"):
            self.verify()

    def test_endpoint_must_name_its_witness_and_have_paired_fresh_references(self):
        name = "endpoint-bindings.json"
        original = self.read(name)
        self.write(name, original | {"issue": original["issue"] | {"native_event_sequence": 14}})
        with self.assertRaisesRegex(ValueError, "does not identify its witnessed step"):
            self.verify()
        self.write(name, original | {"issue": original["issue"] | {"writer_receipt_monotonic_ns": 1}})
        with self.assertRaisesRegex(ValueError, "writer receipt lies outside"):
            self.verify()
        self.write(name, original)
        name = "issue/frame.json"
        frame = self.read(name)
        for reference, error in ((None, "missing native render reference"), ([120, 30], "fresh render reference")):
            with self.subTest(reference=reference):
                association = frame["frame_association"].copy()
                association["depth_reference"] = reference
                self.write(name, frame | {"frame_association": association})
                with self.assertRaisesRegex(ValueError, error):
                    self.verify()

    def test_wrong_instance_buffer_missing_tf_and_inconsistent_survey(self):
        instances = self.root / "issue/instances.u32le"
        original_ids = instances.read_bytes()
        instances.write_bytes(struct.pack("<I", 2) * (33 * 25))
        with self.assertRaisesRegex(ValueError, "invalid first hit"):
            self.verify()
        instances.write_bytes(original_ids)
        tf_path = self.root / "issue/tf.json"
        original_tf = tf_path.read_bytes()
        pin = self.manifest()
        tf_path.unlink()
        with self.assertRaisesRegex(ValueError, "must exist inside bundle"):
            self.verify(pin)
        tf_path.write_bytes(original_tf)
        survey = self.read("issue/survey.json")
        self.write("issue/survey.json", survey | {"pose_native_time_s": 1.1})
        with self.assertRaisesRegex(ValueError, "survey pose"):
            self.verify()
        self.write("issue/survey.json", survey)
        frame = self.read("issue/frame.json")
        frame["camera_local_to_world_usd"][3][0] = 1
        self.write("issue/frame.json", frame)
        with self.assertRaisesRegex(ValueError, "receipt disagrees"):
            self.verify()

    def test_worker_and_external_hashes_both_bind_raw_evidence(self):
        pin = self.manifest()
        raw = self.root / "clock-raw.jsonl"
        raw.write_bytes(raw.read_bytes() + b"\n")
        with self.assertRaisesRegex(ValueError, "evidence file digest mismatch"):
            self.verify(pin)
        with self.assertRaisesRegex(ValueError, "cadence seal does not match"):
            self.verify()

    def test_target_only_change_cannot_leak_into_issue_binding(self):
        baseline = self.verify()
        target = self.root / "target/depth.f32le"
        offset = (12 * 33 + 16) * 4
        value = struct.pack("<I", 0x41200001)
        data = target.read_bytes()
        target.write_bytes(data[:offset] + value + data[offset + 4:])
        receipt = self.read("receipt.json")
        receipt["target"]["pixels"][0]["axial_m"] = struct.unpack("<f", value)[0]
        self.write("receipt.json", receipt)
        changed = self.verify()
        self.assertNotEqual(changed["canonical_receipt_sha256"], baseline["canonical_receipt_sha256"])
        self.assertEqual(changed["issue_binding_sha256"], baseline["issue_binding_sha256"])
        self.assertEqual(changed["issue_binding"], baseline["issue_binding"])
