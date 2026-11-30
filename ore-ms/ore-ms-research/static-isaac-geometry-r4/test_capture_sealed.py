"""Offline producer-to-verifier checks with explicitly synthetic sensor packets."""
import json
import struct
import unittest
from unittest.mock import patch

from capture_r4 import write_frame
import capture_sealed_r4 as producer
from clock_geometry_r4 import journal, receipt, verify_bundle
from readiness import Packet
from recorder import HEIGHT, TARGET, WIDTH, append_record
from review_r4 import digest
from test_camera_setup import USD_MATRIX
from test_clock_cadence import CadenceRuntime
from test_readiness import Array
import test_verify


class SyntheticCapture(CadenceRuntime):
    """The real recorder and verifier run around these synthetic sensor boundaries."""
    def __init__(self, output, fixture, fault):
        super().__init__(output, fault)
        self.fixture = fixture
        self.distance = 10
        self.references = {}
        self.control_calls = 0
        self.tf_calls = []
        for sequence in (1, 2, 3):
            append_record(output / "physics-post-steps.jsonl", {
                "sequence": sequence, "dt_s": 0.1, "valid": True, "monotonic_ns": sequence,
            })

    def position(self, metres):
        self.distance = metres

    def control_pair(self):
        self.control_calls += 1
        self.references[(self.control_calls, 30)] = self.control_calls / 10
        return self.pair((self.control_calls, 30))

    def pair(self, ref):
        value = struct.pack("<f", self.distance)
        if self.wire.steps == 30 and self.fault == "target_only":
            value = struct.pack("<I", 0x41200001)
        depth = Array("float32", value * (WIDTH * HEIGHT))
        ids = Array("uint32", struct.pack("<I", 1) * (WIDTH * HEIGHT))
        return Packet(ref, depth), Packet(ref, ids, {"1": TARGET})

    def render_pair(self, **settings):
        if settings != producer.RENDER_SETTINGS:
            raise AssertionError("wrong render settings")
        self.render()
        tick = self.wire.steps
        ref = (tick + 100, 30)
        self.references[ref] = self.state["native_time_s"]
        if tick == 10 and self.fault == "stale":
            ref = (109, 30)
        depth, ids = self.pair(ref)
        if tick == 10 and self.fault == "references":
            ids.reference = (111, 30)
        if tick == 10 and self.fault == "early_delivery":
            return depth, ids, (self.host_ns - 1, self.host_ns + 1)
        return depth, ids, (self.host_ns + 1, self.host_ns + 2)

    def resolve_time(self, ref):
        native = self.references[ref]
        return native + 0.01 if ref == (110, 30) and self.fault == "native_time" else native

    def store_frame(self, folder, frame):
        native = frame.association["rendering_time_s"]
        distance = 11 if self.fault == "survey" and folder.name == "issue" else self.distance
        survey = {
            "simulation_clock_ns": None, "pose_native_time_s": native,
            "meters_per_unit": 1, "up_axis": "Z",
            "renderable_prims": [TARGET],
            "vertices_m": [[-2, distance, -1], [2, distance, -1], [2, distance, 3], [-2, distance, 3]],
        }
        write_frame(folder, frame, USD_MATRIX, survey, product="/Render/Synthetic",
                    intrinsics=[[20, 0, 16.5], [0, 20, 12.5], [0, 0, 1]], mode="synthetic_test")
        return native

    def query_tf(self, pose, stamp):
        self.tf_calls.append((pose, stamp))
        if self.fault == "missing_tf":
            raise RuntimeError("timed out waiting for exact-time camera TF")
        transform = {"parent": self.fixture["stage_frame"], "child": self.fixture["camera_frame"],
                     "stamp_ns": stamp}
        pose = {key: self.fixture[key] for key in ("origin_m", "optical_to_stage")}
        return {**transform, **pose, "requested_stamp_ns": stamp, "published": {**transform, "pose": pose}}


class ProducerTests(unittest.TestCase):
    def run_producer(self, fault=None, *, error=None, remove_boundary=False):
        base = test_verify.ReceiptTest()
        base.setUp()
        self.addCleanup(base.doCleanups)
        lock_sha = base.write()
        base.receipt_path.unlink()
        output = base.folder
        capture = SyntheticCapture(output, base.fixture, fault)
        producer.capture_controls(output, base.fixture, capture.position, capture.control_pair,
                                  capture.resolve_time, capture.store_frame)
        self.assertEqual(capture.distance, 10)
        self.assertEqual(capture.control_calls, 2)
        original_seal = producer.seal_cadence

        def seal(path):
            if remove_boundary:
                target = path / "explicit-brackets.jsonl"
                target.write_bytes(b"".join(target.read_bytes().splitlines(keepends=True)[:-1]))
            original_seal(path)

        def execute():
            return producer.capture_sealed(
                output, base.fixture, base.lock_path, lock_sha, probe=capture.wire,
                snapshot=capture.snapshot, resume=capture.resume, step=capture.step,
                native_event=lambda: capture.event, render_pair=capture.render_pair,
                resolve_time=capture.resolve_time, store_frame=capture.store_frame,
                query_tf=capture.query_tf, render_product="/Render/Synthetic", synthetic=True,
                monotonic=lambda: capture.now,
            )

        manifest = output / "manifest.json"
        with patch.object(producer, "seal_cadence", seal):
            if error:
                with self.assertRaisesRegex((ValueError, RuntimeError), error):
                    execute()
                self.assertFalse(manifest.exists())
                return capture, output
            result = execute()
        manifest_sha = digest(manifest)
        self.assertEqual(verify_bundle(manifest, manifest_sha, base.lock_path, lock_sha, synthetic=True), result)
        self.assertEqual(result["kind"], "synthetic_test")
        record = json.loads((output / "producer-result.json").read_bytes())
        self.assertEqual(record["manifest_sha256"], manifest_sha)
        return base, result, capture

    def test_producer_reaches_frozen_receipt_and_issue_binding(self):
        base, result, capture = self.run_producer()
        data = json.loads(base.receipt_path.read_bytes())
        self.assertEqual(data["clock"]["samples_ns"], list(range(1_000_000_000, 3_000_000_001, 100_000_000)))
        self.assertEqual(capture.work.count("step"), 30)
        self.assertEqual(capture.tf_calls, [(1.0, 1_000_000_000), (3.0, 3_000_000_000)])
        self.assertEqual(result["issue_binding"]["issue_ns"], 1_000_000_000)
        self.assertEqual(result["issue_binding"]["geometry"]["source_m"], [10, 0, 0])

    def test_bad_writer_evidence_stops_at_issue(self):
        for fault, error in (("stale", "stale"), ("references", "FRAME_MISMATCH"),
                             ("early_delivery", "delivery predates"),
                             ("native_time", "different native time")):
            with self.subTest(fault=fault):
                capture, output = self.run_producer(fault, error=error)
                self.assertEqual(capture.work.count("step"), 10)
                self.assertFalse((output / "target").exists())

    def test_tf_and_survey_fail_closed(self):
        self.run_producer("missing_tf", error="exact-time camera TF")
        self.run_producer("survey", error="endpoint survey or camera evidence disagrees")

    def test_incomplete_acquisition_journal_blocks_admission(self):
        self.run_producer(remove_boundary=True, error="incomplete or misordered cadence brackets")

    def test_first_exact_cadence_violation_retains_witnesses(self):
        capture, output = self.run_producer("historical_gap", error="cadence stopped: NONEXACT_INTERVAL")
        self.assertEqual(capture.work.count("step"), 11)
        gates = list(journal(output / "explicit-gates.jsonl"))
        self.assertEqual(gates[-1]["status"], "NONEXACT_INTERVAL")
        self.assertEqual(gates[-1]["measured_ns"], 100_000_002)
        self.assertEqual(capture.tf_calls, [])

    def test_verifier_rejects_corruption_after_producer_seal(self):
        base, _, _ = self.run_producer()
        manifest = base.folder / "manifest.json"
        pin = digest(manifest)
        journal_path = base.folder / "clock-raw.jsonl"
        original = journal_path.read_bytes()
        journal_path.write_bytes(original + b"\n")
        with self.assertRaisesRegex(ValueError, "evidence file digest mismatch"):
            verify_bundle(manifest, pin, base.lock_path, digest(base.lock_path), synthetic=True)
        journal_path.write_bytes(original)
        seal = base.folder / "cadence-result.json"
        summary = receipt.read_json(seal)
        summary["evidence_sha256"]["clock-raw.jsonl"] = "0" * 64
        seal.write_bytes(receipt.canonical(summary))
        files = receipt.read_json(manifest)
        files["cadence-result.json"]["sha256"] = digest(seal)
        manifest.write_bytes(receipt.canonical(files))
        with self.assertRaisesRegex(ValueError, "cadence seal does not match"):
            verify_bundle(manifest, digest(manifest), base.lock_path, digest(base.lock_path), synthetic=True)

    def test_valid_target_perturbation_keeps_issue_binding(self):
        _, baseline, _ = self.run_producer()
        _, changed, _ = self.run_producer("target_only")
        self.assertNotEqual(baseline["canonical_receipt_sha256"], changed["canonical_receipt_sha256"])
        self.assertEqual(baseline["issue_binding_sha256"], changed["issue_binding_sha256"])
        self.assertEqual(baseline["issue_binding"], changed["issue_binding"])
