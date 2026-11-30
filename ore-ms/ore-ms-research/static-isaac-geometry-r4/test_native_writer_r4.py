"""Exercise one-bracket acquisition and the independent evidence gates on CPU."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from capture_sealed_r4 import capture_controls
from native_writer_r4 import capture_single_writer, digest, load, review, write_json
from test_camera_setup import FIXTURE
from test_capture_sealed import SyntheticCapture


class NativeWriterTests(unittest.TestCase):
    def setUp(self):
        scratch = TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.output = Path(scratch.name)
        runtime = SyntheticCapture(self.output, FIXTURE, None)
        capture_controls(self.output, FIXTURE, runtime.position, runtime.control_pair,
                         runtime.resolve_time, runtime.store_frame)

        def render_pair(**settings):
            depth, instances, arrivals = runtime.render_pair(**settings)
            depth.array.dtype.str, instances.array.dtype.str = "<f4", "<u4"
            return depth, instances, arrivals

        capture_single_writer(self.output, probe=runtime.wire, snapshot=runtime.snapshot,
                              resume=runtime.resume, step=runtime.step, native_event=lambda: runtime.event,
                              render_pair=render_pair, resolve_time=runtime.resolve_time,
                              render_product="/Render/Synthetic", monotonic=lambda: runtime.now)
        self.assertEqual(runtime.work.count("step"), 1)
        self.assertEqual(runtime.work.count("render"), 1)

    def test_recomputed_native_and_wire_times(self):
        result = review(self.output)
        self.assertEqual(result["result"], "PASS")
        self.assertEqual(result["raw_clock_callback_count"], 2)
        self.assertEqual(result["ros_stamp_ns"], 100_000_000)

    def test_stale_and_mapping_failures_recomputed_from_resealed_evidence(self):
        path = self.output / "writer-packets.json"
        seal = self.output / "writer-seal.json"
        for fault, expected in (("stale", "stale writer reference"),
                                ("time", "native timestamp disagrees with witnessed step"),
                                ("mismatch", "mismatched writer references")):
            data = load(path)
            original = path.read_bytes()
            with self.subTest(fault=fault):
                if fault == "stale":
                    for packet in data["packets"].values():
                        packet["reference"] = data["watermark"]
                if fault == "time":
                    data["packets"]["depth"]["resolved_native_time_s"] += 1
                if fault == "mismatch":
                    data["packets"]["depth"]["reference"][0] += 1
                write_json(path, data)
                hashes = load(seal)
                hashes[path.name] = digest(path)
                write_json(seal, hashes)
                self.assertEqual((review(self.output)["result"], review(self.output)["gate"]), ("FAIL", expected))
            path.write_bytes(original)

    def test_hash_mismatch_rejected(self):
        (self.output / "writer-depth.raw").write_bytes(b"corrupted")
        with self.assertRaisesRegex(ValueError, "hash mismatch"):
            review(self.output)
