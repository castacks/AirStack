"""Offline positive and negative controls. No Isaac imports or startup."""

import json
from pathlib import Path
import shutil
import struct
import tempfile
import unittest
from unittest.mock import patch

import persist
from verify import HERE, K, POSE, STAGE_SHA256, SLOTS, TARGET, WIDTH, digest, load, verify, write


class CaptureTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        shutil.copyfile(HERE / "stage.usda", self.root / "stage.usda")
        write(self.root / "run.json", dict(source="offline-test", approval="test-only", run_id="test",
                                          stage_sha256=STAGE_SHA256, warmup_watermark=[40, 30]))
        write(self.root / "warmup.json", [
            dict(begin_ns=1, end_ns=8, depth_reference=None, instance_reference=None),
            dict(begin_ns=8, end_ns=9, depth_reference=[40, 30], instance_reference=[40, 30]),
        ])
        for frame_number, (name, distance) in enumerate(SLOTS, 41):
            start = 10 * (frame_number - 40)
            folder = self.root / name
            folder.mkdir()
            survey = dict(meters_per_unit=1, up_axis="Z", renderable_prims=[TARGET], intrinsics_native=K,
                          camera="/World/ReceiptCamera", camera_product="/World/ReceiptCamera",
                          render_product="/Render/Product", projection="perspective", clipping_m=[.1, 16],
                          camera_local_to_world_usd=POSE,
                          vertices_m=[[-2, distance, -1], [2, distance, -1],
                                      [2, distance, 3], [-2, distance, 3]])
            write(folder / "survey-before.json", survey)
            write(folder / "survey-after.json", survey)
            flags = [distance*abs(x-16) < 40 and distance*abs(y-12) < 40
                     for y in range(25) for x in range(33)]
            (folder / "depth.f32le").write_bytes(struct.pack("<825f", *(distance if hit else float("inf")
                                                                      for hit in flags)))
            (folder / "instances.u32le").write_bytes(struct.pack("<825I", *(1 if hit else 0 for hit in flags)))
            write(folder / "frame.json", dict(depth_reference=[frame_number, 30],
                                             instance_reference=[frame_number, 30],
                                             dispatcher_reference=[frame_number, 30],
                                             render_product="/Render/Product", timeline_s=.1,
                                             id_to_labels={"1": TARGET},
                                             step_begin_ns=start, step_end_ns=start+10, writer_arrival_ns=[start+5, start+6],
                                             new_frame_events=[dict(ns=start+7, numerator=frame_number, status=0,
                                                                    progression=1, product_handle=123)]))
            self.refresh_hashes(folder)

    def refresh_hashes(self, folder):
        frame = load(folder / "frame.json")
        frame["buffer_sha256"] = {name: digest(folder / name) for name in ("depth.f32le", "instances.u32le")}
        write(folder / "frame.json", frame)

    def test_exact_full_frame(self):
        result = verify(self.root, allow_test=True)
        self.assertEqual((result["verdict"], result["total_pixels"], result["valid_target_depths"]),
                         ("PASS", 825, 25))
        with self.assertRaisesRegex(ValueError, "capture source"):
            verify(self.root)

    def test_new_identifier_stale_scene(self):
        for name in ("depth.f32le", "instances.u32le"):
            shutil.copyfile(self.root / "near-before" / name, self.root / "science" / name)
        self.refresh_hashes(self.root / "science")
        with self.assertRaisesRegex(ValueError, "rendered geometry witness"):
            verify(self.root, allow_test=True)

    def test_wrong_survey(self):
        file = self.root / "science" / "survey-before.json"
        data = load(file)
        data["vertices_m"][0][0] = -1
        write(file, data)
        with self.assertRaisesRegex(ValueError, "wrong surveyed target"):
            verify(self.root, allow_test=True)

    def test_wrong_completion(self):
        path = self.root / "science" / "frame.json"
        data = load(path)
        data["new_frame_events"] = []
        write(path, data)
        with self.assertRaisesRegex(ValueError, "missing or ambiguous completed"):
            verify(self.root, allow_test=True)

    def test_corrupted_buffer(self):
        path = self.root / "science" / "depth.f32le"
        data = bytearray(path.read_bytes())
        data[80] ^= 1
        path.write_bytes(data)
        with self.assertRaisesRegex(ValueError, "digest mismatch"):
            verify(self.root, allow_test=True)

    def test_valid_provenance_wrong_slant_and_support(self):
        folder = self.root / "science"
        path = folder / "depth.f32le"
        data = bytearray(path.read_bytes())
        struct.pack_into("<f", data, (10 * WIDTH + 14) * 4, 15.0011)
        path.write_bytes(data)
        path = folder / "instances.u32le"
        data = bytearray(path.read_bytes())
        struct.pack_into("<I", data, (10 * WIDTH + 13) * 4, 1)
        path.write_bytes(data)
        self.refresh_hashes(folder)
        result = verify(self.root, allow_test=True)
        self.assertEqual(result["verdict"], "FAIL")
        self.assertEqual(result["mask_disagreements"], [[13, 10]])
        self.assertGreater(result["max_slant_error_m"], .001)


class PersistenceTest(unittest.TestCase):
    def test_failed_exports_do_not_mark_complete(self):
        with tempfile.TemporaryDirectory() as temp:
            base = Path(temp)
            source = base / "source"
            source.mkdir()
            (source / "preflight.json").write_text(json.dumps({"source": "offline-test"}))
            receipt = base / "receipt.json"
            with patch.object(persist, "copy", side_effect=ValueError("failed persistent transfer")):
                with self.assertRaisesRegex(ValueError, "failed persistent transfer"):
                    persist.publish(source, str(base), "failed", receipt, "offline-test")
            self.assertFalse(receipt.exists())

            def corrupt(origin, destination):
                if str(destination).endswith("/readback.zip"):
                    Path(destination).write_bytes(b"corrupted")
                else:
                    shutil.copyfile(origin, destination)

            with patch.object(persist, "copy", side_effect=corrupt):
                with self.assertRaisesRegex(ValueError, "readback mismatch"):
                    persist.publish(source, str(base), "corrupt", receipt, "offline-test")
            self.assertFalse(receipt.exists())
            self.assertFalse((base / "corrupt.verified.json").exists())

    def test_readback_on_local_transport(self):
        with tempfile.TemporaryDirectory() as temp:
            base = Path(temp)
            source = base / "source"
            source.mkdir()
            (source / "preflight.json").write_text(json.dumps({"source": "offline-test"}))
            receipt = base / "receipt.json"
            record = persist.publish(source, str(base), "test", receipt, "offline-test")
            self.assertEqual(load(receipt), load(base / "test.verified.json"))
            self.assertEqual(record["sha256"], digest(base / "test.zip"))


if __name__ == "__main__":
    unittest.main()
