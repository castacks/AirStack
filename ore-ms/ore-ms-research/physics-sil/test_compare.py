"""Checks of numerical plumbing. Unit probes are never admitted as Isaac evidence."""

import json
import math
import os
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import compare as subject
from inventory import NOMINAL, PINNED, inventory, pinned


def ratios(t):
    # Algebra probe with unequal additive baselines to catch a missing dark subtraction.
    states = {"clear_off": .2, "clear_on": 1.2, "fog_off": .11, "fog_on": t + .11}
    return {(i, key): value for i in range(4) for key, value in states.items()}


class NumericalTests(unittest.TestCase):
    def test_frozen_m02_direct_term_and_independent_power_law(self):
        beta, forecast = subject.predict(.75, 5.0, 10.0)
        self.assertAlmostEqual(beta, .05753641449035618)
        self.assertAlmostEqual(forecast, .75**2)
        self.assertAlmostEqual(subject.predict(.75, 5.0, 9.999)[1], .75**(9.999 / 5))

    def test_dark_subtraction_and_repeatability(self):
        self.assertAlmostEqual(subject.transmission(ratios(.75))[0], .75)
        broken = ratios(.75) | {(0, "fog_on"): .5}
        with self.assertRaisesRegex(ValueError, "repeatability"):
            subject.transmission(broken)
        with self.assertRaisesRegex(ValueError, "source-subtracted"):
            subject.transmission(ratios(.75) | {(0, "clear_on"): .2})

    def test_residual_envelopes_resolve_three_scientific_verdicts(self):
        for bounds, result in (((.548, .565), "PASS"), ((.585, .60), "FAIL"), ((.50, .52), "FAIL"),
                               ((.557, .584), "NOT YET TESTABLE")):
            self.assertEqual(subject.judge((.55, .56), bounds)[0], result)

    def test_byte_order_center_selection_overflow_and_size(self):
        pixels = bytearray(2 * 25 * 33 * 4)
        index = 2 * ((12 * 33 + 16) * 4 + 1)
        struct.pack_into("<e", pixels, index + 2, .875)
        struct.pack_into("<e", pixels, index, .3125)
        self.assertEqual(subject.pixel(pixels), .3125)
        with self.assertRaisesRegex(ValueError, "buffer size"):
            subject.pixel(pixels[:-2])
        for value in (math.nan, math.inf, 65504, -1):
            struct.pack_into("<e", pixels, index, value)
            with self.assertRaisesRegex(ValueError, "invalid or saturated"):
                subject.pixel(pixels)


class BindingTests(unittest.TestCase):
    def setUp(self):
        self.setup = {"origin": "unit_fixture", "session": "unit-test-only", "render_product": "fixture",
                      "attenuation_state": "unit-fog", "witness_sha256": "f" * 64}
        self.frame = {"id": "test", "block": 0, "state": "fog_on", "attenuation_state": "unit-fog",
                      "sequence": 5, "packet_reference": [10662, 30],
                      "native_time_hex": (.5000000074505806).hex()}
        self.witness = self.frame | {"witness_sha256": "f" * 64, "committed_state_verified": True,
                                     "fresh_render_verified": True}

    def test_independent_time_and_effective_state_matching(self):
        self.assertEqual(subject.bind_frame(self.frame, self.witness, self.setup), ((10662, 30), .5000000074505806))
        for change in ({"packet_reference": [10663, 30]}, {"native_time_hex": .5.hex()}, {"sequence": 6},
                       {"witness_sha256": "e" * 64}, {"fresh_render_verified": False}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                subject.bind_frame(self.frame, self.witness | change, self.setup)
        wrong = {"attenuation_state": "changed-fog"}
        with self.assertRaisesRegex(ValueError, "attenuation state"):
            subject.bind_frame(self.frame | wrong, self.witness | wrong, self.setup)

    def test_roster_and_stale_frame_controls_with_non_native_test_bytes(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "frames").mkdir()
            frames = [self.frame | {"id": f"test{i}", "state": state, "block": block, "sequence": i,
                                    "packet_reference": [i, 30],
                                    "attenuation_state": "clear" if state.startswith("clear") else "unit-fog"}
                      for i, (block, state) in enumerate((b, s) for b in range(4) for s in subject.PLAN["states"])]
            witness_extras = {key: self.witness[key] for key in ("witness_sha256", "committed_state_verified", "fresh_render_verified")}
            byte_probe = bytes(2 * 25 * 33 * 4)
            for frame in frames:
                (root / f"frames/{frame['id']}.rgba16f").write_bytes(byte_probe)

            def write(records):
                for name, data in (("frames.json", records), ("witness.json", [f | witness_extras for f in records])):
                    (root / name).write_text(json.dumps(data))
                files = {str(p.relative_to(root)): subject.digest(p.read_bytes()) for p in root.rglob("*")
                         if p.is_file() and p.name != "manifest.json"}
                (root / "manifest.json").write_text(json.dumps(self.setup | {"role": "reference", "setup_sha256": "a", "files": files}))

            write(frames)
            series, refs, _, _ = subject.bundle(root, "reference", self.setup, "a")
            self.assertEqual(len(series), 16)
            self.assertEqual(len(refs), 16)
            write(frames[:-1])
            with self.assertRaisesRegex(ValueError, "complete, unique"):
                subject.bundle(root, "reference", self.setup, "a")
            write([frames[0] | {"packet_reference": [1, 30]}, *frames[1:]])
            with self.assertRaisesRegex(ValueError, "stale frame"):
                subject.bundle(root, "reference", self.setup, "a")

    def test_unchanged_lock_and_disjoint_holdout(self):
        with TemporaryDirectory() as temp:
            lock = Path(temp) / "predictions.json"
            issued = {"setup_sha256": "a", "prediction_envelope_T": [.55, .565]}
            short = issued, {(1, 2)}, [(16, .5)], self.setup, .001
            lock.write_text(json.dumps(issued))
            with patch.object(subject, "reference", return_value=short), patch.object(subject, "bundle") as read:
                read.return_value = ratios(.5625), {(1, 2)}, [(17, .5)], "fake-for-test"
                with self.assertRaisesRegex(ValueError, "overlaps reference"):
                    subject.compare(None, None, None, lock)
                read.return_value = ratios(.5625), {(1, 3)}, [(17, .5)], "fake-for-test"
                self.assertEqual(subject.compare(None, None, None, lock)["verdict"], "PASS")
                lock.write_text(json.dumps(issued | {"prediction_envelope_T": [.53, .56]}))
                read.reset_mock()
                with self.assertRaisesRegex(ValueError, "lock"):
                    subject.compare(None, None, None, lock)
                read.assert_not_called()

    def test_digest_and_bundle_boundary(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            file = root / "fixture"
            file.write_bytes(b"original")
            expected = subject.digest(file.read_bytes())
            self.assertEqual(subject.checked(root, "fixture", expected), b"original")
            file.write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "hash mismatch"):
                subject.checked(root, "fixture", expected)
            with self.assertRaisesRegex(ValueError, "escapes"):
                subject.checked(root, "../fixture", expected)

    def test_nominal_or_synthetic_provenance_does_not_qualify(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            path = root / "setup.json"
            for encoded in (pinned(NOMINAL, PINNED[NOMINAL.name]), json.dumps(self.setup).encode()):
                path.write_bytes(encoded)
                with self.assertRaisesRegex(ValueError, "outside the native"):
                    subject.load_setup(root)


@unittest.skipUnless("T01_R4" in os.environ, "specify the sealed retained Isaac evidence")
class RetainedEvidenceTests(unittest.TestCase):
    def test_authentic_geometry_and_timing_are_not_physics_receipts(self):
        root = Path(os.environ["T01_R4"])
        result = inventory(root)
        self.assertEqual(result["nominal_rgb_counts"], {"left_rgb": 668, "right_rgb": 677})
        self.assertEqual(result["native_geometry"]["center_depth_m"], 10.)
        self.assertEqual(result["native_geometry"]["center_instance_id"], 1)
        self.assertEqual(result["retained_r4_cadence"]["delta_ns"], 100000001)
        self.assertEqual(result["qualified_physics_bundles"], 0)
        self.assertEqual(result["verdict"], "NOT YET TESTABLE")
        with self.assertRaises(FileNotFoundError):
            subject.load_setup(root)
