"""Independent numerical checks and counterfactual controls for the sealed holdout."""

import csv
import json
import math
import os
from pathlib import Path
import random
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from evaluate import PLAN, bind, evaluate, rows, verdict
from experiment import cue, decide


class CueTests(unittest.TestCase):
    def test_measured_marker_wrong_pattern_and_neutral_cover(self):
        rgb = np.full((9, 9, 3), 800, dtype=np.uint16)
        valid = np.ones(rgb.shape, dtype=np.uint8)
        signs = np.array(((1, 1, -1, -1), (1, 1, -1, -1), (-1, -1, 1, 1), (-1, -1, 1, 1)))
        self.assertEqual(cue(rgb, valid, 3.5, 3.5)[:2], ("unavailable", "weak_chroma"))
        for sign, expected in ((1, "match"), (-1, "mismatch")):
            colors = rgb.copy()
            colors[2:6, 2:6, 0] = 800 + sign * 50 * signs
            colors[2:6, 2:6, 2] = 800 - sign * 50 * signs
            self.assertEqual(cue(colors, valid, 3.5, 3.5), (expected, "measured", 100., float(sign)))

    def test_unavailable_when_crop_is_invalid(self):
        rgb = np.zeros((9, 9, 3), dtype=np.uint16)
        valid = np.ones(rgb.shape, dtype=np.uint8)
        valid[3, 3, 2] = 0
        self.assertEqual(cue(rgb, valid, 3.5, 3.5)[:2], ("unavailable", "invalid_pixels"))
        self.assertEqual(cue(rgb, valid, .5, .5)[:2], ("unavailable", "out_of_raster"))
        self.assertEqual(cue(rgb, valid, "", "")[:2], ("unavailable", "no_proposal"))

    def test_predeclared_verdict_boundaries(self):
        case = {"C1": {"decoy_rate_reduction": {"point": .4, "interval95": [.3, .5]}}, "upper95_scene_loss": .05}
        supported = {"c0_correct": 256, "retained_correct": 256}
        self.assertEqual(verdict(case, supported), "SUPPORTED")
        self.assertEqual(verdict(case, supported | {"retained_correct": 255}), "CONTRADICTED")
        self.assertEqual(verdict(case | {"upper95_scene_loss": math.nextafter(.05, 1)}, supported), "INCONCLUSIVE")


@unittest.skipUnless("IDENTITY_EVIDENCE" in os.environ and "IDENTITY_LOCK" in os.environ, "supply sealed holdout and lock")
class EvidenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = Path(os.environ["IDENTITY_EVIDENCE"])
        cls.lock = Path(os.environ["IDENTITY_LOCK"])
        cls.ref = rows(cls.source / "reference.csv")
        cls.raw = rows(cls.source / "paired_decisions.csv")
        cls.frozen = rows(cls.source / "visible_frozen.csv")
        cls.report = json.loads((cls.source / "metrics.json").read_text())

    def test_reference_label_swap_and_future_labels_leave_predictions_identical(self):
        with TemporaryDirectory() as temporary:
            work = Path(temporary)
            for name in ("visible", "occluded", "visible_frozen.csv"):
                (work / name).symlink_to(self.source / name)
            reference, future = work / "reference.csv", work / "future.csv"
            reference.write_bytes((self.source / "reference.csv").read_bytes())
            future.write_text("id,outcome\n0,target\n")
            original = (self.source / "paired_decisions.csv").read_bytes()

            def replay():
                output = work / "decisions.csv"
                decide(work / "visible", work / "occluded", work / "visible_frozen.csv", output)
                self.assertEqual(output.read_bytes(), original)

            future.write_text("id,outcome\n0,decoy\n")
            replay()
            with reference.open("w", newline="") as file:
                writer = csv.DictWriter(file, fieldnames=list(self.ref[0]))
                writer.writeheader()
                writer.writerows(row | {"control": "decoy" if row["control"] == "target" else "target"}
                                 for row in self.ref)
            replay()

    def test_camera_controls_and_frozen_a01_match_across_visibility(self):
        data = [np.load(self.source / name / "codes.npy", allow_pickle=False) for name in ("visible", "occluded")]
        masks = [np.load(self.source / name / "masks.npy", allow_pickle=False) for name in ("visible", "occluded")]
        np.testing.assert_array_equal(masks[0], masks[1])
        np.testing.assert_array_equal(data[0][..., :3].sum(axis=-1), data[1][..., :3].sum(axis=-1))
        np.testing.assert_array_equal(data[0][..., 3], data[1][..., 3])
        clear = {(r["scene"], r["size_px"], r["control"]): int(r["id"]) for r in self.ref if r["divisor"] == "1"}
        for record in self.ref:
            clear_frame = clear[record["scene"], record["size_px"], record["control"]]
            for codes in data:
                np.testing.assert_array_equal(codes[int(record["id"]), ..., :3], codes[clear_frame, ..., :3])
        self.assertEqual((self.source / "visible_frozen.csv").read_bytes(),
                         (self.source / "occluded_frozen.csv").read_bytes())
        labels = bind(self.ref, self.raw, self.frozen)
        for label, decision in labels:
            status = "abstain" if label["size_px"] == "4" else "issue"
            self.assertEqual(decision["C0"]["status"], status)
            self.assertEqual(decision["C2"]["cue_status"], "unavailable")
            self.assertEqual(decision["C2"]["status"], status)
            if status == "abstain":
                self.assertEqual(decision["C1"]["status"], "abstain")

    def test_replayed_metrics_and_paired_intervals_from_independent_calculation(self):
        references = {r["id"]: r for r in self.ref}
        arms = ("C0", "C1", "C2")
        counts = np.zeros((64, 3, 3), dtype=np.int64)
        for decision in self.raw:
            if decision["status"] != "issue":
                continue
            ref = references[decision["id"]]
            slot = counts[int(ref["scene"].rsplit("-", 1)[1]), arms.index(decision["arm"])]
            slot[2] += 1
            if ref["control"] == "decoy":
                slot[1] += 1
            elif math.dist((float(ref["target_x"]), float(ref["target_y"])),
                           (float(decision["proposal_x"]), float(decision["proposal_y"]))) <= 1:
                slot[0] += 1
        for arm, values in zip(arms, counts.sum(axis=0), strict=True):
            result = self.report["metrics"]["all"][arm]
            self.assertEqual(tuple(values), tuple(result[key] for key in ("correct_issued", "false_support", "issued")))
        scene = rows(self.source / "scene_counts.csv")
        self.assertEqual([tuple(map(int, (r["correct_issued"], r["false_support"], r["issued"]))) for r in scene],
                         [tuple(value) for value in counts.reshape(-1, 3)])
        rng = random.Random(PLAN["bootstrap"]["seed"])
        choices = [rng.choices(range(64), k=64) for _ in range(PLAN["bootstrap"]["draws"])]
        for arm in ("C1", "C2"):
            comparison = (counts[:, arms.index(arm), :2] - counts[:, 0, :2]) * np.array([1, -1])
            samples = comparison[choices].sum(axis=1) / 512
            bounds = np.quantile(samples, [.025, .975], axis=0).T
            for column, metric in enumerate(("target_rate_difference", "decoy_rate_reduction")):
                measured = self.report["paired"][arm][metric]
                np.testing.assert_allclose(measured["interval95"], bounds[column])
                np.testing.assert_allclose(measured["point"], comparison[:, column].sum() / 512)
        self.assertEqual(self.report["paired"]["scenes_with_target_loss"], 0)
        self.assertAlmostEqual(self.report["paired"]["upper95_scene_loss"], 1 - .05**(1 / 64))

    def test_disjoint_lock_and_evidence_tampering(self):
        self.assertNotEqual(PLAN["development"]["seed"], PLAN["holdout"]["seed"])
        dev = rows(self.lock.parent / "development/reference.csv")
        self.assertTrue({row["scene"] for row in dev}.isdisjoint({row["scene"] for row in self.ref}))
        self.assertEqual(self.lock.read_bytes(), (self.source / "rule_lock.json").read_bytes())
        with self.assertRaisesRegex(ValueError, "unpaired planned rows"):
            bind(self.ref, self.raw[:-1], self.frozen)
        bad = self.raw[0] | {"raw_score": "1"}
        with self.assertRaisesRegex(ValueError, "altered a frozen decision field"):
            bind(self.ref, [bad, *self.raw[1:]], self.frozen)
        with TemporaryDirectory() as temporary:
            path = Path(temporary)
            for name in ("run_manifest.json", "rule_lock.json", "occluded", "visible", "occluded_frozen.csv"):
                (path / name).symlink_to(self.source / name)
            (path / "paired_decisions.csv").write_text("modified decisions\n")
            with self.assertRaisesRegex(ValueError, "artifact hash mismatch"):
                evaluate(path)
