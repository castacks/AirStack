"""Boundary checks and a second metric calculation on the retained experiment."""

import json
import os
from pathlib import Path
import random
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from audit import PLAN, collect, paired_counts, score, summary, table, verified_manifest
from run import DECISIONS, fixture, frozen_decisions


class BoundaryTests(unittest.TestCase):
    def test_reference_radius_and_negative_support(self):
        target = {"control": "target", "target_x": "10", "target_y": "9"}
        shadow = {"control": "decoy", "target_x": "", "target_y": ""}
        proposal = {"proposal_x": "11", "proposal_y": "9", "status": "issue", "probability": "0.9",
                    "route": "candidate", "reason": "candidate"}
        at_edge = score(target, proposal)
        outside = score(target, proposal | {"proposal_x": "11.0001"})
        decoy = score(shadow, proposal)
        self.assertTrue(at_edge["correct"])
        self.assertFalse(outside["correct"])
        self.assertFalse(decoy["correct"])
        totals = summary([at_edge, outside, decoy], [at_edge, outside, decoy])
        self.assertEqual((totals["supported"], totals["false_support"], totals["high_confidence_wrong"]), (1, 1, 2))
        self.assertAlmostEqual(totals["candidate_brier"], (0.01 + 0.81 + 0.81) / 3)

    def test_empty_nonqualified_and_malformed_decisions(self):
        target = {"control": "target", "target_x": "10", "target_y": "9"}
        blank = dict.fromkeys(DECISIONS, "") | {"status": "abstain", "reason": "no_candidate"}
        result = summary([score(target, blank)], [])
        self.assertEqual(result["abstained"], 1)
        self.assertIsNone(result["candidate_brier"])
        self.assertIsNone(result["selective_risk"])
        for changed in ({"status": "issue"}, {"proposal_x": "1"}, {"probability": "nan"},
                        {"proposal_x": "inf", "proposal_y": "2"}):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                score(target, blank | changed)

    def test_bootstrap_hand_calculation_preserves_pair_and_cluster(self):
        result = paired_counts([(2, -1, 2), (-1, 1, 2)], [(0, 0), (0, 1), (1, 0), (1, 1)])
        self.assertEqual(result["supported_rate_difference"]["point"], .25)
        self.assertEqual(result["false_support_rate_difference"]["point"], 0)
        np.testing.assert_allclose(result["supported_rate_difference"]["interval95"], [-.44375, .94375])
        np.testing.assert_allclose(result["false_support_rate_difference"]["interval95"], [-.4625, .4625])

    def test_label_change_does_not_change_frozen_decisions(self):
        with TemporaryDirectory() as scratch:
            path = Path(scratch)
            fixture(path)
            reference = path / "reference.csv"
            first, repeat = path / "first.csv", path / "repeat.csv"
            frozen_decisions(path, first)
            reference.write_text("forbidden observation; deliberately replaced label ledger\n")
            frozen_decisions(path, repeat)
            self.assertEqual(first.read_bytes(), repeat.read_bytes())


@unittest.skipUnless("WP07_EVIDENCE" in os.environ, "set WP07_EVIDENCE to verify the retained result")
class ResultTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.path = Path(os.environ["WP07_EVIDENCE"])
        cls.reference = table(cls.path / "reference.csv")
        cls.decisions = table(cls.path / "fusion_decisions.csv")
        cls.results = json.loads((cls.path / "metrics.json").read_text())

    def test_actual_fixture_has_independent_spatial_and_contrast_binding(self):
        codes = np.load(self.path / "observations/codes.npy", allow_pickle=False).astype(np.int32)
        masks = np.load(self.path / "observations/masks.npy", allow_pickle=False)
        self.assertEqual(codes.shape, (384, 25, 33, 4))
        self.assertTrue(np.all(masks == 1))
        self.assertTrue(np.all((codes > 0) & (codes < 4095)))
        by_key = {(r["scene"], r["divisor"], r["control"]): r for r in self.reference}
        for record in self.reference:
            frame = codes[int(record["id"])]
            anchor = by_key[record["scene"], "1", record["control"]]
            clear = codes[int(anchor["id"])]
            np.testing.assert_array_equal(frame[..., :3], clear[..., :3])
            left = int(float(record["rendered_x"])) - int(record["size_px"]) // 2 + 1
            top = int(float(record["rendered_y"])) - int(record["size_px"]) // 2 + 1
            size = int(record["size_px"])
            contrast_delta = int(record["lwir_rendered_contrast_codes"]) - int(anchor["lwir_rendered_contrast_codes"])
            if record["control"] == "target":
                self.assertEqual((record["target_x"], record["target_y"]), (record["rendered_x"], record["rendered_y"]))
            else:
                self.assertFalse(record["target_x"] or record["target_y"])
            expected = np.zeros((25, 33), dtype=np.int32)
            expected[top:top + size, left:left + size] = contrast_delta
            np.testing.assert_array_equal(frame[..., 3] - clear[..., 3], expected)

    def test_primary_metrics_recomputed_from_raw_decisions(self):
        ids = {row["id"]: row for row in self.reference}
        counts = np.zeros((48, 2), dtype=np.int64)
        for row in self.decisions:
            label = ids[row["id"]]
            if (row["status"] != "issue" or row["arm"] not in ("A01", "B03") or label["divisor"] == "1"):
                continue
            sign = 1 if row["arm"] == "A01" else -1
            index = int(label["scene"])
            if label["control"] == "decoy":
                counts[index, 1] += sign
            else:
                squared = sum((float(row[f"proposal_{axis}"]) - float(label[f"target_{axis}"]))**2 for axis in "xy")
                if squared <= 1:
                    counts[index, 0] += sign
        scene_rows = table(self.path / "scene_counts.csv")
        alternate = np.zeros_like(counts)
        for row in scene_rows:
            if row["arm"] in ("A01", "B03") and row["divisor"] != "1":
                alternate[int(row["scene"])] += (1 if row["arm"] == "A01" else -1) * np.array(
                    [int(row["supported"]), int(row["false_support"])])
        np.testing.assert_array_equal(counts, alternate)
        rng = random.Random(PLAN["bootstrap_seed"])
        selected = np.array([rng.choices(range(48), k=48) for _ in range(PLAN["bootstrap_draws"])])
        point = counts.sum(axis=0) / 144
        intervals = np.quantile(counts[selected].sum(axis=1) / 144, [.025, .975], axis=0)
        for i, key in enumerate(("supported_rate_difference", "false_support_rate_difference")):
            np.testing.assert_allclose(self.results["primary"][key]["point"], point[i])
            np.testing.assert_allclose(self.results["primary"][key]["interval95"], intervals[:, i])

    def test_incomplete_pairing_and_modified_digest_fail_closed(self):
        with self.assertRaisesRegex(ValueError, "population or arm pairing"):
            collect(self.reference, self.decisions[:-1])
        with self.assertRaisesRegex(ValueError, "duplicate"):
            collect(self.reference, [*self.decisions, self.decisions[0]])
        verified_manifest(self.path)
        with TemporaryDirectory() as scratch:
            path = Path(scratch)
            manifest = json.loads((self.path / "manifest.json").read_text())
            manifest["artifacts"]["fusion_decisions.csv"] = "invalid"
            (path / "manifest.json").write_text(json.dumps(manifest))
            for name in manifest["artifacts"]:
                destination = path / name
                destination.parent.mkdir(parents=True, exist_ok=True)
                destination.symlink_to(self.path / name)
            with self.assertRaisesRegex(ValueError, "artifact hash mismatch"):
                verified_manifest(path)
