"""Boundary checks and independent comparisons on the retained diagnostic rows."""

import json
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from summarize import correct, sha256, summarize, table, unique
from trace import compare_bundle, deployment, gate_with_score, other_footprint, qualification


class BoundaryTests(unittest.TestCase):
    def test_footprint_is_reversible_and_preserves_background_and_center(self):
        frame = np.full((25, 33, 4), 740, dtype=np.uint16)
        contrast = np.array((500, 500, 500, 180), dtype=np.uint16)
        frame[10:14, 14:18] += contrast
        label = {"size_px": "4", "rendered_x": "15.5", "rendered_y": "11.5",
                 "rgb_contrast_codes": "500", "lwir_rendered_contrast_codes": "180"}
        altered, new_size = other_footprint(frame, label)
        expected = np.full_like(frame, 740)
        expected[9:15, 13:19] += contrast
        self.assertEqual(new_size, 6)
        np.testing.assert_array_equal(altered, expected)
        restored, size = other_footprint(altered, label | {"size_px": "6"})
        self.assertEqual(size, 4)
        np.testing.assert_array_equal(restored, frame)

    def test_frozen_bin_boundary_and_score_isolation(self):
        rule = deployment()["qualification"]["A01"]
        low = (10., 11., 16, math.nextafter(.8, 0), "adaptive", 0, .6)
        boundary = (20., 21., 36, .8, "adaptive", 0, .55)
        self.assertEqual(qualification(low, rule)["reason"], "unqualified_score_bin")
        converted = gate_with_score(low, boundary, rule)
        self.assertEqual((converted["bin"], converted["status"], converted["issue_x"], converted["issue_y"]),
                         (8, "issue", 10., 11.))
        self.assertEqual(gate_with_score(boundary, low, rule)["status"], "abstain")

    def test_localization_boundary_and_decoy(self):
        row = dict(control="target", proposal_x="12", proposal_y="11", target_x="11", target_y="11")
        self.assertTrue(correct(row))
        self.assertFalse(correct(row | {"proposal_x": "12.0001"}))
        self.assertFalse(correct(row | {"control": "decoy"}))


@unittest.skipUnless("CAUSAL_SOURCE" in os.environ and "CAUSAL_RESULT" in os.environ, "retained evidence not specified")
class EvidenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = Path(os.environ["CAUSAL_SOURCE"])
        cls.result = Path(os.environ["CAUSAL_RESULT"])
        cls.trace = table(cls.result / "decision_trace.csv")
        cls.counter = unique(table(cls.result / "counterfactuals.csv"), lambda row: row["id"])
        cls.metrics = json.loads((cls.result / "mechanism_metrics.json").read_text())

    def test_sealed_rows_and_outcomes_match_original_study(self):
        compare_bundle(self.source)
        old_rows = {row["id"]: row for row in table(self.source / "fusion_decisions.csv") if row["arm"] == "A01"}
        self.assertEqual(len(self.trace), 384)
        for row in self.trace:
            self.assertEqual({field: row[field] for field in old_rows[row["id"]]}, old_rows[row["id"]])
        original = json.loads((self.source / "metrics.json").read_text())["metrics"]
        for name in ("all", "attenuated", "1", "2", "4", "8"):
            from_old = original[name]["A01"]
            current = self.metrics["calibration"][name if name in ("all", "attenuated") else f"depth/{name}"]
            for key in ("opportunities", "issued", "abstained", "false_support", "routes", "reasons"):
                self.assertEqual(from_old[key], current[key])
            self.assertEqual(from_old["supported"], current["correct_issued"])
            self.assertAlmostEqual(from_old["candidate_brier"], current["issued_brier"])
        self.assertEqual(self.metrics["outcomes_sha256"], sha256(self.result / "outcomes.csv"))

    def test_score_intervention_matches_independent_logit_response(self):
        indexed = unique(self.trace, lambda row: (row["scene"], row["divisor"], row["control"]))
        coefficient = deployment()["model"]["models"][1]["coefficients"][1]
        compared = 0
        for row in self.trace:
            recorded = self.counter[row["id"]]["lwir_score_only_lwir_reliability"]
            if not row["lwir_x"]:
                self.assertEqual(recorded, "")
                self.assertEqual(row["lwir_reliability"], "")
                continue
            clear = indexed[row["scene"], "1", row["control"]]
            logit = float(clear["lwir_logit"]) + 2 * coefficient * (float(row["lwir_score"]) - float(clear["lwir_score"]))
            self.assertAlmostEqual(float(recorded), 1 / (1 + math.exp(-logit)), places=14)
            compared += float(row["lwir_score"]) < float(clear["lwir_score"])
        self.assertEqual(compared, 191)

    def test_footprint_mediation_and_negative_control(self):
        self.assertEqual(len({row["opaque_id_control"] for row in self.counter.values()}), 384)
        for row in self.trace:
            changed = self.counter[row["id"]]
            self.assertNotEqual(changed["footprint_status"], row["status"])
            self.assertEqual(changed["score_only_status"], changed["footprint_status"])
            self.assertEqual(changed["footprint_reset_score_status"], row["status"])
            if changed["score_only_status"] == "issue":
                self.assertEqual((changed["score_only_issue_x"], changed["score_only_issue_y"]),
                                 (row["proposal_x"], row["proposal_y"]))
            self.assertEqual(correct(row | changed, "footprint_proposal"), correct(row))
            self.assertEqual(changed["warning_marker_only_status"], row["status"])

    def test_decoy_pair_and_conflict_denominators(self):
        self.assertEqual(self.metrics["target_decoy_pairs"], {"trials": 192, "same_bin": 192, "same_status": 192,
            "same_stated_probability": 192, "both_issued": 96, "both_withheld": 96})
        counts = self.metrics["h4_conflict"]
        self.assertEqual((counts["decoy"]["conflict_tested"], counts["decoy"]["injected_issue"]), (154, 42))
        self.assertTrue(all(row["warning"] == "0" for row in self.trace))
        for row in self.counter.values():
            if row["conflict_status"]:
                self.assertEqual(row["conflict_warning"], "1")

    def test_tampered_trace_fails_before_scoring(self):
        with TemporaryDirectory() as scratch:
            path = Path(scratch)
            for name in ("trace_manifest.json", "counterfactuals.csv"):
                (path / name).symlink_to(self.result / name)
            (path / "decision_trace.csv").write_text("unexpected rows\n")
            with self.assertRaisesRegex(ValueError, "trace digest mismatch"):
                summarize(path)
