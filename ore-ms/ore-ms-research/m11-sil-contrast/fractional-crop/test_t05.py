"""Executable controls and a separate calculation of the sealed T05 outcomes."""

from collections import Counter
import csv
import json
import math
import os
from pathlib import Path
import random
import unittest
from tempfile import TemporaryDirectory

import numpy as np

from assess_t05 import complete, rows
from crop import axes, sample, score
from run_t05 import CUE_RULE, PLAN, cue, decide, settings


class SamplingTests(unittest.TestCase):
    def test_back_to_back_integer_and_fractional_on_an_affine_camera_plane(self):
        y, x = np.indices((9, 10))
        rgb = np.full((9, 10, 3), 400, dtype=np.uint16)
        rgb[..., 0] += (3 * x + 7 * y + 4).astype(np.uint16)
        valid = np.ones(rgb.shape, dtype=np.uint8)
        xy = axes(("4.24", "4.81"), True, PLAN["sample_offsets_px"])
        patch, reason = sample(rgb, valid, *xy)
        self.assertEqual(reason, "measured")
        np.testing.assert_allclose(patch, [[4 + 3 * i + 7 * j for i in xy[0]] for j in xy[1]], rtol=0, atol=1e-13)
        xy_locked = axes(("4.5", "4.5"), False, PLAN["sample_offsets_px"])
        xy_same = axes(("4.5", "4.5"), True, PLAN["sample_offsets_px"])
        self.assertEqual(xy_locked, xy_same)
        self.assertEqual(score(*sample(rgb, valid, *xy_same), CUE_RULE), cue(rgb, valid, "4.5", "4.5"))

    def test_boundaries_use_only_nonzero_valid_contributors(self):
        rgb = np.full((5, 5, 3), 740, dtype=np.uint16)
        valid = np.ones(rgb.shape, dtype=np.uint8)
        self.assertEqual(sample(rgb, valid, (4.,), (4.,))[1], "measured")
        self.assertEqual(sample(rgb, valid, (4.01,), (4.,))[1], "out_of_raster")
        valid[4, 4, 2] = 0
        self.assertEqual(sample(rgb, valid, (3.,), (3.,))[1], "measured")
        self.assertEqual(sample(rgb, valid, (3.01,), (3.01,))[1], "invalid_pixels")
        self.assertEqual(sample(rgb, valid, (), ())[1], "no_proposal")


@unittest.skipUnless(all(key in os.environ for key in ("T05_RESULT", "T05_IDENTITY", "T05_TRANSFER")), "provide the sealed T05 bundle")
class EvidenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.path = Path(os.environ["T05_RESULT"])
        cls.reference = rows(cls.path / "reference.csv")
        cls.decisions = rows(cls.path / "paired_decisions.csv")
        cls.frozen = rows(cls.path / "visible_frozen.csv")
        cls.trace = rows(cls.path / "sampling_trace.csv")
        cls.report = json.loads((cls.path / "metrics.json").read_text())

    def test_frozen_lock_complete_ledgers_and_covered_control(self):
        locked = settings(Path(os.environ["T05_IDENTITY"]), Path(os.environ["T05_TRANSFER"]))
        self.assertEqual(json.loads((self.path / "t05_lock.json").read_text()), locked)
        self.assertEqual(CUE_RULE["minimum_chroma_codes"], 24)
        self.assertEqual(CUE_RULE["minimum_template_agreement"], .7)
        self.assertEqual(CUE_RULE["maximum_observed_target_losses"], 0)
        self.assertEqual(CUE_RULE["maximum_one_sided_95_scene_loss_bound"], .05)
        self.assertEqual((len(self.reference), len(self.decisions), len(self.trace)), (8192, 32768, 24576))
        self.assertEqual((self.path / "visible_frozen.csv").read_bytes(), (self.path / "covered_frozen.csv").read_bytes())
        for _, decisions in complete(self.reference, self.decisions, self.frozen, self.trace):
            self.assertEqual(decisions["C3"]["cue_status"], "unavailable")
            self.assertEqual(decisions["C3"]["status"], decisions["C0"]["status"])
            if decisions["C0"]["status"] == "abstain":
                self.assertEqual(decisions["C2"]["status"], "abstain")
        with self.assertRaisesRegex(ValueError, "sample trace is incomplete"):
            complete(self.reference, self.decisions, self.frozen, self.trace[:-1])

    def test_sample_coordinates_and_scores_independently_recomputed_from_pixels(self):
        codes = np.load(self.path / "visible/codes.npy", mmap_mode="r", allow_pickle=False)
        rows_by_key = {(r["id"], r["arm"]): r for r in self.decisions}
        # The subset is selected by row order before examining cue responses.
        for entry in self.trace[::31]:
            if entry["arm"] == "C3":
                continue
            id_ = int(entry["id"])
            original = rows_by_key[entry["id"], "C0"]
            recorded_x, recorded_y = (json.loads(entry[name]) for name in ("sample_x_px", "sample_y_px"))
            for recorded, field in ((recorded_x, "proposal_x"), (recorded_y, "proposal_y")):
                center = float(original[field])
                center = (round(center - .5) + .5) if entry["arm"] == "C1" else center
                self.assertEqual(recorded, [center + (j - 1.5) for j in range(4)])
            image = codes[id_].astype(np.int32)
            patch = []
            for x, y in ((a, b) for b in recorded_y for a in recorded_x):
                u, v = math.floor(x), math.floor(y)
                patch.append(math.fsum(max(0., 1 - abs(i - x)) * max(0., 1 - abs(j - y)) *
                                       (int(image[j, i, 0]) - int(image[j, i, 2]))
                                       for j in (v, v + 1) for i in (u, u + 1)
                                       if abs(i - x) < 1 and abs(j - y) < 1))
            np.testing.assert_allclose(patch, json.loads(entry["chroma_samples_row_major"]), atol=1e-13, rtol=0)
            quadrants = [math.fsum(patch[(r + dy) * 4 + c + dx] for dy in range(2) for dx in range(2)) / 4
                         for r in (0, 2) for c in (0, 2)]
            strength = math.fsum(map(abs, quadrants)) / 4
            self.assertAlmostEqual(strength, float(entry["strength_codes"]))
            if strength < 24:
                self.assertEqual(entry["cue_status"], "unavailable")
            else:
                agreement = (quadrants[0] - quadrants[1] - quadrants[2] + quadrants[3]) / (4 * strength)
                self.assertAlmostEqual(agreement, float(entry["agreement"]))
                self.assertEqual(entry["cue_status"], "match" if agreement >= .7 else "mismatch")

    def test_future_and_swapped_identity_labels_cannot_change_the_filter(self):
        with TemporaryDirectory() as temporary:
            directory = Path(temporary)
            for name in ("visible", "covered", "visible_frozen.csv"):
                (directory / name).symlink_to(self.path / name)
            labels = directory / "reference.csv"
            with labels.open("w", newline="") as file:
                writer = csv.DictWriter(file, fieldnames=list(self.reference[0]))
                writer.writeheader()
                writer.writerows(row | {"control": "decoy" if row["control"] == "target" else "target"} for row in self.reference)
            (directory / "future.csv").write_text("id,future_identity\n0,decoy\n")
            output, traces = (directory / name for name in ("paired_decisions.csv", "sampling_trace.csv"))
            decide(directory / "visible", directory / "covered", directory / "visible_frozen.csv", output, traces)
            for actual in (output, traces):
                self.assertEqual(actual.read_bytes(), (self.path / actual.name).read_bytes())

    def test_primary_effect_recomputes_from_raw_decisions(self):
        references = {row["id"]: row for row in self.reference}
        for regime in ("all", "high_loss", "lower_stress"):
            counts = np.zeros((64, 4, 3), dtype=np.int64)
            for decision in self.decisions:
                label = references[decision["id"]]
                high = (label["offset"], label["pose"], label["blur"]) == ("large", "rolled", "tight")
                if (regime != "all" and high != (regime == "high_loss")) or decision["status"] != "issue":
                    continue
                tally = counts[int(label["scene"].rsplit("-", 1)[1]), int(decision["arm"][-1])]
                tally[2] += 1
                if label["control"] == "decoy":
                    tally[1] += 1
                elif math.hypot(float(decision["proposal_x"]) - float(label["target_x"]),
                                float(decision["proposal_y"]) - float(label["target_y"])) <= 1:
                    tally[0] += 1
            group = self.report["strata"][regime]
            for i, actual in enumerate(counts.sum(axis=0)):
                arm = group["metrics"][f"C{i}"]
                np.testing.assert_array_equal(actual, [arm[k] for k in ("correct_issued", "false_support", "issued")])
            rng = random.Random(PLAN["bootstrap_seed"])
            chosen = [rng.choices(range(64), k=64) for _ in range(PLAN["bootstrap_draws"])]
            delta = (counts[:, 2, :2] - counts[:, 1, :2]) * [1, -1]
            total = group["metrics"]["C0"]["targets"]
            bounds = np.quantile(delta[chosen].sum(axis=1) / total, [.025, .975], axis=0)
            for i, name in enumerate(("target_rate_difference", "decoy_rate_reduction")):
                stored = group["paired"]["comparisons"]["C2-C1"][name]
                np.testing.assert_allclose(stored["interval95"], bounds[:, i])
                self.assertAlmostEqual(stored["point"], delta[:, i].sum() / total)

    def test_rescue_modes_and_copied_decoy_limit(self):
        index = {(row["id"], row["arm"]): row for row in self.decisions}
        modes = Counter()
        for label in self.reference:
            frozen, integer, fractional = (index[label["id"], f"C{i}"] for i in range(3))
            if frozen["status"] != "issue" or integer["status"] != "abstain" or fractional["status"] != "issue":
                continue
            modes[label["control"], fractional["cue_status"]] += 1
        self.assertEqual(modes, {("target", "match"): 120, ("target", "unavailable"): 225,
                                 ("decoy", "match"): 10, ("decoy", "unavailable"): 122})
        copied = self.report["strata"]["decoy_type/copied"]["metrics"]
        self.assertEqual((copied["C0"]["false_support"], copied["C1"]["false_support"], copied["C2"]["false_support"]),
                         (880, 832, 880))
