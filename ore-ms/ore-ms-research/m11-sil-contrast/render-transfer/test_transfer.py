"""Renderer independence controls and independent checks of the sealed outcome."""

import ast
import csv
import json
import math
import os
from pathlib import Path
import random
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from assess import AXES, bind, checks, rows
from renderer import digitize, integrate, project, sensor_grid
from run_transfer import HERE, PLAN, decide, render, settings
import experiment as original


class RendererTests(unittest.TestCase):
    def test_subpixel_physics_and_cue_cover(self):
        shape = (25, 33)
        grid = sensor_grid(shape, 8)
        support, color = project(grid, (14.5, 11.5), 0, 4, "checker")
        luma = integrate(support, shape, 8, 0)
        sharp = integrate(color, shape, 8, 0)
        soft = integrate(color, shape, 8, .95)
        self.assertEqual(luma.sum(), 16)
        self.assertAlmostEqual(sharp.sum(), 0)
        self.assertLess(np.abs(soft).sum(), np.abs(sharp).sum())
        shifted, _ = project(grid, (14.92, 11.92), 32, 4, "checker")
        displaced = integrate(shifted, shape, 8, .24)
        self.assertGreater(np.count_nonzero((displaced > 0) & (displaced < 1)), 12)
        self.assertFalse(np.array_equal(luma, displaced))
        background = np.full((*shape, 4), 740)
        visible, covered = digitize(background, luma, soft, 500, 50, .24)
        np.testing.assert_array_equal(visible.sum(axis=-1), covered.sum(axis=-1))
        self.assertTrue(np.any(visible != covered))
        self.assertEqual(original.cue(covered, np.ones_like(covered), 14.5, 11.5)[0], "unavailable")

    def test_independent_renderer_never_calls_original_generator_or_decoder(self):
        tree = ast.parse((HERE / "renderer.py").read_text())
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                self.assertEqual([alias.name for alias in node.names], ["numpy"])
            self.assertNotIsInstance(node, ast.ImportFrom)
        unavailable = AssertionError("renderer called the original fixture or decoder")
        with TemporaryDirectory() as temp, patch.dict(PLAN, {"scene_count": 1}), (
                patch.object(original, "fixture", side_effect=unavailable)), (
                patch.object(original, "chroma_layer", side_effect=unavailable)), (
                patch.object(original, "cue", side_effect=unavailable)):
            folder = Path(temp)
            render(folder)
            self.assertEqual(len(rows(folder / "reference.csv")), 128)


@unittest.skipUnless("TRANSFER_RESULT" in os.environ and "TRANSFER_PRIOR" in os.environ, "provide transfer evidence")
class EvidenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.path = Path(os.environ["TRANSFER_RESULT"])
        cls.prior = Path(os.environ["TRANSFER_PRIOR"])
        cls.reference = rows(cls.path / "reference.csv")
        cls.original = rows(cls.path / "visible_frozen.csv")
        cls.raw = rows(cls.path / "paired_decisions.csv")
        cls.metrics = json.loads((cls.path / "metrics.json").read_text())

    def test_lock_unchanged_and_complete_decision_roster(self):
        self.assertIs(decide, original.decide)
        lock = json.loads((self.path / "transfer_lock.json").read_text())
        self.assertEqual(lock, settings(self.prior))
        self.assertEqual(original.PLAN["minimum_chroma_codes"], 24)
        self.assertEqual(original.PLAN["minimum_template_agreement"], .7)
        self.assertEqual(original.PLAN["unavailable_action"], "pass_through")
        self.assertEqual(original.PLAN["maximum_observed_target_losses"], 0)
        self.assertEqual(original.PLAN["maximum_one_sided_95_scene_loss_bound"], .05)
        checks(self.path)
        self.assertEqual(len(self.reference), 8192)
        self.assertEqual(len(self.raw), 24576)
        linked = bind(self.reference, self.raw, self.original)
        for _, record in linked:
            self.assertEqual(record["C2"]["cue_status"], "unavailable")
            self.assertEqual(record["C2"]["status"], record["C0"]["status"])
            if record["C0"]["status"] == "abstain":
                self.assertEqual(record["C1"]["status"], "abstain")
        with self.assertRaisesRegex(ValueError, "transfer evidence roster"):
            bind(self.reference, self.raw[:-1], self.original)
        modified = self.raw[0] | {"bin": "invalid"}
        with self.assertRaisesRegex(ValueError, "altered a frozen A01 field"):
            bind(self.reference, [modified, *self.raw[1:]], self.original)

    def test_visibility_frame_invariants_and_lwir_pairing(self):
        image = [np.load(self.path / name / "codes.npy", mmap_mode="r", allow_pickle=False) for name in ("visible", "covered")]
        for start in range(0, len(image[0]), 128):
            a, b = [data[start:start + 128] for data in image]
            np.testing.assert_array_equal(a[..., :3].sum(axis=-1), b[..., :3].sum(axis=-1))
            np.testing.assert_array_equal(a[..., 3], b[..., 3])
        self.assertGreater(np.count_nonzero(image[0][:64] != image[1][:64]), 0)
        anchor = {(r["scene"], r["size_px"], r["control"], r["offset"], r["pose"], r["blur"]): int(r["id"])
                  for r in self.reference if r["divisor"] == "1"}
        for r in self.reference:
            pair = tuple(r[k] for k in ("scene", "size_px", "control", "offset", "pose", "blur"))
            np.testing.assert_array_equal(image[0][int(r["id"]), ..., :3], image[0][anchor[pair], ..., :3])

    def test_label_swap_and_future_records_do_not_change_decisions(self):
        with TemporaryDirectory() as temp:
            folder = Path(temp)
            for name in ("visible", "covered", "visible_frozen.csv"):
                (folder / name).symlink_to(self.path / name)
            future = folder / "future_reference.csv"
            future.write_text("id,outcome\n0,target\n")
            expected = (self.path / "paired_decisions.csv").read_bytes()
            result = folder / "paired_decisions.csv"
            future.write_text("id,outcome\n0,decoy\n")
            decide(folder / "visible", folder / "covered", folder / "visible_frozen.csv", result)
            self.assertEqual(result.read_bytes(), expected)
            with (folder / "reference.csv").open("w", newline="") as file:
                writer = csv.DictWriter(file, fieldnames=list(self.reference[0]))
                writer.writeheader()
                writer.writerows(row | {"control": "decoy" if row["control"] == "target" else "target"} for row in self.reference)
            decide(folder / "visible", folder / "covered", folder / "visible_frozen.csv", result)
            self.assertEqual(result.read_bytes(), expected)

    def test_primary_and_worst_cell_metrics_and_uncertainty_recomputed(self):
        labels = {row["id"]: row for row in self.reference}
        arms = ("C0", "C1", "C2")
        worst = self.metrics["worst_eligible_cells_in_retention_order"][0]
        for name in ("all", worst):
            counts = np.zeros((64, 3, 3), dtype=np.int64)
            for row in self.raw:
                if row["status"] != "issue":
                    continue
                truth = labels[row["id"]]
                if name != "all" and name != "cell/" + "/".join(truth[axis] for axis in AXES):
                    continue
                scene = int(truth["scene"].rsplit("-", 1)[1])
                values = counts[scene, arms.index(row["arm"])]
                values[2] += 1
                if truth["control"] == "decoy":
                    values[1] += 1
                elif math.dist((float(row["proposal_x"]), float(row["proposal_y"])),
                               (float(truth["target_x"]), float(truth["target_y"]))) <= 1:
                    values[0] += 1
            summary = self.metrics["strata"][name]
            for arm, expected in zip(arms, counts.sum(axis=0), strict=True):
                entry = summary["metrics"][arm]
                np.testing.assert_array_equal(expected, [entry[k] for k in ("correct_issued", "false_support", "issued")])
            rng = random.Random(PLAN["bootstrap_seed"])
            selections = [rng.choices(range(64), k=64) for _ in range(PLAN["bootstrap_draws"])]
            for arm in ("C1", "C2"):
                differences = (counts[:, arms.index(arm), :2] - counts[:, 0, :2]) * [1, -1]
                denominator = 4096 if name == "all" else 64
                bootstrap = differences[selections].sum(axis=1) / denominator
                bounds = np.quantile(bootstrap, [.025, .975], axis=0)
                for k, metric in enumerate(("target_rate_difference", "decoy_rate_reduction")):
                    np.testing.assert_allclose(bounds[:, k], summary["paired"][arm][metric]["interval95"])
                    self.assertAlmostEqual(differences[:, k].sum() / denominator, summary["paired"][arm][metric]["point"])
