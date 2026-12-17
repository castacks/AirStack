"""Run against the mounted behavior modules in the UAV-ON RayFronts container."""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

import torch
from rayfronts import geometry3d
from rayfronts.behaviors import ray_behavior, voxel_behavior
from similarity import summarize, target_clusters
from raven import configuration, NATIVE_CONFIG


class DetectionTest(unittest.TestCase):
    def setUp(self):
        self.navigation = (
            configuration().get("navigation", {}) if NATIVE_CONFIG.exists() else {}
        )
        self.mapper = SimpleNamespace(
            encoder=SimpleNamespace(align_spatial_features_with_language=lambda x: x),
            global_vox_xyz=torch.arange(5, dtype=torch.float32)[:, None].repeat(1, 3),
            global_vox_feat=torch.ones(5, 4),
            global_rays_feat=torch.ones(5, 4),
            global_rays_orig_angles=torch.ones(5, 5),
            vox_size=1.0,
        )
        self.args = (
            {"text": ["truck", "road"]},
            ["truck"],
            {"text": torch.ones(2, 4)},
            self.mapper,
            {},
            {},
        )

    def test_voxel_cluster(self):
        v = (
            voxel_behavior.VoxelBehavior(
                None, self.navigation.voxel_threshold, self.navigation.min_cluster
            )
            if self.navigation
            else voxel_behavior.VoxelBehavior(None)
        )
        for values, expected in [
            ([0.71] * 5, True),
            ([0.71] * 4 + [0.70], False),
            ([0.69] * 5, False),
        ]:
            scores = torch.tensor([[x, 1 - x] for x in values])
            with patch.object(voxel_behavior, "compute_cos_sim", return_value=scores):
                self.assertEqual(v.condition_check(*self.args), expected)
            info = summarize(
                self.mapper, "vox_sim", [(scores, scores)], ["truck", "road"], "truck"
            )
            self.assertEqual(info["cluster"] >= 5, expected)
        self.mapper.global_vox_xyz[-1] += 1
        with patch.object(
            voxel_behavior, "compute_cos_sim", return_value=torch.ones(5, 2)
        ):
            self.assertFalse(v.condition_check(*self.args))

    def test_current_cluster_across_blocks(self):
        self.mapper.global_vox_xyz = torch.tensor(
            [[i, i, i] for i in (0, 1, 2, 3, 8, 9, 10)], dtype=torch.float32
        )
        targets = ("truck", "bus")
        self.assertEqual(
            target_clusters(self.mapper, targets, []), {"truck": 0, "bus": 0}
        )
        mask = torch.tensor([[True, i >= 4] for i in range(7)])
        self.assertEqual(
            target_clusters(self.mapper, targets, mask.split(2)),
            {"truck": 4, "bus": 3},
        )
        mask[1, 0] = False
        self.assertEqual(target_clusters(self.mapper, targets, [mask])["truck"], 3)

    def test_ray_cutoff(self):
        r = (
            ray_behavior.RayBehavior(None, self.navigation.ray_threshold)
            if self.navigation
            else ray_behavior.RayBehavior(None)
        )
        for score, expected in [(0.6, False), (0.61, True)]:
            scores = torch.tensor([[score, 1 - score]] * 5)
            with patch.object(ray_behavior, "compute_cos_sim", return_value=scores):
                self.assertEqual(r.condition_check(*self.args), expected)


class RayAggregationTest(unittest.TestCase):
    def test_initial_and_incremental_bins(self):
        rays = torch.tensor(
            [
                [1.0, 2.0, 3.0, 15.0, 30.0],
                [1.0, 2.0, 3.0, 16.0, 31.0],
                [1.0, 2.0, 3.0, 30.0, 30.0],
            ]
        )
        features = torch.tensor([[1.0, 0.0, 0.125], [0.0, 1.0, 0.375], [1.0, 1.0, 0.5]])
        original = features.clone()
        bins, pooled = geometry3d.bin_rays(
            rays, 1, 15, feat=features, aggregation="weighted_mean"
        )
        torch.testing.assert_close(features, original)
        torch.testing.assert_close(bins, rays[[0, 2]])
        torch.testing.assert_close(
            pooled, torch.tensor([[0.25, 0.75, 0.5], [1.0, 1.0, 0.5]])
        )
        _, updated = geometry3d.add_weighted_binned_rays(
            bins, pooled, rays[:1], torch.tensor([[1.0, 0.0, 0.5]]), 1, 15
        )
        torch.testing.assert_close(
            updated, torch.tensor([[0.625, 0.375, 1.0], [1.0, 1.0, 0.5]])
        )
