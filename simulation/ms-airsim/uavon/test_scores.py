"""Run in the RayFronts environment with python3 -m unittest test_scores."""

import unittest

import torch
from scores import cosine, snapshot


class CurrentScoreTest(unittest.TestCase):
    def test_maximum_follows_replacement_and_removal(self):
        def scores(voxels, rays):
            matrices = {
                "vox_sim": torch.tensor([voxels, [0.99] * len(voxels)]),
                "ray_sim": torch.tensor([rays, [0.97] * len(rays)]),
            }
            return snapshot(
                "Frontier-based", ["bus stop"], ["bus stop", "building"], matrices
            )["queries"]

        before = scores([0.9, 0.6], [0.7, 0.4])
        self.assertEqual(list(before), ["bus stop"])
        self.assertAlmostEqual(before["bus stop"][0], 0.9)
        after = scores([0.1, 0.6], [0.1, 0.4])
        self.assertAlmostEqual(after["bus stop"][0], 0.6)
        self.assertAlmostEqual(after["bus stop"][1], 0.4)
        self.assertEqual(scores([], [])["bus stop"], [None, None])

    def test_chunked_cosine(self):
        torch.manual_seed(2)
        labels = torch.randn(9, 64)
        points = torch.randn(8235, 64)
        original = (
            torch.nn.functional.normalize(labels).reshape(1, 9, 1, 64)
            @ torch.nn.functional.normalize(points).reshape(-1, 1, 64, 1)
        ).reshape(-1, 9)
        torch.testing.assert_close(cosine(labels, points), original)
        torch.testing.assert_close(
            cosine(labels, points, softmax=True),
            torch.softmax(100 * original, dim=-1),
            atol=2e-5,
            rtol=1e-5,
        )

    def test_no_map(self):
        self.assertEqual(
            snapshot("Frontier-based", ["a", "b"], ["b", "a"], None)["queries"],
            {"b": [None, None], "a": [None, None]},
        )
