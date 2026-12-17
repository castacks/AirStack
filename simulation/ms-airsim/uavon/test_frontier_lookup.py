import unittest
from types import SimpleNamespace

import torch
from frontier_lookup import prune_on_grid
from rayfronts.mapping import SemanticRayFrontiersMap


class Membership(unittest.TestCase):
    def test_identical_to_pruning(self):
        gen = torch.Generator().manual_seed(17)
        for m, n in [(0, 5), (12, 0), (500, 300), (100, 1300)]:
            xyz = torch.randint(-50, 50, (m + n, 3), generator=gen).float() / 2
            if n and m:
                xyz[m::2] = xyz[0]
            if m > 1:
                xyz[1] = xyz[0]
            rays = torch.cat((xyz[m:], torch.rand(n, 2, generator=gen)), dim=1)
            features = torch.randn(n, 9, generator=gen)
            maps = [
                SimpleNamespace(
                    frontiers=xyz[:m],
                    global_rays_orig_angles=rays,
                    global_rays_feats_cnt=features,
                    ray_tracing=False,
                )
                for _ in range(2)
            ]
            SemanticRayFrontiersMap.prune_semantic_rays(maps[0])
            prune_on_grid(maps[1])
            for key in ("global_rays_orig_angles", "global_rays_feats_cnt"):
                self.assertTrue(
                    torch.equal(getattr(maps[0], key), getattr(maps[1], key))
                )
