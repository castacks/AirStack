"""Exercise the scan audit without ROS or an AirSim scene."""

import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import torch
from ray_audit import RayAudit, compare_bins


class RayAuditTest(unittest.TestCase):
    def test_reappearing_key_is_removed(self):
        key = (1, 2, 3, 15, 30)
        old = {key: (0.1, 0.7)}
        new = {key: (0.5, 0.2)}
        self.assertEqual(next(iter(compare_bins(old, set(), new)))[1], "removed")
        self.assertEqual(next(iter(compare_bins(old, {key}, new)))[1], "merged")
        self.assertEqual(list(compare_bins(old, {key}, old)), [])

    def test_stages(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "audit.jsonl"
            keys = torch.tensor(
                [[1.0, 2.0, 3.0, 15.0, 30.0], [4.0, 5.0, 6.0, 45.0, 60.0]]
            )
            mapper = SimpleNamespace(
                global_rays_orig_angles=None,
                _tmp_ray_feat=[torch.tensor([[1.0, 0.0]])],
                encoder=SimpleNamespace(
                    align_spatial_features_with_language=lambda x: x
                ),
                prune_semantic_rays=lambda: None,
            )
            server = SimpleNamespace(mapper=mapper, scanning=True)
            audit = RayAudit(server, path)
            mapper.prune_semantic_rays()
            mapper.global_rays_orig_angles = keys
            mapper.global_rays_cnt = torch.tensor([[0.1], [0.2]])
            audit.record(
                mapper,
                torch.eye(2),
                0,
                [torch.tensor([0.9, 0.8])],
                ["truck", "road"],
                "Ray-based",
            )
            mapper.global_rays_orig_angles = keys[1:]
            mapper.prune_semantic_rays()
            mapper.global_rays_cnt = torch.tensor([[0.5]])
            audit.record(
                mapper,
                torch.eye(2),
                0,
                [torch.tensor([0.1])],
                ["truck", "road"],
                "LVLM-guided",
            )
            first, second = map(json.loads, path.read_text().splitlines())
            self.assertEqual(first["sampled_max"], 1.0)
            self.assertEqual(second["previous_peak"], first["peak"])
            self.assertEqual([e[1] for e in second["events"]], ["removed", "merged"])
