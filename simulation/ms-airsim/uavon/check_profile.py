"""Offline CPU smoke test. Requires a prepared RayFronts container and weights."""

import os
from unittest.mock import patch

import hydra
import torch
from omegaconf import OmegaConf
from raven import configuration


@torch.inference_mode()
def check():
    torch.manual_seed(42)
    original = configuration(low_memory=False)
    with patch.dict(os.environ):
        os.environ.pop("RAVEN_FRAME_SKIP", None)
        cfg = configuration()
        assert cfg.dataset.frame_skip == 5
        assert cfg.mapping.angle_bin_size == 20
        assert cfg.mapping.max_rays_per_frame == 100
        assert cfg.mapping.vox_accum_period == 2
        assert cfg.mapping.ray_accum_period == 4
        assert cfg.mapping.ray_accum_phase == 2
        assert cfg.mapping.ray_tracing is False
        for skip in (0, 10):
            os.environ["RAVEN_FRAME_SKIP"] = str(skip)
            assert configuration().dataset.frame_skip == skip
    OmegaConf.save(cfg, "/tmp/check.yaml", resolve=True)
    assert list(original.dataset.depth_resolution) == [448, 448]
    assert (
        list(cfg.dataset.rgb_resolution)
        == list(cfg.dataset.depth_resolution)
        == [224, 224]
    )
    assert cfg.encoder.model_version == original.encoder.model_version
    assert list(cfg.encoder.input_resolution) == [224, 224]
    assert cfg.dataset.depth_topic == original.dataset.depth_topic
    assert cfg.mapping.vox_size == original.mapping.vox_size == 1.0
    assert cfg.vis.topic_prefix == "/rayfronts"
    print(
        "RAVEN input", cfg.encoder.input_resolution, "voxel size", cfg.mapping.vox_size
    )
    encoder = hydra.utils.instantiate(
        cfg.encoder, device="cpu", input_resolution=[224, 224]
    )
    K = torch.tensor([[112.0, 0.0, 112.0], [0.0, 112.0, 112.0], [0.0, 0.0, 1.0]])
    mapper = hydra.utils.instantiate(
        cfg.mapping, device="cpu", intrinsics_3x3=K, encoder=encoder
    )
    assert mapper.occ_map_vdb.transform.voxelSize() == (1.0, 1.0, 1.0)
    rgb = torch.rand(1, 3, 224, 224)
    depth = torch.full((1, 1, 224, 224), 18.0)
    depth[:, :, :65, :] = float("inf")
    pose = torch.eye(4).unsqueeze(0)
    for i in range(10):
        pose[0, 0, 3] = float(i)
        frame = mapper.process_posed_rgbd(rgb, depth, pose)
        assert frame["feat_img"].shape[-2:] == (224, 224)
        assert mapper._vox_accum_cnt == (i + 1) % 2
        assert mapper._ray_accum_cnt == max(0, i + 1 - 2) % 4
        if i == 0:
            assert mapper.global_vox_xyz is None
            continue
        print(
            "Feature map bytes",
            frame["feat_img"].nbytes,
            "occupancy",
            mapper.occ_map_vdb.activeVoxelCount(),
            "semantic voxels",
            len(mapper.global_vox_xyz),
        )
        assert mapper.occ_map_vdb.activeVoxelCount() and len(mapper.global_vox_xyz)
    print("Profile check passed")


if __name__ == "__main__":
    check()
