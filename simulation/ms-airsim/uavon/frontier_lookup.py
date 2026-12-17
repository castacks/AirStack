"""Bound pruning memory for long flights on RAVEN's exact half-metre grid."""

import torch


def prune_on_grid(mapper):
    """Same frontier membership rule as RayFronts when recasting is disabled.

    Ray origins and OpenVDB coordinates on this grid are multiples of 0.5,
    so L1 < 1e-6 is exactly equality. One row ID per point avoids constructing
    a frontier-by-ray distance matrix. Keep all angles for surviving origins.
    """
    rays = mapper.global_rays_orig_angles
    if rays is None:
        return
    points = torch.cat((mapper.frontiers, rays[:, :3]))
    _, ids = torch.unique(points, dim=0, return_inverse=True)
    split = len(mapper.frontiers)
    member = torch.zeros(len(points), device=points.device, dtype=torch.bool)
    member[ids[:split]] = True
    keep = member[ids[split:]]
    mapper.global_rays_orig_angles = rays[keep]
    mapper.global_rays_feats_cnt = mapper.global_rays_feats_cnt[keep]
