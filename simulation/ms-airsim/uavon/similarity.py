"""Diagnostic scores computed on the same features as RAVEN's behavior checks."""

import numpy as np
import torch
from scipy.ndimage import label
from tuning import RAY, VOXEL


def largest_cluster(points, spacing):
    if not len(points):
        return 0
    cells = ((points - points.min(axis=0)) / spacing).round().astype(int)
    grid = np.zeros(cells.max(axis=0) + 1, dtype=bool)
    grid[tuple(cells.T)] = True
    components, _ = label(grid, structure=np.ones((3, 3, 3)))
    return int(np.bincount(components[tuple(cells.T)])[1:].max())


def target_clusters(mapper, targets, masks):
    """Join per-block selections before counting 26-connected map voxels."""
    if not masks:
        return dict.fromkeys(targets, 0)
    selected = torch.cat(masks, dim=0)
    return {
        name: largest_cluster(
            mapper.global_vox_xyz[selected[:, index]].round(decimals=3).cpu().numpy(),
            mapper.vox_size,
        )
        for index, name in enumerate(targets)
    }


def summarize(mapper, key, blocks, labels, target):
    raw, probs = (torch.cat(parts).nan_to_num(nan=-1.0) for parts in zip(*blocks))
    i = labels.index(target)
    scores = probs[:, i]
    peak = scores.argmax()
    vox = key == "vox_sim"
    selected = scores > (VOXEL if vox else RAY)
    result = {
        "total": len(scores),
        "above": int(selected.sum()),
        "peak": float(scores[peak]),
        "cosine": float(raw[peak, i]),
        "max_cosine": float(raw[:, i].max()),
        "labels": dict(zip(labels, probs[peak].tolist())),
    }
    if vox:
        result["cluster"] = largest_cluster(
            mapper.global_vox_xyz[selected].round(decimals=3).cpu().numpy(),
            mapper.vox_size,
        )
    return result
