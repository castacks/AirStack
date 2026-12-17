"""Reduce the current query-by-element tensors without retaining old extrema."""

import math

import torch


def cosine(labels, features, softmax=False):
    # Same normalization and temperature as the released broadcast product.
    # Block along the element axis so every softmax still sees every label.
    labels = labels / labels.norm(dim=-1, keepdim=True)
    result = []
    for block in features.split(4096):
        sim = (block / block.norm(dim=-1, keepdim=True)) @ labels.T
        result.append(torch.softmax(100 * sim, dim=-1) if softmax else sim)
    return torch.cat(result)


def snapshot(mode, targets, labels, result):
    def maxima(key):
        scores = (result or {}).get(key)
        if scores is None or not scores.numel():
            return [None] * len(labels)
        values = scores.nan_to_num(nan=-1.0).amax(dim=1).tolist()
        return [v if math.isfinite(v) and 0 <= v <= 1 else None for v in values]

    voxel, ray = maxima("vox_sim"), maxima("ray_sim")
    return {
        "mode": mode,
        "queries": {
            name: [voxel[i], ray[i]] for i, name in enumerate(labels) if name in targets
        },
    }
