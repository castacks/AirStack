"""Passive per-update ray diagnostics for UAV-ON mapping and search."""

import json

import torch
from scores import cosine
from tuning import RAY


def compare_bins(previous, survived, current):
    """Use the actual post-prune set, even if casting creates the same key again."""
    for key, (old_weight, old_score) in previous.items():
        if key not in survived:
            yield key, "removed", old_weight, old_score, None, None
        elif key in current:
            weight, score = current[key]
            if weight > old_weight:
                yield key, "merged", old_weight, old_score, weight, score


class RayAudit:
    def __init__(self, server, path):
        self.path = path
        self.frame = 0
        self.previous = {}
        self.survived = None
        self.sampled = None
        mapper = server.mapper
        prune = mapper.prune_semantic_rays

        def inspect():
            result = prune()
            keys = mapper.global_rays_orig_angles
            self.survived = set() if keys is None else set(map(tuple, keys.tolist()))
            # With tracing off, this buffer contains only new camera samples.
            self.sampled = tuple(mapper._tmp_ray_feat)
            return result

        mapper.prune_semantic_rays = inspect

    def record(self, mapper, labels, target, blocks, names, mode):
        self.frame += 1
        if blocks:
            scores = torch.cat(blocks)
            rows = torch.cat(
                [
                    mapper.global_rays_orig_angles,
                    mapper.global_rays_cnt,
                    scores[:, None],
                ],
                dim=1,
            )
            current = {tuple(row[:5]): tuple(row[5:]) for row in rows.tolist()}
        else:
            current = {}
        raw_max = None
        count = sum(len(t) for t in self.sampled or ())
        if count:
            features = torch.cat(self.sampled)
            aligned = mapper.encoder.align_spatial_features_with_language(
                features[:, :, None, None]
            )
            raw_max = (
                cosine(labels, aligned.reshape(count, -1), softmax=True)[:, target]
                .max()
                .item()
            )
        events = (
            []
            if self.survived is None
            else list(compare_bins(self.previous, self.survived, current))
        )
        peak = max(current, key=lambda k: current[k][1], default=None)
        old = max(self.previous, key=lambda k: self.previous[k][1], default=None)
        # Keep high-scoring bins and the previous peak, even below threshold.
        row = {
            "frame": self.frame,
            "mode": mode,
            "labels": names,
            "target": target,
            "ray_update": self.survived is not None,
            "sampled": count,
            "sampled_max": raw_max,
            "bins": len(current),
            "peak": peak,
            "maximum": current[peak][1] if peak else None,
            "previous_peak": old,
            "removed": sum(e[1] == "removed" for e in events),
            "merged": sum(e[1] == "merged" for e in events),
            "events": [e for e in events if e[0] == old or e[3] > RAY],
        }
        with self.path.open("a") as stream:
            print(json.dumps(row), file=stream)
        self.survived = None
        self.previous = current
        self.sampled = None
