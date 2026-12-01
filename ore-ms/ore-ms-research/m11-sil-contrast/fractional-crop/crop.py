"""Common optical sampling and score computation for the T05 crop contrast."""

import numpy as np


def axes(position, fractional, offsets):
    if not position[0] or not position[1]:
        return (), ()
    center = tuple(map(float, position))
    if not fractional:
        center = tuple(round(value - .5) + .5 for value in center)
    return tuple(tuple(value + offset for offset in offsets) for value in center)


def sample(rgb, valid, xs, ys):
    """Return an interpolated opponent patch, with strictly valid weighted support."""
    if not xs or not ys:
        return None, "no_proposal"
    x, y = np.meshgrid(xs, ys)
    if not np.isfinite(x).all() or not np.isfinite(y).all():
        return None, "out_of_raster"
    left, top = np.floor(x).astype(np.int64), np.floor(y).astype(np.int64)
    dx, dy = x - left, y - top
    height, width = rgb.shape[:2]
    contributors = []
    for ox, wx in ((0, 1 - dx), (1, dx)):
        for oy, wy in ((0, 1 - dy), (1, dy)):
            weights = wx * wy
            active = weights > 0
            col, row = (left + ox)[active], (top + oy)[active]
            if np.any((col < 0) | (col >= width) | (row < 0) | (row >= height)):
                return None, "out_of_raster"
            contributors.append((active, row, col, weights[active]))
    patch = np.zeros_like(x, dtype=np.float64)
    for active, row, col, weights in contributors:
        if not np.all(valid[row, col] == 1):
            return None, "invalid_pixels"
        observed = rgb[row, col].astype(np.int32)
        patch[active] += weights * (observed[:, 0] - observed[:, 2])
    return patch, "measured"


def score(patch, reason, rule):
    if patch is None:
        return "unavailable", reason, None, None
    means = patch.reshape(2, 2, 2, 2).mean(axis=(1, 3)).ravel()
    strength = float(np.abs(means).mean())
    if strength < rule["minimum_chroma_codes"]:
        return "unavailable", "weak_chroma", strength, None
    agreement = float(means @ rule["cue_signs"] / (4 * strength))
    state = "match" if agreement >= rule["minimum_template_agreement"] else "mismatch"
    return state, "measured", strength, agreement
