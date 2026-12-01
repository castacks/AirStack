"""Independent radiance projection, optical integration and detector coding."""

import numpy as np


def sensor_grid(shape, samples):
    height, width = shape
    y = (np.arange(height * samples) + .5) / samples - .5
    x = (np.arange(width * samples) + .5) / samples - .5
    return np.meshgrid(x, y)


def project(grid, center, degrees, width, marker):
    """Render continuous square support and a planar two-color radiance pattern."""
    x, y = grid
    dx, dy = x - center[0], y - center[1]
    angle = np.deg2rad(degrees)
    u = np.cos(angle) * dx + np.sin(angle) * dy
    v = -np.sin(angle) * dx + np.cos(angle) * dy
    support = (np.abs(u) < width / 2) & (np.abs(v) < width / 2)
    print_area = (np.abs(u) < 2) & (np.abs(v) < 2) & support
    if marker == "blank":
        color = np.zeros_like(x)
    elif marker == "stripe":
        color = np.where(u < 0, 1., -1.) * print_area
    elif marker in ("checker", "inverse"):
        sign = 1 if marker == "checker" else -1
        color = np.where((u < 0) == (v < 0), sign, -sign) * print_area
    else:
        raise ValueError("unknown printed pattern")
    return support.astype(float), color


def integrate(radiance, shape, samples, sigma_px):
    """Apply a separable optical PSF on the fine grid and integrate pixel area."""
    if sigma_px:
        sigma = samples * sigma_px
        radius = int(np.ceil(3.5 * sigma))
        nodes = np.arange(-radius, radius + 1)
        kernel = np.exp(-.5 * (nodes / sigma)**2)
        kernel /= kernel.sum()
        for axis in (0, 1):
            radiance = np.apply_along_axis(np.convolve, axis, radiance, kernel, mode="same")
    height, width = shape
    return radiance.reshape(height, samples, width, samples).mean(axis=(1, 3))


def digitize(noisy_background, luma, color, contrast, amplitude, mix):
    """Mix each RGB channel toward their mean, preserving the achromatic signal."""
    if not 0 <= mix <= 1:
        raise ValueError("channel mixing lies outside its physical range")
    achromatic = noisy_background[..., :3] + np.rint(contrast * luma).astype(np.int32)[..., None]
    opponent = np.rint((1 - mix) * amplitude * color).astype(np.int32)
    visible = achromatic.copy()
    visible[..., 0] += opponent
    visible[..., 2] -= opponent
    if not np.all((0 < visible) & (visible < 4095)):
        raise ValueError("unexpected chromatic clipping")
    return visible, achromatic
