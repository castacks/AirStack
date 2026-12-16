"""Fixed-format conversion and common-support PF1 projection of the T87 scene."""
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
T87 = HERE.parent / "tide-t87"
sys.path.insert(0, str(T87))
import observation as t87

PF1 = ROOT / "m10/preflight"
P = json.loads((HERE / "protocol.json").read_text())
PF = json.loads((PF1 / "config.json").read_text())
SOURCE_TOP = 2**t87.LWIR["code_bits"] - 1
DEST_TOP = 2**t87.P["rgb"]["adc_bits"] - 1


def format_codes(native, support):
    """Map fixed simulated rails. Preserve RGB integers and explicit absence."""
    if (native.dtype != np.uint16 or support.dtype != np.bool_ or
            native.shape != (*support.shape, 4) or (native[..., :3] > DEST_TOP).any()
            or (native[..., 3] > SOURCE_TOP).any()):
        raise ValueError("T87 raster contract")
    output = native.copy()
    thermal = native[..., 3].astype(np.uint32)
    output[..., 3] = (thermal * DEST_TOP + SOURCE_TOP // 2) // SOURCE_TOP
    output[~support] = 0
    valid = np.where((output == 0) | (output == DEST_TOP), 2, 1)
    return output, np.where(support[..., None], valid, 0).astype(np.uint8)


def camera_and_hits(foreground):
    camera, scene = t87.geometry()
    width, height = PF["grid"]
    f = PF["focal_px"]
    virtual = t87.Camera(width, height, f, f, (width-1)/2, (height-1)/2,
                         camera.origin, camera.axes)
    if not foreground:
        scene = [entry for entry in scene if entry[0].id != "foreground"]
    shape = (height, width)
    first = np.full(shape, "absent", dtype="U10")
    path = np.zeros(shape)
    projected = np.zeros(shape, dtype=bool)
    coordinates = np.empty((*shape, 2))
    for row, col in np.ndindex(shape):
        ray = virtual.ray(col, row)
        u, v = camera.project(ray)
        coordinates[row, col] = (u, v)
        if not (-0.5 <= u < camera.width-0.5 and -0.5 <= v < camera.height-0.5):
            continue
        potential, surface, distance = t87.hits(virtual, ray, scene)
        projected[row, col] = potential is not None
        if surface is not None:
            first[row, col], path[row, col] = surface.id, distance
    return virtual, coordinates, first, path, projected


def pf1_observation(burden, rng):
    """Evaluate frozen T87 sensor kernels on in-support PF1 rays."""
    camera, coordinate, first, distance, projected = camera_and_hits(
        P["primary"]["foreground_present"])
    native = np.zeros((*first.shape, 4), dtype=np.uint16)
    band_models = t87.bands()
    supported = first != "absent"
    if not supported.any():
        raise ValueError("no co-indexed T87 scene support")
    # PF1 changes sampling coordinates only. Keep the T87 sensor and noise settings.
    moments = np.empty((*first.shape, 3))
    thermal = np.empty(first.shape)
    scale = t87.FOG["beta550_per_burden_m_inv"][1]
    for name, surface in t87.FIX["surfaces"].items():
        hit = first == name
        for channel, band in enumerate(band_models):
            components = t87.surface_observation(
                band, channel, surface, distance[hit], burden, scale)
            if channel == 3:
                thermal[hit] = components[..., 1] + components[..., 2]
            else:
                moments[hit, channel] = components[..., 3]
    electrons = t87.noisy_rgb(t87.rgb_electrons(moments[supported]), rng)
    native[..., :3][supported] = t87.quantize(
        electrons, 0, t87.P["rgb"]["saturation_e"], t87.P["rgb"]["adc_bits"])
    band = band_models[-1]
    low, high = (band.weight @ t87.planck(band.wavelength, kelvin)
                 for kelvin in t87.LWIR["radiance_window_K"])
    native[..., 3][supported] = t87.quantize(
        thermal[supported] + rng.normal(0, t87.lwir_sigma(band), supported.sum()),
        low, high, t87.LWIR["code_bits"])
    codes, masks = format_codes(native, supported)
    return camera, coordinate, first, distance, projected, native, codes, masks


def analytical_projection(foreground):
    """Independent plane membership for glass-free co-located ideal sensors."""
    width, height = PF["grid"]
    fixture = t87.FIX
    w, h = fixture["grid_wh"]
    hfov = t87.P["lwir"]["hfov_deg"]
    focal = w / (2 * np.tan(hfov * np.pi / 360))
    row, col = np.indices((height, width))
    u = (col-(width-1)/2) / PF["focal_px"]
    v = (row-(height-1)/2) / PF["focal_px"]
    x = (w-1)/2 + focal * u
    y = (h-1)/2 + focal * v
    common = (x >= -.5) & (x < w-.5) & (y >= -.5) & (y < h-.5)
    first = np.full(x.shape, "absent", dtype="U10")
    distance = np.zeros(x.shape)
    masks = {}
    for name in ("background", "target", "foreground"):
        surface = fixture["surfaces"][name]
        cx, cy = surface["projected_xy_px"]
        hx, hy = surface["projected_half_xy_px"]
        inside = common & (abs(x-cx) <= hx) & (abs(y-cy) <= hy)
        masks[name] = inside
        if name != "foreground" or foreground:
            first[inside] = name
            distance[inside] = surface["z_m"] * np.sqrt(1+u[inside]**2+v[inside]**2)
    return np.stack([x, y], axis=-1), first, distance, masks["target"]


def verify_geometry(coordinates, first, distance, projected, foreground):
    xy_ref, first_ref, distance_ref, projected_ref = analytical_projection(foreground)
    projection_error = float(np.max(abs(xy_ref - coordinates)))
    slant_error = float(np.max(abs(distance_ref - distance)))
    tol = P["tolerances"]
    if not (projection_error <= tol["projection_abs_px"] and
            slant_error <= tol["slant_range_abs_m"] and
            np.array_equal(first, first_ref) and np.array_equal(projected, projected_ref)):
        raise AssertionError("projection/first-hit reference mismatch")
    return {
        "max_projection_error_px": projection_error,
        "max_slant_error_m": slant_error,
        "first_hits": {name: int((first == name).sum()) for name in
                       ("target", "foreground", "background", "absent")},
        "target_projected": int(projected.sum()),
        "center_first_hit": str(first[12, 16]), "center_path_m": float(distance[12, 16]),
    }
