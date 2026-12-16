"""Opt-in T87 raster adapter for the frozen PF1 current-evidence interface."""
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "tide-t89"))
from qualify import HALF, PF, RANGE, ROOT, camera_and_hits, format_codes, t87

DOMAIN = "t87-t89-pf1-software-v1"


def raster(seed, target_present, *, domain=None):
    if domain != DOMAIN:
        raise ValueError("explicit T87 PF1 software domain required")
    camera, _, initial, _, _ = camera_and_hits(False)
    support = initial != "absent"
    target = t87.Rectangle("target", (0,0,RANGE), (HALF,HALF), "target", True)
    _, surfaces = t87.geometry()
    scene = [pair for pair in surfaces if pair[0].id == "background"]
    if target_present:
        scene.append((target, target.center))
    first = np.full(support.shape, "absent", dtype="U10")
    ranges = np.zeros(support.shape)
    for r,c in zip(*np.nonzero(support), strict=True):
        _, primitive, distance = t87.hits(camera, camera.ray(c,r), scene)
        first[r,c], ranges[r,c] = primitive.id, distance
    bands = t87.bands()
    data = np.zeros((*first.shape,4,4))
    for name in ("target","background"):
        selected = first == name
        surface = t87.FIX["surfaces"][name]
        for i,band in enumerate(bands):
            data[selected,i] = t87.surface_observation(band, i, surface, ranges[selected],
                                                        .5, .024)
    rng = np.random.default_rng(seed)
    electrons = t87.noisy_rgb(t87.rgb_electrons(data[support,:3,3]), rng)
    band = bands[3]
    thermal = data[support,3,1:3].sum(axis=-1)
    thermal += rng.normal(0,t87.lwir_sigma(band),len(thermal))
    window = tuple(band.weight @ t87.planck(band.wavelength,t)
                   for t in t87.LWIR["radiance_window_K"])
    native = np.zeros((*first.shape,4),dtype=np.uint16)
    native[support,:3] = t87.quantize(electrons,0,t87.P["rgb"]["saturation_e"],12)
    native[support,3] = t87.quantize(thermal,*window,14)
    codes,masks = format_codes(native,support)
    return codes,masks,native,first,ranges
