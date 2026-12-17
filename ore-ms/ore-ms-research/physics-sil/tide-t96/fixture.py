"""Moving M04 cameras and T87 spectral sensing of a fixed material coating."""
from functools import lru_cache
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/"tide-t94"))
import optics
from study94 import TEMPLATE

t87 = optics.t87
W, H = 120, 90
K = np.array([[120.,0,59.5],[0,120.,44.5],[0,0,1.]])
SCALE = .024
SURFACES = (
    t87.Rectangle("wall", (0,0,10), (12,9), "wall"),
    t87.Rectangle("left", (-1.45,-.32,6.8), (1.1,1.28), "left"),
    t87.Rectangle("right", (1.56,.54,8.2), (1.2,1.36), "right"),
    t87.Rectangle("foreground", (.12,-.1,4.5), (.47,.70), "foreground"),
)


@lru_cache(maxsize=None)
def camera(sign):
    angle = sign*.025
    c, s = np.cos(angle), np.sin(angle)
    return t87.Camera(W,H,120.,120.,59.5,44.5,(sign*.32,sign*.08,0.),
                      ((c,0.,-s),(0.,1.,0.),(s,0.,c)))


def surfaces(occluded):
    return tuple((r,r.center) for r in (SURFACES if occluded else SURFACES[:-1]))


def first_point(cam, u, v, occluded):
    ray = np.asarray(cam.ray(u,v))
    _, obj, distance = t87.hits(cam, ray, surfaces(occluded))
    return np.asarray(cam.origin)+distance*ray, distance, obj.id


def palette(point, plane):
    """Twelve scalar reflectance levels and twelve temperature levels."""
    x,y,_ = point
    phase = len(plane)*.71
    rgb = .5 + .22*np.sin(8.1*x+phase)*np.sin(8.7*y) + .20*np.sin(16.3*x+5.2*y+phase)
    lwir = .5 + .23*np.cos(8.6*x-9.2*y+phase)*np.sin(9.7*y+phase) + .20*np.cos(14.1*x+6.6*y)
    return round(11*rgb),round(11*lwir)


@lru_cache(maxsize=None)
def raster(sign, occluded):
    path = np.empty((H,W))
    materials = np.empty((H,W,2), dtype=int)
    cam = camera(sign)
    for v,u in np.ndindex(H,W):
        xyz,path[v,u],plane = first_point(cam,u,v,occluded)
        materials[v,u] = palette(xyz,plane)
    return path,materials


def preflight():
    max_ray = max(raster(sign,g)[0].max() for sign in (-1,0,1) for g in (False,True))
    for band in t87.bands():
        t87.attenuation(band,max_ray,1.,SCALE)
    return float(max_ray*SCALE*max(b.extinction_ratio.max() for b in t87.bands()))


def render(sign, occluded, burden, seed):
    path, material = raster(sign,occluded)
    surface = t87.FIX["surfaces"]["target"]
    electrons = np.empty((H,W,3))
    thermal = np.empty((H,W))
    bands = t87.bands()
    for level in range(12):
        rgb = material[...,0]==level
        rgb_surface = surface | {"reflectance": .16+.58*level/11}
        photon = np.stack([t87.surface_observation(band,i,rgb_surface,path[rgb],burden,SCALE)[...,3]
                           for i,band in enumerate(bands[:3])],axis=-1)
        electrons[rgb] = t87.rgb_electrons(photon)
        lw = material[...,1]==level
        lw_surface = surface | {"temperature_K":296.+24.*level/11}
        values = t87.surface_observation(bands[3],3,lw_surface,path[lw],burden,SCALE)
        thermal[lw] = values[...,1]+values[...,2]
    rng = np.random.default_rng(seed)
    rgb = t87.quantize(t87.noisy_rgb(electrons,rng),0,t87.P["rgb"]["saturation_e"],12)
    lwir = t87.quantize(thermal+rng.normal(0,t87.lwir_sigma(bands[3]),thermal.shape),
                        *optics.thermal_window(),14)
    return (np.rint(rgb.mean(axis=-1)*255/4095).astype(np.uint8),
            np.rint(lwir.astype(float)*255/16383).astype(np.uint8))


def photometer(burden, seed):
    surface = t87.FIX["surfaces"]["target"]
    electron,thermal = optics.signal(surface,10.,burden)
    rng = np.random.default_rng(seed)
    rgb = t87.quantize(t87.noisy_rgb(electron,rng),0,t87.P["rgb"]["saturation_e"],12)
    lwir = t87.quantize(thermal+rng.normal(0,t87.lwir_sigma(t87.bands()[3])),
                        *optics.thermal_window(),14)
    formatted, _ = optics.format_codes(np.r_[rgb,lwir].reshape(1,1,4),np.ones((1,1),bool))
    return formatted[0,0].tolist()


def transmission(burden):
    values = []
    for band in t87.bands():
        trans,_ = t87.attenuation(band,10.,burden,SCALE)
        values.append(trans @ band.weight / band.weight.sum())
    return np.stack((np.mean(values[:3],axis=0),values[3]),axis=-1)
