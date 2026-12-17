"""Material adapter for M04 planes using the frozen T87 sensor functions."""
from functools import lru_cache

import cv2
import numpy as np
from scipy.ndimage import map_coordinates

from audit import f, points


@lru_cache(maxsize=None)
def raster(sign,occluded):
    uv = np.indices((f.H,f.W))[::-1].reshape(2,-1).T
    xyz = points(uv,sign,occluded)
    path = np.linalg.norm(xyz-f.camera(sign).origin,axis=1).reshape(f.H,f.W)
    level = np.empty((len(uv),2),dtype=int)
    for plane,(obj,_) in enumerate(f.surfaces(occluded)):
        use = xyz[:,2]==obj.center[2]
        for mode in range(2):
            rng = np.random.default_rng(97000+2*plane+mode)
            grid = rng.normal(size=(101,101))
            field = map_coordinates(grid,xyz[use,:2].T/.24+50,order=3,mode="reflect")
            level[use,mode] = np.rint(5.5*(1+np.tanh(.8*field))).astype(int)
    return path,level.reshape(f.H,f.W,2)


def render(sign,occluded,burden,seed):
    path,levels = raster(sign,occluded)
    t87 = f.t87
    bands = t87.bands()
    target = t87.FIX["surfaces"]["target"]
    electrons = np.empty((f.H,f.W,3))
    thermal = np.empty((f.H,f.W))
    for level in range(12):
        rgb = levels[...,0]==level
        surface = target | {"reflectance":.22+.44*level/11}
        photon = [t87.surface_observation(band,i,surface,path[rgb],burden,f.SCALE)[...,3]
                  for i,band in enumerate(bands[:3])]
        electrons[rgb] = t87.rgb_electrons(np.stack(photon,axis=-1))
        lw = levels[...,1]==level
        surface = target | {"temperature_K":300+16*level/11}
        radiance = t87.surface_observation(bands[3],3,surface,path[lw],burden,f.SCALE)
        thermal[lw] = radiance[...,1]+radiance[...,2]
    rng = np.random.default_rng(seed)
    rgb = t87.quantize(t87.noisy_rgb(electrons,rng),0,t87.P["rgb"]["saturation_e"],12)
    lw = t87.quantize(thermal+rng.normal(0,t87.lwir_sigma(bands[3]),thermal.shape),
                      *f.optics.thermal_window(),14)
    return (np.rint(rgb.mean(axis=-1)*255/4095).astype(np.uint8),
            np.rint(lw.astype(float)*255/16383).astype(np.uint8))


def information(image):
    arr = image.astype(float)/255
    x = cv2.Sobel(arr,-1,1,0)/8
    y = cv2.Sobel(arr,-1,0,1)/8
    a,b,d = [cv2.blur(z,(7,7)) for z in (x*x,x*y,y*y)]
    return np.stack((a+d,np.maximum(0,(a+d-np.hypot(a-d,2*b))/2)),axis=-1)
