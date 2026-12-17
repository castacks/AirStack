"""T94 preparation of physically contrasted T87/PF1 observations."""
from functools import lru_cache
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent/"tide-t91"),str(HERE.parent/"tide-t90")]
from projection_adapter import ROOT, PF, camera_and_hits, format_codes, t87
from conditioning import CONFIG, condition
from dynamics import MODEL, ZERO, advance, burden, stationary, transition

sys.path.insert(0,str(ROOT/"m10/preflight"))
from baseline import FEATURES, predict_frame

RGB = ((.56,.61),(.41,.48),(.27,.34))
DT = ((.30,.90),(1.65,2.45),(4.,6.))
LIMITS = np.array([PF["frontends"]["rgb_min_delta"],PF["frontends"]["lwir_min_delta"]])
META = dict(zip(FEATURES,("1995","1995","1","","0"),strict=True))


@lru_cache(maxsize=4)
def scene(kind):
    camera,_,initial,_,_=camera_and_hits(False)
    supported=initial!="absent"
    _,surfaces=t87.geometry()
    surfaces=[p for p in surfaces if p[0].id=="background"]
    if kind!="absent":
        tar=t87.Rectangle("target",(0,0,10),(.6,.6),"target",True)
        surfaces.append((tar,tar.center))
    if kind in ("partial","hidden"):
        fg=t87.Rectangle("foreground",(-.20,0,4) if kind=="partial" else (0,0,4),
                         (.09,.24) if kind=="partial" else (.30,.24),"foreground")
        surfaces.append((fg,fg.center))
    first=np.full(supported.shape,"absent",dtype="U10")
    path=np.zeros(supported.shape)
    for row,col in zip(*np.nonzero(supported),strict=True):
        _,obj,distance=t87.hits(camera,camera.ray(col,row),surfaces)
        first[row,col],path[row,col]=obj.id,distance
    r,c=np.indices(path.shape)
    truth=(abs(r-12)<=1)&(abs(c-16)<=1)
    if kind=="partial":
        truth &= c!=15
    if kind in ("hidden","absent"):
        truth[:]=False
    assert np.array_equal(first=="target",truth)
    return supported,first,path


def preflight():
    checks={}
    for kind in ("full","partial","hidden","absent"):
        supported,_,path=scene(kind)
        for b in t87.bands():
            t87.attenuation(b,path[supported],1.,.024)
        checks[kind]=float(path.max()*.024*max(b.extinction_ratio.max() for b in t87.bands()))
    return checks


def materials(rho,delta_t):
    t=t87.FIX["surfaces"]["target"]["temperature_K"]
    return t87.FIX["surfaces"] | {
        "background":t87.FIX["surfaces"]["background"] |
        {"reflectance":rho,"temperature_K":t-delta_t}}


@lru_cache(maxsize=1)
def thermal_window():
    band=t87.bands()[3]
    return tuple(band.weight @ t87.planck(band.wavelength,t)
                 for t in t87.LWIR["radiance_window_K"])


def signal(surface,path,value):
    spectral=np.stack([t87.surface_observation(b,i,surface,path,value,.024)
                for i,b in enumerate(t87.bands())],axis=-2)
    electrons=t87.rgb_electrons(spectral[...,:3,3])
    thermal=spectral[...,3,1]+spectral[...,3,2]
    return electrons,thermal


def contrast(surface,value):
    """Expected center-ray signal difference and single-pixel contrast noise."""
    target_e,target_lw=signal(surface["target"],10.,value)
    bg_e,bg_lw=signal(surface["background"],12.,value)
    well=t87.P["rgb"]["saturation_e"]
    lo,hi=thermal_window()
    difference=np.stack(((target_e-bg_e).mean(axis=-1)/well,(target_lw-bg_lw)/(hi-lo)),axis=-1)
    noise=np.stack((np.sqrt((target_e+bg_e+2*t87.P["rgb"]["read_noise_e_rms"]**2).sum(axis=-1))/(3*well),
                    np.full_like(target_lw,np.sqrt(2)*t87.lwir_sigma(t87.bands()[3])/(hi-lo))),axis=-1)
    return difference,difference/noise


def render(kind,surface,value,seed):
    support,first,path=scene(kind)
    electrons=np.zeros((*path.shape,3))
    thermal=np.zeros(path.shape)
    for name in ("foreground","target","background"):
        mask=first==name
        electrons[mask],thermal[mask]=signal(surface[name],path[mask],value)
    rng=np.random.default_rng(seed)
    e=t87.noisy_rgb(electrons[support],rng)
    lw=thermal[support]+rng.normal(0,t87.lwir_sigma(t87.bands()[3]),support.sum())
    native=np.zeros((*path.shape,4),dtype=np.uint16)
    native[support,:3]=t87.quantize(e,0,t87.P["rgb"]["saturation_e"],12)
    native[support,3]=t87.quantize(lw,*thermal_window(),14)
    return format_codes(native,support)


def observed_contrast(codes,kind):
    _,first,_=scene(kind)
    if not (first=="target").any():
        return None
    # Ray positions and current reference patch are fixed by the fixture.
    mean=codes[first=="target"].mean(axis=0)-codes[first=="background"].mean(axis=0)
    return np.r_[mean[:3].mean(),mean[3]]/4095


def proposals(codes,masks,kind):
    visible=kind in ("full","partial")
    report=[]
    for arm,_,_,x,y,support,score,reason in predict_frame(META,codes,masks)[:2]:
        exists=x!=""
        error=float(np.hypot(float(x)-16,float(y)-12)) if exists and visible else None
        report.append({"arm":arm,"proposal":exists,"correct":error is not None and error<=1.,
                       "false_proposal":exists and not visible,"missed":visible and (error is None or error>1.),
                       "error_px":error,"score":score,"reason":reason,"support":support})
    return report
