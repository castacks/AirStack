"""Predeclared optical preflight and independent synthetic history evaluation."""
from functools import lru_cache
import math
import random
import sys

import numpy as np

from study import ROOT, camera_and_hits, format_codes, t87
from conditioning import CONFIG, condition
from dynamics import MODEL, ZERO, advance, burden, stationary, transition

sys.path.insert(0,str(ROOT/"m10/preflight"))
from baseline import FEATURES, predict_frame

STRATA = (("clear",0,False),("atmospheric_nominal",1,False),
          ("atmospheric_moderate",6,False),("atmospheric_heavy",12,False),
          ("solid",0,True),("combined_nominal",1,True),
          ("combined_moderate",6,True),("combined_heavy",12,True))


@lru_cache(maxsize=2)
def scene(hidden):
    camera,_,valid,_,_ = camera_and_hits(False)
    support = valid!="absent"
    target = t87.Rectangle("target",(0,0,10),(.60,.60),"target",True)
    foreground = t87.Rectangle("foreground",(0,0,4),(.30,.24),"foreground")
    _,surfaces = t87.geometry()
    background, = [x for x in surfaces if x[0].id=="background"]
    geometry = (background,(target,target.center))
    if hidden:
        geometry += ((foreground,foreground.center),)
    path,ids = np.zeros(support.shape),np.full(support.shape,"absent",dtype="U10")
    for r,c in zip(*np.nonzero(support),strict=True):
        _,first,length = t87.hits(camera,camera.ray(c,r),geometry)
        path[r,c],ids[r,c]=length,first.id
    assert int((ids=="target").sum())==(0 if hidden else 9)
    return support,path,ids


def optical_preflight(multiplier,hidden):
    support,path,_ = scene(hidden)
    scale = .024*multiplier
    band = t87.bands()
    bound = float(path[support].max()*.5*scale*max(b.extinction_ratio.max() for b in band))
    try:
        for b in band:
            t87.attenuation(b,path[support],.5,scale)
    except ValueError as error:
        if str(error)!="outside thin-fog optical-depth scope":
            raise
        return {"supported":False,"max_spectral_tau":bound,"reason":str(error)}
    return {"supported":True,"max_spectral_tau":bound,"reason":None}


def render(value,scale,hidden,seed):
    support,path,ids = scene(hidden)
    bands = t87.bands()
    optical = np.zeros((*support.shape,4,4))
    for key in ("target","foreground","background"):
        mask = ids==key
        for i,b in enumerate(bands):
            optical[mask,i] = t87.surface_observation(
                b,i,t87.FIX["surfaces"][key],path[mask],value,scale)
    rng = np.random.default_rng(seed)
    electrons = t87.noisy_rgb(t87.rgb_electrons(optical[support,:3,3]),rng)
    thermal = optical[support,3,1:3].sum(axis=-1)
    thermal += rng.normal(0,t87.lwir_sigma(bands[3]),len(thermal))
    win = [bands[3].weight @ t87.planck(bands[3].wavelength,temp)
           for temp in t87.LWIR["radiance_window_K"]]
    native = np.zeros((*support.shape,4),dtype=np.uint16)
    native[support,:3] = t87.quantize(electrons,0,t87.P["rgb"]["saturation_e"],12)
    native[support,3] = t87.quantize(thermal,*win,14)
    return format_codes(native,support)


def dynamic(index,slot,issue_template):
    _,multiplier,hidden = STRATA[index]
    base = 100*index+slot
    rng = random.Random(9300000+base)
    field = stationary(rng,CONFIG["sigma"],MODEL.size)
    start = burden(field,0.) if multiplier else 0.
    forecast = {"status":"out_of_domain_clear","conditioning_ess":None}
    if multiplier == 1:
        current,_ = render(start,.024,False,9400000+base)
        issue = issue_template | {"id":f"t93-history-{index}-{slot}",
                                  "codes":current[12,16].tolist()}
        forecast = condition(issue)
    # No truth or future exposure exists in the conditioning call above.
    future = advance(field,ZERO,transition(2.,CONFIG["tau_s"],CONFIG["sigma"]),rng)
    later = burden(future,2.) if multiplier else 0.
    codes,masks = render(later,.024*multiplier,hidden,9500000+base)
    metadata = dict(zip(FEATURES,("1995","1995","1","","0"),strict=True))
    proposals = predict_frame(metadata,codes,masks)
    return {"history_seed":9300000+base,"issue_burden":start,"target_burden":later,
            "visible_target":not hidden,"forecast_status":forecast["status"],
            "ess":forecast["conditioning_ess"],"raw_frontend_candidates":[row[3] != "" for row in proposals],
            "domain_qualified":False,"admitted":False,"p0":None,"p1":None,
            "reason":"outside_fixed_T92_atmosphere"}


def summarize(outcomes):
    n = len(outcomes)
    if not n:
        return None
    positive = sum(r["visible_target"] for r in outcomes)
    result = {"n":n,"calibration_domain_coverage":sum(r["domain_qualified"] for r in outcomes)/n,
              "forecast_admission_rate":sum(r["admitted"] for r in outcomes)/n,
              "forecast_valid_count":sum(r["forecast_status"]=="conditioned" for r in outcomes),
              "ess":[r["ess"] for r in outcomes if r["ess"] is not None]}
    for p in ("p0","p1"):
        issued = [r for r in outcomes if r[p] is not None]
        hits = sum(r[p]<=1. and r["visible_target"] for r in issued)
        localization = [r[p] for r in issued if r["visible_target"]]
        result[p] = {"issued":len(issued),"correct":hits,"incorrect":len(issued)-hits,
                     "coverage":len(issued)/n,"abstention":1-len(issued)/n,
                     "selective_risk":(len(issued)-hits)/len(issued) if issued else None,
                     "false_issuance_rate":sum(not r["visible_target"] for r in issued)/(n-positive) if n>positive else None,
                     "missed_target_rate":(positive-hits)/positive if positive else None,
                     "mean_localization_error_px":float(np.mean(localization)) if localization else None}
    changed = [r for r in outcomes if r["p0"] is not None and r["p1"] is None]
    result["vetoes"]={"correct":sum(not r["visible_target"] or r["p0"]>1 for r in changed),
                      "incorrect":sum(r["visible_target"] and r["p0"]<=1 for r in changed)}
    matrix=np.asarray([[(r["p1"] is not None)-(r["p0"] is not None),
                        int(r["p1"] is not None and r["visible_target"] and r["p1"]<=1)-
                        int(r["p0"] is not None and r["visible_target"] and r["p0"]<=1)] for r in outcomes])
    rng=np.random.default_rng(93093)
    boots=matrix[rng.integers(n,size=(2000,n))].mean(axis=1)
    result["paired_coverage_and_correct_issue_delta"]={"mean":matrix.mean(axis=0).tolist(),
                                                       "bootstrap95":np.quantile(boots,[.025,.975],axis=0).tolist(),
                                                       "zero_discordance_wilson_upper":3.8416/(n+3.8416) if not changed else None}
    return result
