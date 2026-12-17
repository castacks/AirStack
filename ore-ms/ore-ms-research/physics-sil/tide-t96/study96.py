"""Execute the bounded T96 roster and retain all paired measurements."""
import argparse
import hashlib
import json
from pathlib import Path
import random
import subprocess
import sys

import cv2
import numpy as np
from scipy.stats import rankdata

from fixture import HERE, optics, photometer, preflight, render, TEMPLATE, transmission, K
from geometric import evaluate

T95 = HERE.parent/"tide-t95"
sys.path.insert(0,str(T95))
from study95 import crps, read

ROSTER = tuple(range(11000000,11000032))
CONDITIONS = ("clear","fog","fog_occlusion")
MODES = ("RGB","LWIR")


def checked_inputs():
    for folder, manifest in ((HERE,"PROTOCOL.sha256"),(HERE,"SOURCE_SHA256SUMS.txt"),
                             (T95,"FROZEN_SHA256SUMS.txt"),
                             (HERE.parent/"tide-t94","SOURCE_SHA256SUMS.txt")):
        subprocess.run(["sha256sum","--quiet","-c",manifest],cwd=folder,check=True)
    offsets = (0,100000,200000,300000)
    previous = {r["id"]+d for cohort in ("development","calibration","holdout")
                for r in read(HERE.parent/"tide-t94"/f"{cohort}-records.json") for d in offsets}
    previous.update(json.loads(line)["id"]+d
                    for line in (T95/"paired-results.jsonl").read_text().splitlines() for d in offsets)
    lo,hi = read(T95/"rejected-attempt.json")["original_slot_range"]
    previous.update(seed+d for seed in range(lo,hi+1) for d in offsets)
    roster_seeds = {seed+d for seed in ROSTER for d in offsets}
    if len(roster_seeds)!=len(ROSTER)*len(offsets) or roster_seeds & previous:
        raise ValueError("Overlapping RNG seed roster")


def gradient(image):
    image = image.astype(float)/255
    gy,gx = np.gradient(image)
    return float(np.sqrt(np.mean(gx*gx+gy*gy)))


def realize(seed):
    sign = 1 if seed%2==0 else -1
    atmosphere = random.Random(seed)
    x = optics.stationary(atmosphere,optics.CONFIG["sigma"],optics.MODEL.size)
    now = optics.burden(x,0.)
    codes = photometer(now,seed+300000)
    post = optics.condition(TEMPLATE | {"id":f"t96-{seed}","codes":codes})
    forecasts = np.array([post["prior_burden_samples"][1], post["burden_samples"][0],
                          post["burden_samples"][1]])
    optics_forecasts = transmission(forecasts)
    mean_tau = optics_forecasts.mean(axis=1)
    issue_prior = transmission(np.asarray(post["prior_burden_samples"][0])).mean(axis=0)
    images0 = [render(0,occ,value,seed+100000) for occ,value in
               ((False,0.),(False,now),(True,now))]
    issue_gradient = np.array([gradient(im) for im in images0[1]])
    predicted_gradient = issue_gradient*mean_tau/np.stack((issue_prior,mean_tau[1],mean_tau[1]))
    step = optics.transition(2.,optics.CONFIG["tau_s"],optics.CONFIG["sigma"])
    future = optics.burden(optics.advance(x,optics.ZERO,step,atmosphere),2.)
    truth = transmission(future)
    projections = {"burden_crps":crps(forecasts,future).tolist(),
                   "transmission_crps":[crps(optics_forecasts[...,m],truth[m]).tolist()
                                        for m in range(2)],
                   "predicted_gradient":predicted_gradient.tolist()}
    conditions = {}
    for k,(tag,occ,value) in enumerate(zip(CONDITIONS,(False,False,True),(0.,future,future),strict=True)):
        images1 = render(sign,occ,value,seed+200000)
        conditions[tag] = {mode:evaluate(a,b,sign,occ) | {"future_gradient":gradient(b)}
                           for mode,a,b in zip(MODES,images0[k],images1,strict=True)}
    return {"id":seed,"sign":sign,"issue_codes":codes,"conditioner":post["status"],
            "issue_burden":now,"future_burden":future,"forecast_burden_samples":forecasts.tolist(),
            "forecast":projections,"conditions":conditions}


def interval(samples):
    return np.quantile(samples,[.025,.975]).tolist()


def rank_corr(x,y):
    a,b = rankdata(x),rankdata(y)
    a -= a.mean()
    b -= b.mean()
    denominator = np.linalg.norm(a)*np.linalg.norm(b)
    return a @ b / denominator if denominator else np.nan


def summarize(rows):
    rng = np.random.default_rng(96096)
    ids = np.stack((np.arange(0,len(rows),2),np.arange(1,len(rows),2)))
    draws = ids[np.arange(2)[None,:,None],rng.integers(ids.shape[1],size=(2000,*ids.shape))]
    draws = draws.reshape(2000,-1)
    def paired_scores(values):
        scores = np.asarray(values)
        delta = scores[:,2]-scores[:,1]
        return {"means_r0_r1_r2":scores.mean(axis=0).tolist(),
                "relative_r2_vs_r1":float(delta.mean()/scores[:,1].mean()),
                "relative_interval":interval(delta[draws].mean(axis=1)/scores[draws,1].mean(axis=1))}

    report = {"histories":len(rows),"horizon_s":2,"disposition":"C","geometry":{},
              "forecast":{}}
    scalars = ("detected","tracked","consistent","cells","ransac_fraction","endpoint_median_px")
    pose_fields = ("rotation_deg","translation_direction_deg","sampson_median_px",
                   "triangulated_reprojection_median_px","conditioning_min_over_max")
    for m,mode in enumerate(MODES):
        groups = {g:[r["conditions"][g][mode] for r in rows] for g in CONDITIONS}
        reports = {}
        for group,data in groups.items():
            available = [d["pose"] is not None for d in data]
            result = {"pose_count":sum(available),"abstentions":len(data)-sum(available)}
            for label,items in [(s,data) for s in scalars]+[
                    (s,[d["pose"] for d in data if d["pose"] is not None]) for s in pose_fields]:
                values = [v[label] for v in items if v[label] is not None]
                result[label] = {"n":len(values),"median":float(np.median(values)) if values else None}
            result["paired_vs_clear"] = {}
            for key,values,clear in (("tracked",[d["tracked"] for d in data],
                                       [d["tracked"] for d in groups["clear"]]),
                                     ("consistent",[d["consistent"] for d in data],
                                        [d["consistent"] for d in groups["clear"]]),
                                     ("pose_available",available,
                                       [d["pose"] is not None for d in groups["clear"]])):
                delta = np.asarray(values,dtype=float)-np.asarray(clear,dtype=float)
                result["paired_vs_clear"][key] = {"mean":float(delta.mean()),
                                                 "interval":interval(delta[draws].mean(axis=1))}
            reports[group] = result
        report["geometry"][mode] = reports
        counts = np.array([r["consistent"] for r in groups["fog"]])
        actual = np.array([r["future_gradient"] for r in groups["fog"]])
        proxy = np.array([r["forecast"]["predicted_gradient"] for r in rows])[:,:,m]
        mse = np.abs(proxy-actual[:,None])/np.maximum(actual[:,None],1e-12)
        corr = [rank_corr(x,counts) for x in proxy.T]
        boot = np.array([rank_corr(proxy[d,2],counts[d])-rank_corr(proxy[d,1],counts[d])
                         for d in draws])
        report["forecast"][mode] = {
            "gradient_absolute_relative_error":paired_scores(mse),
            "transmission_crps":paired_scores([r["forecast"]["transmission_crps"][m] for r in rows]),
            "spearman_consistent_count":[float(v) if np.isfinite(v) else None for v in corr],
            "spearman_r2_minus_r1_interval":interval(boot[np.isfinite(boot)]) if np.isfinite(boot).any() else None}
    report["forecast"]["burden_crps"] = paired_scores([r["forecast"]["burden_crps"] for r in rows])
    return report


def main(output):
    if output.exists():
        raise FileExistsError(output)
    checked_inputs()
    if cv2.__version__!="4.13.0":
        raise ValueError("Unexpected OpenCV version")
    cv2.setNumThreads(1)
    tau = preflight()
    rows = [realize(seed) for seed in ROSTER]
    report = summarize(rows) | {"max_spectral_tau":tau,"K":K.tolist(),
                               "protocol_sha256":hashlib.sha256((HERE/"PROTOCOL.md").read_bytes()).hexdigest()}
    output.mkdir()
    (output/"results.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    with (output/"paired-results.jsonl").open("w") as stream:
        for row in rows:
            stream.write(json.dumps(row,allow_nan=False)+"\n")


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    main(parser.parse_args().output)
