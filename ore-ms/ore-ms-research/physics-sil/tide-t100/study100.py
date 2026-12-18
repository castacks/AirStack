"""Bounded semi-synthetic forecasting and measured geometric evaluation."""
import argparse
from collections import Counter
import json
from pathlib import Path
import random
import subprocess
import sys

import cv2
import numpy as np

from model import (HERE, BINS, ENC, SCALES, SEEDS, Transport, blend, geometry,
                   gray, load, medium, prior, quality, roster)
sys.path.insert(0,str(HERE.parent/"tide-t95"))
from study95 import crps

N=64
ENDPOINTS=("burden","transmission","gradient_energy","structure_min_eigenvalue")


def timeline(info,needed,seed):
    stamps=sorted({int(source["clocks"][0][i]) for m,source in info.items() for i in needed[m]})
    times=(np.array(stamps,dtype=np.int64)-stamps[0])/1e9
    rng=random.Random(seed)
    state=prior.stationary(rng,prior.CONFIG["sigma"],prior.MODEL.size)
    records={stamps[0]:(times[0],state)}
    for i,step in enumerate(np.diff(times),1):
        state=prior.advance(state,prior.ZERO,prior.transition(float(step),prior.CONFIG["tau_s"],
                                                            prior.CONFIG["sigma"]),rng)
        records[stamps[i]]=(times[i],state)
    return records


def forecast(state,time,dt,seed):
    rng=random.Random(seed)
    update=prior.transition(dt,prior.CONFIG["tau_s"],prior.CONFIG["sigma"])
    propagated=[prior.advance(state,prior.ZERO,update,rng) for _ in range(N)]
    return np.array([[float(medium(10.,s,t)) for s,t in
                      ((state,time),(state,time+dt),*[(u,time+dt) for u in propagated])]]).ravel()


def emission(image,transport,state,time,encoding):
    return blend(image.raw,transport.evaluate(image.column(state,time)),image.valid,encoding)


def crop(im):
    h,w=im.shape
    return im[h//2-80:h//2+80,w//2-160:w//2+160]


def grouped(x,m):
    return x[..., :3].mean(axis=-1) if m=="rgb" else x[...,3]


def predicted(issue_q,b,tx,y_b,y_tx,y_q):
    ratio=(tx/tx[0])**2
    draws=[np.repeat(0,N),np.repeat(1,N),np.arange(2,N+2)]
    quantities=(b,tx,ratio*issue_q[0],ratio*issue_q[1])
    targets=(y_b,y_tx,*y_q)
    result={}
    for name,values,target in zip(ENDPOINTS,quantities,targets,strict=True):
        samples=np.stack([values[d] for d in draws])
        result[name]={"target":float(target),"mean":samples.mean(axis=1).tolist(),
                      "sd":samples.std(axis=1).tolist(),"crps":crps(samples,target).tolist()}
    return result


def summary(rows):
    report={}
    rng=np.random.default_rng(100200)
    for s in SCALES:
        report[s]={}
        for encoding in ("RGB-E0","RGB-E1","LWIR-E0"):
            report[s][encoding]={}
            for horizon in BINS:
                candidates=[r for r in rows if (r["scenario"],r["encoding"],r["horizon"])==
                            (s,encoding,horizon)]
                if not candidates:
                    continue
                seeds=sorted({r["seed"] for r in candidates})
                record={"histories":len(seeds),"pairs_per_history":len(candidates)//len(seeds)}
                indices=rng.integers(len(seeds),size=(2000,len(seeds)))
                for k in ENDPOINTS:
                    x=np.array([np.mean([r["scores"][k]["crps"] for r in candidates if r["seed"]==seed],
                                        axis=0) for seed in seeds])
                    boot=x[indices].mean(axis=1)
                    record[k]={"crps":x.mean(axis=0).tolist(),"p2_relative_to_p0_p1":[
                        {"delta":float(x[:,2].mean()/x[:,i].mean()-1),
                         "interval":np.quantile(boot[:,2]/boot[:,i]-1,[.025,.975]).tolist()}
                        if x[:,i].mean()>0 and (boot[:,i]>0).all() else None for i in (0,1)]}
                report[s][encoding][horizon]=record
    return report


def main(root,out):
    for manifest in ("PROTOCOL.sha256","SOURCE_SHA256SUMS.txt"):
        subprocess.run(["sha256sum","--quiet","-c",manifest],cwd=HERE,check=True)
    cv2.setNumThreads(1)
    out.mkdir()
    info=load(root)
    pairs=roster(info)
    needed={m:sorted({i for s in groups.values() for a,b,_ in s["pairs"] for i in (a,b)})
            for m,groups in pairs.items()}
    all_frames={m:sorted(meta["frames"]) for m,meta in info.items()}
    thermal_path=root/"staged"/"pilot"/"sync_data"/prior.SEQ/"thr"/"img_left"/"000000.png"
    stage_manifest=json.loads((root/"staged"/"source-manifest.json").read_text())
    assert prior.sha(thermal_path)==stage_manifest["records"][0]["cameras"]["thr"]["left"]["sha256"]
    thermal_range=np.percentile(cv2.imread(str(thermal_path),-1),[1,99])
    assert thermal_range[1]>thermal_range[0]
    transport={s:Transport(scale) for s,scale in SCALES.items()}
    domain=[]
    rows=[]
    diagnostics=[]
    geometry_seed=None
    original=timeline(info,all_frames,SEEDS[0])
    assert original==timeline(info,all_frames,SEEDS[0])
    for m,meta in info.items():
        image=next(iter(meta["frames"].values()))[0]
        for encoding in ENC[m]:
            n=int(image.valid.sum())
            np.testing.assert_array_equal(blend(image.raw,np.ones((n,4)),image.valid,encoding),image.raw)
    for seed in SEEDS:
        history=timeline(info,all_frames,seed)
        peak=max(np.max(image.column(*history[int(meta["clocks"][0][i])][::-1]),initial=0)
                 for m,meta in info.items() for i in all_frames[m] for image in meta["frames"][i])
        accepted={}
        for scenario,op in transport.items():
            tau=float(peak*op.scale*op.ext)
            accepted[scenario]=tau<=.30
            domain.append({"seed":seed,"scenario":scenario,"max_spectral_tau":tau,
                           "accepted":accepted[scenario]})
        geometric=geometry_seed is None and all(accepted.values())
        if geometric:
            geometry_seed=seed
        cases={s:op for s,op in transport.items() if accepted[s]}
        if geometric:
            cases={"clear":None}|cases
        for scenario,op in cases.items():
            for m,meta in info.items():
                clock=meta["clocks"][0]
                for encoding in ENC[m]:
                    images={}
                    observation={}
                    for i in needed[m]:
                        t,state=history[int(clock[i])]
                        left,right=meta["frames"][i]
                        im=left.raw if op is None else emission(left,op,state,t,encoding)
                        if op is not None:
                            np.testing.assert_array_equal(im[~left.valid],left.raw[~left.valid])
                        a=gray(im,m,thermal_range)
                        observation[i]=(quality(crop(a)),float(medium(10.,state,t)))
                        if geometric:
                            im=right.raw if op is None else emission(right,op,state,t,encoding)
                            images[i]=(a,gray(im,m,thermal_range))
                    for h,group in pairs[m].items():
                        for i,j,elapsed in group["pairs"]:
                            identity={"seed":seed,"scenario":scenario,"encoding":encoding,
                                      "horizon":h,"source":i,"destination":j,"elapsed_ns":elapsed}
                            if op is not None:
                                t,state=history[int(clock[i])]
                                draws=forecast(state,t,elapsed/1e9,seed*100000+i*100+j)
                                tx=grouped(op.evaluate(10*draws),m)
                                measured,truth=observation[j]
                                target_tx=grouped(op.evaluate(10*truth),m)
                                scores=predicted(observation[i][0],draws,tx,truth,target_tx,measured)
                                rows.append(identity|{"scores":scores})
                            if geometric:
                                ref=np.linalg.solve(meta["poses"][j],meta["poses"][i])
                                a,b=images[i]
                                diagnostics.append(identity|geometry(a,b,images[j][0],meta,ref))
    reports=summary(rows)
    def status(block):
        if "gradient_energy" not in block:
            return None
        intervals=block["gradient_energy"]["p2_relative_to_p0_p1"]
        if any(i is None for i in intervals):
            return None
        return (all(i["interval"][1]<=-.05 for i in intervals),
                any(i["interval"][0]>-.05 for i in intervals))
    material={}
    sensitivity=[]
    for scenario,table in reports.items():
        for encoding,groups in table.items():
            material[scenario+"/"+encoding]={h:status(v) for h,v in groups.items()}
        for h in BINS:
            a=status(table["RGB-E0"].get(h,{}))
            b=status(table["RGB-E1"].get(h,{}))
            if a and b and ((a[0] and b[1]) or (b[0] and a[1])):
                sensitivity.append([scenario,h])
    def passes(s,e):
        group=material[s+"/"+e]
        return all(group.get(h) and group[h][0] for h in ("short","long"))
    above=any(passes(s,"LWIR-E0") or (passes(s,"RGB-E0") and passes(s,"RGB-E1")) for s in SCALES)
    rgb,lw=info["rgb"]["clocks"],info["thr"]["clocks"]
    joint=int(((np.abs(rgb[1]-rgb[0])<=2000000)&(np.abs(lw[1]-lw[0])<=2000000)&
               (np.abs(rgb[0]-lw[0])<=30000000)).sum())
    report={"protocol_sha256":prior.sha(HERE/"PROTOCOL.md"),
            "disposition":"C" if sensitivity else "A" if above else "B" if rows else "D",
            "timing":pairs,"recorded_duration_ns":{m:int(v["clocks"][0][-1]-v["clocks"][0][0]) for m,v in info.items()},
            "joint_recorded_stems":joint,"decision_run":False,"domain":domain,"forecast":reports,
            "geometry_seed":geometry_seed,"geometry_endpoint_count":len(diagnostics),"sensitivity":sensitivity,
            "thermal_range":thermal_range.tolist()}
    (out/"results.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    for name,data in (("predictive-pairs.jsonl",rows),("geometry-pairs.jsonl",diagnostics)):
        with (out/name).open("w") as stream:
            for row in data:
                stream.write(json.dumps(row,allow_nan=False)+"\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root",type=Path)
    parser.add_argument("out",type=Path)
    args=parser.parse_args()
    main(args.root,args.out)
