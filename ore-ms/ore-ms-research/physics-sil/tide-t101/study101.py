"""Paired, measurement-conditioned forecasting on the frozen MS² pilot."""
import argparse
from functools import lru_cache
import json
from pathlib import Path
import subprocess

import cv2
import numpy as np

from measurement import HERE, N, NOISE, SCALE, infer, native, oracle, path_burden, propagate, simulate
from model import BINS, ENC, Transport, gray, load, prior, quality, roster
from study100 import crop, crps, emission, grouped, timeline

SEEDS=range(101100,101112)
ENDPOINTS=("burden","transmission","gradient_energy","structure_min_eigenvalue")


def distributions(posterior,operational,reference,transport,mode,qual):
    prior_oracle,future_oracle=reference
    burden=np.vstack((operational,future_oracle))
    trans=grouped(transport.evaluate(10*burden),mode)
    denominator=grouped(transport.evaluate(10*np.vstack((
        np.tile(posterior.issue_burden,(3,1)),prior_oracle))),mode)
    scale=(trans/denominator)**2
    np.testing.assert_array_equal(scale[0],np.ones(N))
    return (burden,trans,scale*qual[0],scale*qual[1])


def evaluate(draws,truth):
    result={}
    for name,samples,target in zip(ENDPOINTS,draws,truth,strict=True):
        result[name]={"target":float(target),"mean":samples.mean(axis=1).tolist(),
                      "sd":samples.std(axis=1).tolist(),"crps":crps(samples,target).tolist()}
    return result


def summarize(rows,seeds):
    rng=np.random.default_rng(101200)
    resample=rng.integers(len(seeds),size=(2000,len(seeds)))
    tables={}
    for noise in NOISE:
        tables[noise]={}
        for encoding in ("RGB-E0","RGB-E1","LWIR-E0"):
            tables[noise][encoding]={}
            for horizon in BINS:
                data=[r for r in rows if (r["noise"],r["encoding"],r["horizon"])==(noise,encoding,horizon)]
                scores={}
                for name in ENDPOINTS:
                    values=np.array([np.mean([r["scores"][name]["crps"] for r in data if r["seed"]==seed],
                                             axis=0) for seed in seeds])
                    boot=values[resample].mean(axis=1)
                    mean=values.mean(axis=0)
                    delta={}
                    for key,j in (("P0",0),("P1",1),("P3",3)):
                        relative=boot[:,2]/boot[:,j]-1 if (boot[:,j]>0).all() else None
                        delta[key]={"absolute":float(mean[2]-mean[j]),
                                    "relative":float(mean[2]/mean[j]-1) if mean[j]>0 else None,
                                    "relative_ci":np.quantile(relative,[.025,.975]).tolist()
                                    if relative is not None else None}
                    scores[name]={"crps":mean.tolist(),"P2_comparisons":delta}
                tables[noise][encoding][horizon]={"histories":len(seeds),
                                                   "pairs_per_history":len(data)//len(seeds),"scores":scores}
    return tables


def decision(tables):
    def threshold(noise,encoding,horizon):
        r=tables[noise][encoding][horizon]["scores"]["gradient_energy"]["P2_comparisons"]
        intervals=[r[p]["relative_ci"] for p in ("P0","P1")]
        return (all(x is not None and x[1]<=-.05 for x in intervals),
                any(x is not None and x[0]>-.05 for x in intervals))

    crossings=[]
    for horizon in BINS:
        for first,second in [
            (("nominal",encoding),("higher",encoding)) for encoding in ("RGB-E0","RGB-E1")
        ]+[( (noise,"RGB-E0"),(noise,"RGB-E1") ) for noise in NOISE]:
            a=threshold(*first,horizon)
            b=threshold(*second,horizon)
            if a[0] and b[1] or b[0] and a[1]:
                crossings.append([horizon,first,second])
    passes=all(threshold("nominal",encoding,h)[0] for encoding in ("RGB-E0","RGB-E1")
               for h in ("short","long"))
    return ("C" if crossings else "A" if passes else "B"),crossings


def main(root,out):
    for manifest in ("PROTOCOL.sha256","SOURCE_SHA256SUMS.txt"):
        subprocess.run(["sha256sum","--quiet","-c",manifest],cwd=HERE,check=True)
    cv2.setNumThreads(1)
    out.mkdir()
    info=load(root)
    pairs=roster(info)
    baseline=json.loads((HERE.parent/"tide-t100"/"results.json").read_text())
    assert json.loads(json.dumps(pairs))==baseline["timing"]
    thermal_range=baseline["thermal_range"]
    frames={m:sorted(meta["frames"]) for m,meta in info.items()}
    transport=Transport(SCALE)

    issues=[]
    rows=[]
    optical=[]
    seeds=[]
    for seed in SEEDS:
        history=timeline(info,frames,seed)
        peak=max(np.max(im.column(*history[int(meta["clocks"][0][i])][::-1]),initial=0)
                 for meta in info.values() for i,ims in meta["frames"].items() for im in ims)
        maximum=float(peak*SCALE*transport.ext)
        optical.append({"seed":seed,"max_spectral_tau":maximum,"admitted":maximum<=.30})
        if maximum>.30:
            continue
        seeds.append(seed)
        stamps=sorted({int(info[m]["clocks"][0][i]) for m,v in pairs.items()
                       for group in v.values() for i,_,_ in group["pairs"]})
        posteriors={}
        for j,stamp in enumerate(stamps):
            t,state=history[stamp]
            true_issue=float(path_burden(state,t))
            for noise,scale in NOISE.items():
                packet=simulate(true_issue,stamp,seed*1000+j,scale)
                post=infer(packet,scale)
                posteriors[stamp,noise]=post
                issues.append({"seed":seed,"noise":noise,"issue":packet,
                               "scorer_issue_burden":true_issue,"posterior":post.diagnostics})

        @lru_cache(maxsize=None)
        def observed(m,i,e):
            meta=info[m]
            t,state=history[int(meta["clocks"][0][i])]
            image=meta["frames"][i][0]
            synthetic=emission(image,transport,state,t,e)
            np.testing.assert_array_equal(synthetic[~image.valid],image.raw[~image.valid])
            return quality(crop(gray(synthetic,m,thermal_range)))

        for m,groups in pairs.items():
            clock=info[m]["clocks"][0]
            for horizon,group in groups.items():
                for i,j,dt in group["pairs"]:
                    issue_stamp=int(clock[i])
                    t,state=history[issue_stamp]
                    evolution_seed=seed*100000+i*100+j
                    elapsed=dt/1e9
                    operational={noise:propagate(posteriors[issue_stamp,noise],elapsed,evolution_seed)
                                 for noise in NOISE}
                    reference=oracle(state,t,elapsed,evolution_seed)
                    for encoding in ENC[m]:
                        issue_q=observed(m,i,encoding)
                        forecasts={noise:distributions(posteriors[issue_stamp,noise],operational[noise],
                                                       reference,transport,m,issue_q)
                                   for noise in NOISE}
                        # Neither the future state nor future image was used to construct the forecasts.
                        future_time,future_state=history[int(clock[j])]
                        target_b=float(path_burden(future_state,future_time))
                        target_t=float(grouped(transport.evaluate(10*target_b),m))
                        truth=(target_b,target_t,*observed(m,j,encoding))
                        for noise,draws in forecasts.items():
                            rows.append({"seed":seed,"noise":noise,"encoding":encoding,"horizon":horizon,
                                         "source":i,"destination":j,"elapsed_ns":dt,
                                         "issue_ns":issue_stamp,"target_ns":int(clock[j]),
                                         "scores":evaluate(draws,truth)})
        observed.cache_clear()
    tables=summarize(rows,seeds) if len(seeds)>=2 else {}
    disposition,crossings=decision(tables) if tables else ("D",[])
    report={"protocol_sha256":prior.sha(HERE/"PROTOCOL.md"),"disposition":disposition,
            "nominal_read_e_rms":native.READ_E,
            "nominal_lwir_radiance_sd":float(native.t87.lwir_sigma(native.t87.bands()[3])),
            "t90_scale":native.SCALE,"effective_column_ratio":SCALE/native.SCALE,
            "historical_t90_ess":170.20,"particles":2048,"optical":optical,
            "retained_seeds":seeds,"issue_rows":len(issues),"score_rows":len(rows),
            "joint_recorded_stems":baseline["joint_recorded_stems"],"multispectral_decision":False,
            "sensitivity_crossings":crossings,"forecast":tables}
    (out/"results.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    for name,data in (("posterior-issues.jsonl",issues),("paired-scores.jsonl",rows)):
        with (out/name).open("w") as stream:
            for row in data:
                stream.write(json.dumps(row,allow_nan=False)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("out",type=Path)
    args=p.parse_args()
    main(args.root,args.out)
