"""Bounded fixed-design paired T94 experiment."""
import argparse
import hashlib
import json
from pathlib import Path
import random

import numpy as np
from scipy.special import expit

from optics import (HERE, CONFIG, DT, LIMITS, MODEL, RGB, ROOT, ZERO, advance, burden, condition,
                    contrast, materials, observed_contrast, preflight, proposals, render,
                    stationary, transition)
from reliability import MODES, POLICIES, features, fit, joint, mapping_uncertainty, pairwise, score

TEMPLATE=json.loads((HERE.parent/"tide-t90/issue.json").read_bytes())


def roster(base,repeats):
    return [(base+i,r,l,g) for i,(r,l,g) in enumerate(
        [(r,l,g) for g in ("full","partial") for r in range(3) for l in range(3)
          for _ in range(repeats)] +
        [(r,l,g) for g in ("absent","hidden") for r in range(3) for l in range(3)])]


def generate(slot,forecast):
    seed,r,l,kind=slot
    rng=np.random.default_rng(seed+100000)
    rho,dt=float(rng.uniform(*RGB[r])),float(rng.uniform(*DT[l]))
    scene=materials(rho,dt)
    state=random.Random(seed)
    x=stationary(state,CONFIG["sigma"],MODEL.size)
    issue_b=burden(x,0.)
    issue_codes,issue_masks=render("full",scene,issue_b,seed+200000)
    issue_observed=observed_contrast(issue_codes,"full")
    issue_result=proposals(issue_codes,issue_masks,"full")
    issued=TEMPLATE | {"id":f"t94-{seed}","codes":issue_codes[12,16].tolist()}
    posterior=condition(issued) if forecast else None
    # Independent future innovation is generated after the issue-only estimate.
    future=advance(x,ZERO,transition(2.,CONFIG["tau_s"],CONFIG["sigma"]),state)
    value=burden(future,2.)
    target_codes,masks=render(kind,scene,value,seed+300000)
    expected,cnr=contrast(scene,value)
    actual=observed_contrast(target_codes,kind)
    record={"id":seed,"rgb_level":r,"lwir_level":l,"geometry":kind,
            "rgb_background_reflectance":rho,"lwir_target_minus_background_K":dt,
            "intrinsic_normalized_contrast":contrast(scene,0.)[0].tolist(),
            "target_ray_predicted_contrast":expected.tolist() if actual is not None else None,
            "observed_normalized_contrast":actual.tolist() if actual is not None else None,
            "contrast_to_noise":cnr.tolist() if actual is not None else None,
            "issue_burden_scorer":issue_b,"future_burden_scorer":value,"issue_codes":issued["codes"],
            "issue_observed_contrast":issue_observed.tolist(),"issue_proposals":issue_result,
            "future":proposals(target_codes,masks,kind),"model_features":features(
                expected/LIMITS-1,0,kind=="partial").tolist()}
    # The fit uses observed issue contrast, separate from the hypothetical future burden.
    for m in range(2):
        record["model_features"][m][2]=float(issue_observed[m]/LIMITS[m]-1)
    grids=None
    if posterior is not None:
        distributions=(posterior["prior_burden_samples"][1],
                       posterior["burden_samples"][0],posterior["burden_samples"][1])
        record["forecast"]={"status":posterior["status"],"ess":posterior["conditioning_ess"],
                            "reason":posterior["reason"],
                            "burden_mean":[float(np.mean(a)) for a in distributions],
                            "burden_sd":[float(np.std(a)) for a in distributions]}
        if kind in ("full","partial"):
            projected=contrast(scene,np.array(distributions))[0]/LIMITS-1
            grids=np.array([features(projected[...,i],issue_observed[i]/LIMITS[i]-1,kind=="partial")
                            for i in range(2)])
    return record,grids


def development(rows):
    visible=[r for r,_ in rows if r["geometry"] in ("full","partial")]
    results={}
    for i,mode in enumerate(MODES):
        labels=np.array([r["future"][i]["correct"] for r in visible],dtype=int)
        moderate=[r["future"][i]["correct"] for r in visible if r[("rgb_level","lwir_level")[i]]==1]
        counts=(int(labels.sum()),len(labels)-int(labels.sum()))
        mid=(sum(moderate),len(moderate)-sum(moderate))
        ok=min(counts)>=16 and min(mid)>=6
        results[mode]={"success_failure":counts,"moderate_success_failure":mid,"qualified":ok}
        if ok:
            x=np.array([r["model_features"][i] for r in visible])
            beta=fit(x,labels)
            results[mode]["coefficients"]=beta.tolist()
    return results


def predictive(rows,model,training,holdout):
    report={}
    visible=[(r,p) for r,p in rows if r["geometry"] in ("full","partial")]
    for i,mode in enumerate(MODES):
        if not model[mode]["qualified"]:
            report[mode]={"qualified":False,"reason":"insufficient_development_events"}
            continue
        beta=np.array(model[mode]["coefficients"])
        matrix=np.array([p[i] for r,p in visible])
        yy=np.array([r["future"][i]["correct"] for r,p in visible],dtype=int)
        pp=expit(matrix@beta).mean(axis=-1)
        for (r,p),pred in zip(visible,pp,strict=True):
            r.setdefault("predictions",{})[mode]=dict(zip(POLICIES,pred.tolist(),strict=True))
        scored={key:score(pp[:,j],yy) for j,key in enumerate(POLICIES)}
        valid=0<int(yy.sum())<len(yy) and max(v[0]["ece"] for v in scored.values())<=.20
        report[mode]={"qualified":valid,"scores":{k:v[0] for k,v in scored.items()}}
        if holdout:
            report[mode]["paired"]=pairwise(scored)
            t=[r for r,_ in training if r["geometry"] in ("full","partial")]
            x=np.array([r["model_features"][i] for r in t])
            y=np.array([r["future"][i]["correct"] for r in t],dtype=int)
            report[mode]["mapping_uncertainty"]=mapping_uncertainty(x,y,matrix[:,2])
    return report


def diagnostics(rows):
    records=[r for r,_ in rows]
    visible=[r for r in records if r["geometry"] in ("full","partial")]
    negative=[r for r in records if r["geometry"] in ("hidden","absent")]
    summary={"visible":len(visible),"negative":len(negative),"joint_visible":joint(visible),
             "joint_by_geometry":{g:joint([r for r in visible if r["geometry"]==g]) for g in ("full","partial")}}
    for i,mode in enumerate(MODES):
        level=("rgb_level","lwir_level")[i]
        groups=[]
        for level_number in range(3):
            selected=[r for r in visible if r[level]==level_number]
            one={"n":len(selected),"correct":sum(r["future"][i]["correct"] for r in selected)}
            for field in ("intrinsic_normalized_contrast","observed_normalized_contrast","contrast_to_noise"):
                values=[r[field][i] for r in selected]
                one[field]=[min(values),float(np.median(values)),max(values)]
            groups.append(one)
        summary[mode]={"levels":groups,"missed_visible":sum(r["future"][i]["missed"] for r in visible),
                       "false_proposals_on_negative_scenes":sum(r["future"][i]["false_proposal"] for r in negative),
                       "conditional_groups":[]}
        for g in ("full","partial"):
            for level_number in range(3):
                selected=[r for r in visible if r[level]==level_number and r["geometry"]==g]
                median=float(np.median([r["future_burden_scorer"] for r in selected]))
                sides=[[r for r in selected if (r["future_burden_scorer"]>=median)==upper]
                       for upper in (False,True)]
                summary[mode]["conditional_groups"].append({"geometry":g,"level":level_number,
                     "median_future_burden":median,
                     "lower_upper_n_correct":[[len(group),sum(r["future"][i]["correct"] for r in group)]
                                              for group in sides]})
    return summary


def write(path,value):
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+"\n")


def main(out):
    out.mkdir()
    checks=preflight()
    slots=[roster(9410000,8),roster(9420000,4),roster(9430000,8)]
    assert len({seed for s in slots for seed,_,_,_ in s})==414
    training=[generate(item,False) for item in slots[0]]
    model=development(training)
    calibration=[generate(item,True) for item in slots[1]]
    cal=predictive(calibration,model,training,False)
    qualified={m:model[m]["qualified"] and cal[m]["qualified"] for m in MODES}
    # Calibration gates inference without modifying the frozen development coefficients.
    holdout_model={m:model[m] | {"qualified":qualified[m]} for m in MODES}
    holdout=[generate(item,True) for item in slots[2]]
    scores=predictive(holdout,holdout_model,training,True)
    improved=[]
    for mode in MODES:
        if qualified[mode] and all(s["paired_interval_98_75_brier_log"][1][0]<0 and
            s["mean_delta_brier_log"][1]<0 for s in scores[mode]["paired"].values()):
            improved.append(mode)
    result={"schema":"ore-ms.t94.v1","protocol_sha256":hashlib.sha256((HERE/"PROTOCOL.md").read_bytes()).hexdigest(),
            "preflight_max_tau_at_burden_one":checks,
            "model":model,"calibration":cal,"qualified_modalities":qualified,"holdout":scores,
            "improvement_supported":improved,"disposition":"A" if improved else "B" if any(qualified.values()) else "C",
            "diagnostics":{name:diagnostics(data) for name,data in zip(
                           ("development","calibration","holdout"),(training,calibration,holdout),strict=True)}}
    for name,data in zip(("development","calibration","holdout"),(training,calibration,holdout),strict=True):
        write(out/f"{name}-records.json",[r for r,p in data])
    write(out/"results.json",result)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    main(parser.parse_args().output)
