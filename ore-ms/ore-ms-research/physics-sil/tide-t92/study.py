"""Bounded T92 current-observation calibration and nominal T08 gate."""
import argparse
from functools import lru_cache
import json
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"tide-t91"))
from projection_adapter import DOMAIN, camera_and_hits, format_codes, raster, t87
from run import ROOT, M10, T90, cli, context, digest, fallback, read, rows, table, write

from calibration import LIMIT, make_map, pass_split, score_bin, summary

DEPLOYMENT = M10/"experiment/evidence/deployment.json"
LABELS = ("present","absent","hidden")


@lru_cache(maxsize=1)
def hidden_response():
    camera,_,first,_,_ = camera_and_hits(False)
    covered = first != "absent"
    foreground = t87.Rectangle("foreground",(0,0,4),(.30,.24),"foreground")
    _,surfaces = t87.geometry()
    background, = [x for x in surfaces if x[0].id=="background"]
    target = t87.Rectangle("target",(0,0,10),(.60,.60),"target",True)
    visible,projected = np.zeros(covered.shape,bool),np.zeros(covered.shape,bool)
    path = np.zeros(covered.shape)
    ids = np.full(covered.shape,"absent",dtype="U10")
    for r,c in zip(*np.nonzero(covered),strict=True):
        target_range,surface,distance = t87.hits(
            camera,camera.ray(c,r),(background,(foreground,foreground.center),(target,target.center)))
        projected[r,c],visible[r,c] = target_range is not None,surface.target
        path[r,c],ids[r,c] = distance,surface.id
    # Independent projection: PF1 plane spacing is 0.2 m at 4 m and 0.5 m at 10 m.
    r,c = np.indices(covered.shape)
    truth = (abs(r-12)<=1)&(abs(c-16)<=1)
    assert np.array_equal(projected,truth) and not visible.any()
    assert np.array_equal(ids=="foreground",truth) and math_isclose(path[12,16],4)
    bands = t87.bands()
    radiance = np.zeros((*path.shape,4,4))
    for name in ("foreground","background"):
        selection = ids==name
        surface = t87.FIX["surfaces"][name]
        for i,b in enumerate(bands):
            radiance[selection,i] = t87.surface_observation(
                b,i,surface,path[selection],.5,.024)
    band = bands[3]
    window = [band.weight @ t87.planck(band.wavelength,kelvin)
              for kelvin in t87.LWIR["radiance_window_K"]]
    return covered,radiance,band,window


def math_isclose(a,b):
    return abs(a-b)<=1e-12


def sample(label,seed):
    if label != "hidden":
        codes,masks,_,first,_ = raster(seed,label=="present",domain=DOMAIN)
        r,c = np.indices(first.shape)
        truth = ((abs(r-12)<=1)&(abs(c-16)<=1)) if label=="present" else np.zeros(first.shape,bool)
        assert np.array_equal(first=="target",truth)
        return codes,masks,truth
    support,data,band,window = hidden_response()
    rng = np.random.default_rng(seed)
    electrons = t87.noisy_rgb(t87.rgb_electrons(data[support,:3,3]),rng)
    thermal = data[support,3,1:3].sum(axis=-1)
    thermal += rng.normal(0,t87.lwir_sigma(band),len(thermal))
    raw = np.zeros((*support.shape,4),dtype=np.uint16)
    raw[support,:3] = t87.quantize(electrons,0,t87.P["rgb"]["saturation_e"],12)
    raw[support,3] = t87.quantize(thermal,*window,14)
    codes,masks = format_codes(raw,support)
    return codes,masks,np.zeros(support.shape,bool)


def stage(out,split,roster):
    out.mkdir()
    source,isolated = out/"raster",out/"stage"
    source.mkdir()
    isolated.mkdir()
    frames,codes,masks,truth = [],[],[],[]
    labels = {}
    for index,(label,seed) in enumerate(roster):
        code,mask,visible = sample(label,seed)
        labels[str(index)] = label
        codes.append(code)
        masks.append(mask)
        truth.append(visible)
        frames.append({"id":index,"split":split,"rgb_ms":1995,"lwir_ms":1995,
                       "registration_valid":1,"range_m":"","material_qualified":0})
    np.save(source/"codes.npy",codes,allow_pickle=False)
    np.save(source/"masks.npy",masks,allow_pickle=False)
    np.save(out/"truth.npy",truth,allow_pickle=False)
    write(out/"labels.json",labels)
    table(source/"frames.csv",frames)
    cli(M10/"preflight/baseline.py",source,out/"frontends.csv")
    frontends = rows(out/"frontends.csv")
    table(isolated/"candidates.csv",[p for p in frontends if p["arm"] in ("B01","B02")])
    for name in ("frames.csv","masks.npy"):
        (isolated/name).write_bytes((source/name).read_bytes())
    model = read(DEPLOYMENT)["model"]
    write(out/"model.json",model)
    cli(M10/"experiment/isolate.py",isolated,out/"model.json",out/"proposals.csv",
        "--deny-read",out/"labels.json")
    proposals = [r for r in rows(out/"proposals.csv") if r["arm"]=="A01"]
    return labels,frontends,proposals,codes


def select_deployment(path,mapping,*,enabled=False):
    if not enabled:
        return DEPLOYMENT
    if len(mapping)!=10 or any(p is not None and not 0<=p<=1 for p in mapping):
        raise ValueError("invalid calibration mapping")
    state = read(DEPLOYMENT)
    state["qualification"]["A01"]["mapping"] = mapping
    write(path,state)
    return path


def execute_a01(out,deployment,filename):
    cli(M10/"experiment/isolate.py",out/"stage",deployment,out/filename,
        "--issue","--deny-read",out/"labels.json")
    return [r for r in rows(out/filename) if r["arm"]=="A01"]


def score_split(out,parts,config,mapping):
    labels,frontends,proposals,_ = parts
    comparator = execute_a01(out,DEPLOYMENT,"frozen.csv")
    actual = execute_a01(out,config,"candidate.csv")
    cutoff = read(DEPLOYMENT)["qualification"]["A01"]["cutoff"]
    expected = {r["id"] for r in proposals if r["x"] and
                mapping[score_bin(r)] is not None and float(r["score"])>=cutoff}
    issued = {r["id"] for r in actual if r["status"]=="issue"}
    assert issued == expected
    result = {arm:summary(f,labels,{r["id"] for r in f if r["x"]})
              for arm in ("B01","B02") if (f:=[r for r in frontends if r["arm"]==arm])}
    result["A01"] = summary(proposals,labels,issued,mapping)
    result["A01_unfiltered"] = summary(proposals,labels,{r["id"] for r in proposals if r["x"]})
    result["A01_frozen"] = summary(proposals,labels,{r["id"] for r in comparator if r["status"]=="issue"})
    result["sha256"] = {name:digest(out/name) for name in
                        ("labels.json","proposals.csv","frontends.csv","candidate.csv","frozen.csv")}
    return result


def roster(base):
    return [(label,base+1000*i+j) for i,label in enumerate(LABELS) for j in range(96)]


def primary(out,deployment):
    out.mkdir()
    issue = read(T90/"issue.json") | {"id":"t92-primary"}
    write(out/"issue.json",issue)
    start = time.monotonic_ns()
    cli(T90/"conditioning.py","--provider",issue["domain"],out/"issue.json",out/"posterior.json")
    forecast_complete = time.monotonic_ns()
    assert digest(out/"posterior.json")==digest(T90/"posterior.json")
    work = out/"current"
    labels,frontends,proposals,codes = stage(work,"holdout",[("present",9101)])
    result = execute_a01(work,deployment,"a01.csv")
    scored = time.monotonic_ns()
    row, = result
    center = row["status"]=="issue" and row["x"] and abs(float(row["x"])-16)<=1e-12 and abs(float(row["y"])-12)<=1e-12
    both = [r for r in frontends if r["arm"] in ("B01","B02") and r["x"] and
            abs(float(r["x"])-16)<=1e-12 and abs(float(r["y"])-12)<=1e-12]
    legacy = read(HERE.parent/"tide-t91/receipt.json")["current_perception"]["frontends"][:3]
    assert frontends==legacy and proposals==read(HERE.parent/"tide-t91/receipt.json")["current_perception"]["a01_prequalification"][:1]
    table(out/"primary-a01.csv",result)
    current = {"a01":result,"common_ray_binding":bool(center and len(both)==2),
               "baseline_sha256":digest(out/"primary-a01.csv")}
    receipt = context(out,issue,current,codes[0])
    assert receipt["admission"]["status"]=="UNAVAILABLE"
    controls = fallback(out)
    write(out/"software-events.json",{"started":start,"posterior_available":forecast_complete,
                                      "decision_available":scored})
    return {"status":"executed","conditioned_ess":read(out/"posterior.json")["conditioning_ess"],
            "forecast_valid_for_t90":True,"forecast_eligible_for_nominal_t08":False,
            "provider_boundary":"T90 is outside the nominal joint M08 producer and spectral mapping",
            "forecast_arrival_ns":None,"a01":row,"proposal":proposals[0],"t08":receipt,"t54":controls}


def main(output):
    output.mkdir()
    calibration_roster,holdout_roster = roster(920000),roster(930000)
    seeds = [seed for _,seed in calibration_roster+holdout_roster]
    assert len(set(seeds))==len(seeds)==576 and 9101 not in seeds
    cal_out = output/"calibration"
    cal = stage(cal_out,"calibration",calibration_roster)
    provisional = summary(cal[2],cal[0],set())
    mapping = make_map(provisional["per_bin"])
    deployment = select_deployment(output/"deployment.json",mapping,enabled=True)
    calibration = score_split(cal_out,cal,deployment,mapping)
    holdout_out = output/"holdout"
    holdout = score_split(holdout_out,stage(holdout_out,"holdout",holdout_roster),deployment,mapping)
    active = [i for i,p in enumerate(mapping) if p is not None]
    # Active mapped bins must independently meet support and correctness on holdout.
    qualifies = bool(active and pass_split(calibration["A01"]) and pass_split(holdout["A01"])
                      and all(holdout["A01"]["per_bin"][i]["minimum_met"] for i in active)
                      and holdout["A01"]["ece"] is not None and holdout["A01"]["ece"]<=LIMIT)
    admission = primary(output/"primary",deployment) if qualifies else {"status":"not_run_calibration_unqualified"}
    receipt = {"schema":"ore-ms.t92.calibration.v1",
               "protocol_sha256":digest(HERE/"PROTOCOL.md"),"calibration_domain":"fixed T87 fog templates; noise only",
               "qualified":qualifies,"frozen_deployment_sha256":digest(DEPLOYMENT),
               "candidate_deployment_sha256":digest(deployment),
               "cutoff":read(DEPLOYMENT)["qualification"]["A01"]["cutoff"],"mapping":mapping,
               "calibration":calibration,"holdout":holdout}
    (output/"calibration.json").write_text(json.dumps(receipt,indent=2,allow_nan=False)+"\n")
    (output/"admission.json").write_text(json.dumps(admission,indent=2,allow_nan=False)+"\n")
    write(output/"evaluation.json",{"status":"not_run","reason":"T08 forecast unavailable" if qualifies
          else "calibration unqualified","evaluated_regimes":0,"disposition":"C" if qualifies else "D"})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--calibrate-t87",action="store_true",required=True)
    parser.add_argument("output",type=Path)
    main(parser.parse_args().output)
