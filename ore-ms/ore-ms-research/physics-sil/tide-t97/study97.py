"""Stage-gated moving-camera qualification and forecast evaluation."""
import argparse
import hashlib
import json
from pathlib import Path
import random
import subprocess
import sys

import cv2
import numpy as np
from scipy.ndimage import map_coordinates

from audit import HERE,T96,f,g,reference
from coating import information,raster,render
from study96 import crps,rank_corr

B = range(12000000,12000008)
C = range(13000000,13000032)
MODES = ("RGB","LWIR")


def checks():
    for folder,manifest in ((HERE,"PROTOCOL.sha256"),(HERE,"SOURCE_SHA256SUMS.txt"),
                            (T96,"PROTOCOL.sha256"),(T96,"SOURCE_SHA256SUMS.txt")):
        subprocess.run(["sha256sum","--quiet","-c",manifest],cwd=folder,check=True)
    offsets=(0,100000,200000,300000)
    seeds={seed+d for seed in (*B,*C) for d in offsets}
    previous={seed+d for base,n in ((9410000,162),(9420000,90),(9430000,162),
              (9510000,192),(10000000,192),(11000000,32)) for seed in range(base,base+n) for d in offsets}
    if len(seeds)!=4*(len(B)+len(C)) or seeds & previous:
        raise ValueError("RNG overlap")
    tau={}
    for sign in (-1,0,1):
        for occ in (False,True):
            path=raster(sign,occ)[0]
            np.testing.assert_allclose(path,f.raster(sign,occ)[0],atol=1e-10)
            for band in f.t87.bands():
                f.t87.attenuation(band,path.max(),1.,f.SCALE)
            tau[f"{sign}/{occ}"]=float(path.max()*f.SCALE*max(
                band.extinction_ratio.max() for band in f.t87.bands()))
    return tau


def evaluate(x,y,sign,occluded):
    result=g.evaluate(x,y,sign,occluded)
    p,q=(np.asarray(result[key]).reshape(-1,2) for key in ("points0_uv","points1_uv"))
    end,visible=reference(p,sign,occluded)
    error=np.linalg.norm(q-end,axis=1)
    frozen=result["reference_endpoint_px"]
    np.testing.assert_array_equal(visible,[v is not None for v in frozen])
    np.testing.assert_allclose(error[visible],np.asarray(frozen)[visible].astype(float),atol=3e-5,rtol=0)
    assert result["consistent"]==int((error[visible]<=2).sum())
    proxy=information(y)
    local=np.column_stack([map_coordinates(proxy[...,i],q.T[::-1],order=1,mode="nearest")
                           for i in range(2)])
    result["local_information"]=local.tolist()
    result["global_information"]=proxy[7:-7,7:-7].mean(axis=(0,1)).tolist()
    result["correct_fraction"]=result["consistent"]/len(p) if len(p) else 0.
    result["endpoint_p50_p90_p95_px"]=np.quantile(error[visible],[.5,.9,.95]).tolist() if visible.any() else None
    return result


def run_scene(seed,occ,b0,b1,first=None):
    sign=1 if seed%2==0 else -1
    before=first if first is not None else render(0,occ,b0,seed+100000)
    after=render(sign,occ,b1,seed+200000)
    return {mode:evaluate(x,y,sign,occ) for mode,x,y in zip(MODES,before,after,strict=True)}


def passes(result):
    pose=result["pose"]
    if pose is None:
        return False
    sv=pose["epipolar_jacobian_singular_values"]
    rot=np.asarray(pose["rotation_10"])
    t=np.asarray(pose["unit_translation_10"])
    return bool(result["correct_fraction"]>=.75 and result["consistent"]>=60 and
                pose["rotation_deg"]<=3 and pose["translation_direction_deg"]<=35 and
                np.isfinite(rot).all() and np.allclose(rot@rot.T,np.eye(3),atol=1e-8) and
                np.isclose(np.linalg.det(rot),1,atol=1e-8) and np.isclose(np.linalg.norm(t),1,atol=1e-8) and
                sum(pose["cheirality_mask"])>=8 and len(sv)==5 and np.isfinite(sv).all() and
                sv[-1]>np.finfo(float).eps*sum(pose["cheirality_mask"])*sv[0])


def atmosphere(seed):
    rng=random.Random(seed)
    optics=f.optics
    state=optics.stationary(rng,optics.CONFIG["sigma"],optics.MODEL.size)
    issue=optics.burden(state,0.)
    codes=f.photometer(issue,seed+300000)
    post=optics.condition(f.TEMPLATE | {"id":f"t97-{seed}","codes":codes})
    samples=np.array([post["prior_burden_samples"][1],post["burden_samples"][0],
                      post["burden_samples"][1]])
    tx=f.transmission(samples)
    means=tx.mean(axis=1)
    baseline=f.transmission(np.asarray(post["prior_burden_samples"][0])).mean(axis=0)
    image=render(0,False,issue,seed+100000)
    current=np.array([information(im)[7:-7,7:-7].mean(axis=(0,1)) for im in image])
    forecasts=current[None,:,:]*(means/np.stack([baseline,means[1],means[1]]))[:,:,None]**2
    step=optics.transition(2.,optics.CONFIG["tau_s"],optics.CONFIG["sigma"])
    future=optics.burden(optics.advance(state,optics.ZERO,step,rng),2.)
    truth=f.transmission(future)
    return {"id":seed,"forecast":forecasts.tolist(),"post":post["status"],"issue_codes":codes,
            "issue_burden":issue,"future_burden":future,"burden_samples":samples.tolist(),
            "burden_crps":crps(samples,future).tolist(),
            "transmission_crps":[crps(tx[:,:,m],truth[m]).tolist() for m in range(2)],
            "conditions":{"clear":run_scene(seed,False,0.,0.),
                          "fog":run_scene(seed,False,issue,future,image),
                          "fog_occlusion":run_scene(seed,True,issue,future)}}


def write(path,data):
    path.write_text(json.dumps(data,indent=2,allow_nan=False)+"\n")


def main(out):
    cv2.setNumThreads(1)
    if cv2.__version__!="4.13.0":
        raise ValueError("Unexpected OpenCV release")
    tau=checks()
    out.mkdir()
    b=[{"id":seed,"modes":run_scene(seed,False,0.,0.)} for seed in B]
    gate={}
    for mode in MODES:
        counts=[sum(passes(row["modes"][mode]) for row in b[i::2]) for i in range(2)]
        gate[mode]={"passed_by_sign":counts,"qualified":sum(counts)>=7 and min(counts)>=3}
    write(out/"gate-b.json",b)
    report={"qualification":gate,"max_tau_by_geometry":tau,
            "protocol_sha256":hashlib.sha256((HERE/"PROTOCOL.md").read_bytes()).hexdigest(),
            "disposition":"D","atmospheric_histories":0}
    if all(mode["qualified"] for mode in gate.values()):
        from scoring import summarize
        rows=[atmosphere(seed) for seed in C]
        with (out/"paired-results.jsonl").open("w") as stream:
            for row in rows:
                stream.write(json.dumps(row,allow_nan=False)+"\n")
        report.update(summarize(rows),atmospheric_histories=len(rows))
    write(out/"results.json",report)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    main(parser.parse_args().output)
