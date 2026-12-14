"""Read a completed, numerically qualified T76 history and score its locked windows."""
import argparse
import json
from pathlib import Path

import numpy as np

from scoring import Calibration, FRAME_DT, LOCK, Unsupported, assess, anchors, t74, zero_shot


def receipt(path):
    return json.loads(path.read_text())


def save(path, data):
    with path.open("x") as out:
        json.dump(data,out,indent=2,allow_nan=False)
        out.write("\n")


def roster(run):
    qualification = receipt(run/"qualification.json")
    result = qualification["result"]
    ref = qualification["reference"]
    if (not 1.5<=ref["turnover"]<=3 or ref["turnover"]!=ref["L_int"]/ref["u_rms"] or
        set(qualification["witnesses"])!={str(i) for i in range(0,1201,200)} or
        len(result["balances"])!=2 or not all(0<=r<=.10 for r in result["balances"]) or
        result["a2_percent"]<99.5 or result["a4_upticks"]!=0):
        raise ValueError("qualified native history required")
    opportunities = []
    diagnostics = []
    last = 0.
    frame_time = None
    for n in range(1,len(list(run.glob("step*.json")))+1):
        record = receipt(run/f"step{n:04}.json")
        row = record["diagnostic"]
        current = row["t"]
        if (row["step"]!=n or not last<current or abs(current-last-row["dt"])>1e-9
                or not 0<row["dt"]<=.005+1e-9 or not 0<=row["divergence"]<=1e-12):
            raise ValueError("invalid native step ledger")
        event = record["opportunity"]
        if event:
            j = len(opportunities)
            target = ref["t"]+(FRAME_DT*ref["turnover"])*j
            if (j>1200 or not event["accepted"] or event["target_index"]!=j or
                event["target"]!=target or not last<target-1e-9<=current or
                current-target>row["dt"]+1e-9 or event["file"]!=f"frame{j:04}.pt" or
                (frame_time is not None and not 0<current-frame_time<=FRAME_DT*ref["turnover"]+.005+1e-9) or
                min(row["keta"],row["keta_b"])<1.5):
                raise ValueError(f"invalid native opportunity {j}")
            opportunities.append((row,event))
            frame_time = current
        if n>=ref["step"]:
            diagnostics.append(min(row["keta"],row["keta_b"])>=1.5)
        if record["cursor"]!={"accepted":len(opportunities),"seen":len(opportunities),"rejected":0}:
            raise ValueError("inconsistent native output cursor")
        last = current
    if (len(opportunities)!=1201 or ref["t"]!=opportunities[0][0]["t"] or
            ref["step"]!=opportunities[0][0]["step"] or last!=frame_time or
            np.mean(diagnostics)<.95):
        raise ValueError("incomplete or underresolved native sample")
    return qualification,opportunities


def load_lines(run, opportunities, ids, z, y):
    import torch
    lines = np.empty((len(ids),len(z),256),dtype=np.float64)
    for i,j in enumerate(ids):
        row,ev = opportunities[j]
        path = run/ev["file"]
        if t74.digest(path)!=ev["sha256"]:
            raise ValueError(f"scalar payload hash mismatch {j}")
        frame = torch.load(path,map_location="cpu",mmap=True,weights_only=True)
        q = frame["theta"]
        if (frame["frame"]!=j or frame["t"]!=row["t"] or q.dtype!=torch.float32 or
                tuple(q.shape)!=(256,)*3 or not q.is_contiguous()):
            raise ValueError(f"scalar object violates format {j}")
        lines[i] = q[z,y,:].numpy()
    if not np.isfinite(lines).all():
        raise ValueError("nonfinite sampled scalar")
    return lines


def development(run, opportunities, times, z, y, x):
    cal = z<64
    ids = np.arange(400)
    return Calibration(ids,times[ids],load_lines(run,opportunities,ids,z[cal],y[cal]),x[cal])


def run_score(run, out):
    from importlib.metadata import version
    for library, expected in LOCK["versions"].items():
        if version(library)!=expected:
            raise ValueError(f"scoring dependency changed: {library}")
    qualification, opp = roster(run)
    if not qualification["result"]["stationarity"]:
        raise ValueError("stationarity gate failed. Scientific scoring is ineligible")
    z,y,x = anchors()
    ref = qualification["reference"]
    time = (np.array([row["t"] for row,_ in opp])-ref["t"])/ref["turnover"]
    out.mkdir(mode=0o700)
    tier1 = zero_shot()
    from dataclasses import asdict
    from scoring import development_uncertainty
    cal = development(run,opp,time,z,y,x)
    reason = None
    try:
        tier2 = cal.fit()
        dev = development_uncertainty(cal)
        dev_coeff = cal.coeff.copy()
        dev_coeff[:,:,0]-=tier2.dc
        power = t74.PARSEVAL*(abs(dev_coeff)**2)
        dev_fractions = [float(power[:,:,sl].sum()/power.sum()) for sl in t74.BANDS]
        del dev_coeff,power
    except Unsupported as exc:
        reason = str(exc)
        tier2 = dev = dev_fractions = None
    save(out/"frozen-models.json",dict(Tier1=asdict(tier1),Tier2=asdict(tier2) if tier2 else None,
                                       reference=ref,development_uncertainty=dev,
                                       development_failure=reason))
    del cal
    ids = np.arange(400,1201)
    lines = load_lines(run,opp,ids,z,y)
    kinetic,scalar = [np.array([opp[j][0][k] for j in ids]) for k in ("kinetic","half_variance")]
    args = (ids,time[ids],lines,z,x)
    first = assess(*args,tier1,kinetic,scalar,True)
    second = (assess(*args,tier2,kinetic,scalar,True,dev=dev) if tier2 else
              dict(decision=dict(disposition="INCONCLUSIVE",reasons=[reason])))
    conclusions = [v["decision"]["disposition"] for v in (first,second)]
    save(out/"results.json",dict(numerical=qualification["result"],
                                 Tier1=first,Tier2=second,development_band_fractions=dev_fractions,
                                 replicated_both=conclusions==["PASS","PASS"]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("out",type=Path)
    opts = parser.parse_args()
    run_score(opts.run,opts.out)
