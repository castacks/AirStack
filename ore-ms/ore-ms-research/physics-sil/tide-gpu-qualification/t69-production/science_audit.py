"""Apply the pre-existing T67 stationarity, balance and publisher A gates."""
import json
import math
from pathlib import Path
import sys

import numpy as np

out = Path(sys.argv[1])
start, end = map(float, sys.argv[2:]) if len(sys.argv) > 2 else (30., 50.)
rows = [json.loads(line) for line in (out/"native.jsonl").read_text().splitlines()]
rows = [r for r in rows if r["kind"] == "step"]
t = np.array([r["t"] for r in rows])
assert t[0] < start and abs(t[-1]-end) <= 1e-12
block_width = (end-start)/4

def val(field):
    return np.array([r[field] for r in rows])

def integral(values, lo, hi):
    take = (t > lo) & (t < hi)
    times = np.r_[lo, t[take], hi]
    vals = np.r_[np.interp(lo,t,values), values[take], np.interp(hi,t,values)]
    return float(np.trapezoid(vals,times))

verdict = {}
for name in ("K","scalar_variance"):
    vals = val(name)
    mean = integral(vals,start,end) / (end-start)
    blocks = [integral(vals,a,a+block_width)/block_width
              for a in (start+i*block_width for i in range(4))]
    deviations = [abs(b-mean)/abs(mean) for b in blocks]
    verdict[name] = {"window_mean":mean,"block_means":blocks,"relative_deviations":deviations,
                     "pass":max(deviations)<=.10}
for name, field, source, sink, factor in (
        ("energy_balance","K","eps_inj","eps",1),
        ("scalar_half_variance_balance","scalar_variance","scalar_production","scalar_diffusion",.5)):
    values = val(field)
    change = float(factor*(np.interp(end,t,values)-np.interp(start,t,values)))
    produced = integral(val(source),start,end)
    dissipated = integral(val(sink),start,end)
    denom = abs(produced)+abs(dissipated)
    relative = abs(change-produced+dissipated)/denom if denom else None
    verdict[name] = {"change":change,"integrated_source":produced,"integrated_sink":dissipated,
                     "relative_error":relative,"pass":relative is not None and relative<=.10}
metrics = json.loads((out/"metrics.json").read_text())
E = np.load(out/"E_mean.npy")
k = np.arange(1,len(E)+1,dtype=np.float64)
eta = metrics["eta"]
D = 2*metrics["nu"]*k*k*E
shell = k<=85
fit = (k*eta>=.5)&shell&(D>0)
a2 = None
if fit.sum()>=3:
    a,b = np.polyfit(k[fit]*eta,np.log(D[fit]),1)
    if a<0:
        resolved = np.trapezoid(D[shell],k[shell])
        tail = -np.exp(b + a*85*eta)/(a*eta)
        a2 = float(100*resolved/(resolved+tail))
upticks = int((np.diff(E[(k*eta>=.5)&shell])>0).sum())
resolution = 85*(metrics["nu"]**3/val("eps")[t>=start])**.25
fraction = float(np.mean(resolution>=1.5))
verdict.update(A2={"percent":a2,"pass":a2 is not None and a2>=99.5},
               A4={"upticks":upticks,"pass":upticks==0},
               resolution={"sampling_min":float(np.min(resolution)),
                           "fraction_at_least_1_5":fraction,
                           "mean_based_k_eta":metrics["k_max_eta"],
                           "pass":fraction>=.95 and metrics["k_max_eta"]>=1.5},
               publisher_drift={"K_drift_last5TL_pct":metrics["K_drift_last5TL_pct"],
                                "K_fluctuation_pct":metrics["K_fluctuation_pct"]})
print(json.dumps(verdict,indent=2,allow_nan=False))
