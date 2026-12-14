"""One offline comparison of the preserved T69, T71 and T76 native ledgers."""
import argparse
from hashlib import file_digest
import json
from pathlib import Path
import tarfile

import numpy as np

HERE = Path(__file__).resolve().parent
DIGESTS = {
    "T69": "4bb673ff77b5158d62b94cc2daf51060968e994bc12f89002aa2b874fdedb487",
    "T71": "b639a4b6981c9f0ab6e8c0ac95559ced64d48bb3c1dbb19f76b77cacc8e5c106",
    "T76": "035b89e68e8f2aae93b144384ff30477066930abf7bf4bb484083c8b63771320",
}
FIELDS = ("K", "half_variance", "injection", "dissipation", "production", "diffusion")
ANALOG = ("kinetic", *FIELDS[1:])
REFERENCE = 2.201621443856313
N_DRAW = 60000


def sha(path):
    with path.open("rb") as stream:
        return file_digest(stream,"sha256").hexdigest()


def load(case, path):
    if sha(path) != DIGESTS[case]:
        raise ValueError(f"{case} native ledger hash mismatch")
    if case == "T76":
        outcome=json.loads((HERE.parent/"tide-t76/outcome.json").read_text())
        stop=outcome["stop_diagnostics"]
        with tarfile.open(path) as archive:
            members=archive.getmembers()
            if {m.name for m in members}!={f"step{n:04}.json" for n in range(1,stop["committed_through"]+1)}:
                raise ValueError("T76 tar member roster")
            records=[json.load(archive.extractfile(f"step{n:04}.json"))
                     for n in range(1,len(members)+1)]
        rows=[r["diagnostic"] for r in records]+[stop["last_observed"]]
        values=[[r[k] for k in ANALOG] for r in rows]
        ref=REFERENCE
    else:
        records=[json.loads(line) for line in path.read_text().splitlines()]
        rows=[r for r in records if r["kind"]=="step"]
        values=[[r["K"],.5*r["scalar_variance"],r["eps_inj"],r["eps"],
                 r["scalar_production"],r["scalar_diffusion"]] for r in rows]
        ref=next(r["T_L"] for r in records if r["kind"]=="reference")
    t=np.array([r["t"] for r in rows])
    values=np.array(values)
    numbers=np.array([r.get("step",r.get("number")) for r in rows])
    if not (np.array_equal(numbers,np.arange(1,len(t)+1)) and np.all(np.diff(t)>0)
            and np.isfinite(values).all()):
        raise ValueError(f"{case} invalid native series")
    return t,values,ref


def endpoints(t, values, lo, hi):
    if not t[0]<=lo<hi<=t[-1]+1e-10:
        raise ValueError("window outside native coverage")
    inside=(t>lo)&(t<hi)
    values=np.concatenate(([np.array([np.interp(lo,t,col) for col in values.T])],
                           values[inside],
                           [np.array([np.interp(hi,t,col) for col in values.T])]))
    return np.r_[lo,t[inside],hi],values


def budget(t, values, lo, hi):
    sample,v=endpoints(t,values,lo,hi)
    integ=np.trapezoid(v,sample,axis=0)
    result={}
    for label,state,source,sink in (("K",0,2,3),("half_variance",1,4,5)):
        change=v[-1,state]-v[0,state]
        net=integ[source]-integ[sink]
        result[label]=dict(mean=integ[state]/(hi-lo),change=change,source=integ[source],
            sink=integ[sink],net=net,closure_residual=change-net,
            relative_closure=abs(change-net)/(abs(integ[source])+abs(integ[sink])))
    return result


def step_means(t, values, lo, hi):
    # Match T76's right-end native-duration screen.
    w=np.maximum(0,np.minimum(t,hi)-np.maximum(np.r_[0.,t[:-1]],lo))
    if abs(w.sum()-(hi-lo))>1e-8:
        raise ValueError("native coverage gap")
    return (w@values)/(hi-lo)


def dependence(t, values, lo, hi, ref):
    grid=np.linspace(lo,hi,round((hi-lo)/.02)+1)
    data=np.stack([np.interp(grid,t,col) for col in values.T])
    delta=grid[1]-grid[0]
    def tau(y, cutoff=None):
        x=y-y.mean()
        ac=np.correlate(x,x,mode="full")[len(x)-1:]
        ac=ac/ac[0]
        zero=np.flatnonzero(ac[1:]<=0)
        stop=(int(zero[0])+1) if len(zero) else len(x)
        if cutoff is not None:
            stop=min(stop,1+round(cutoff/delta))
        return float(delta*(.5+ac[1:stop].sum()))
    result={}
    for k,y in zip(FIELDS[:2],data):
        slope,intercept=np.polyfit(grid,y,1)
        result[k]=dict(cv=float(y.std()/y.mean()),
            fitted_change_fraction=float(slope*(hi-lo)/y.mean()),
            tau_solver=tau(y),tau_detrended_solver=tau(y-slope*grid-intercept),
            tau_turnovers=tau(y)/ref,ess=(hi-lo)/(2*tau(y)),
            ess_cutoff_turnovers={str(c):(hi-lo)/(2*tau(y,c*ref)) for c in (2,4,6)})
    return result


def false_failure(duration,cv,tau):
    """T72's exponential ACF block-mean covariance and three stationary laws."""
    b=duration/4
    u=-np.expm1(-b/tau)
    gap=np.abs(np.arange(4)[:,None]-np.arange(4))
    covariance=(tau/b)**2*u*u*np.exp(-np.maximum(gap-1,0)*b/tau)
    np.fill_diagonal(covariance,2*tau/b**2*(b-tau*u))
    rng=np.random.default_rng(7201)
    z=rng.standard_normal((N_DRAW,4))@np.linalg.cholesky(covariance).T*cv
    lv=np.log1p(cv*cv*covariance[0,0])
    draws={"Gaussian":1+z,"lognormal":np.exp(z*np.sqrt(lv/(cv*cv*covariance[0,0]))-lv/2),
           "elliptical_t5":1+z*np.sqrt(3/rng.chisquare(5,size=(N_DRAW,1)))}
    out={}
    for name,x in draws.items():
        m=x.mean(1)
        failure=float(np.mean(~((m>0)&(np.abs(x-m[:,None]).max(1)<=.10*m))))
        out[name]=dict(probability=failure,mc_se=float(np.sqrt(failure*(1-failure)/N_DRAW)))
    return out


def assess(case,t,v,ref):
    lo=30 if case=="T69" else 40
    hi=lo+20
    dep=dependence(t,v,lo,hi,ref)
    screen=np.array([step_means(t,v,a,a+5) for a in range(lo,hi,5)])
    design={}
    for k in FIELDS[:2]:
        d=dep[k]
        design[k]={str(mult):false_failure(20,d["cv"],d["tau_solver"]*mult) for mult in (.5,1.,2.)}
        design[k]["raw_cv_detrended_tau"]=false_failure(20,d["cv"],d["tau_detrended_solver"])
    rows={}
    for label,left,right in (("native_screen",lo,hi),("common_30_50",30,50),
                             ("common_40_50",40,50),("same_age_16_22_turnovers",16*ref,22*ref),
                             ("available",t[0],t[-1])):
        rows[label]=dict(window=[left,right],balance=budget(t,v,left,right),
                         dependence=dependence(t,v,left,right,ref))
    return dict(steps=len(t),terminal=float(t[-1]),reference=ref,reference_proxy=case=="T76",
                nominal_spinup_end={"T69":30,"T71":40,"T76":60}[case],
                nominal_spinup_turnovers={"T69":30,"T71":40,"T76":60}[case]/ref,
                windows=rows,screen_columns=FIELDS,screen_means=screen.tolist(),
                screen_deviation_percent=(100*(screen[:,:2]/screen[:,:2].mean(0)-1)).tolist(),
                five_unit_budgets={f"{i}:{i+5}":budget(t,v,i,i+5) for i in range(5,int(t[-1])-4,5)},
                cumulative_from_first_native={str(i):budget(t,v,t[0],i)
                    for i in range(5,int(t[-1])+1,5)},
                conditional_false_failure=design)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for case in DIGESTS:
        p.add_argument(case.lower(),type=Path)
    p.add_argument("out",type=Path)
    args=p.parse_args()
    results={case:assess(case,*load(case,getattr(args,case.lower()))) for case in DIGESTS}
    args.out.write_text(json.dumps(results,indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    main()
