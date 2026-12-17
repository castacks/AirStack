"""Separate synthetic modality correctness models and proper score comparisons."""
import math

import numpy as np
from scipy.optimize import minimize
from scipy.special import expit
from scipy.stats import rankdata

POLICIES=("R0","R1","R2")
MODES=("RGB","LWIR")


def features(margin,current,partial):
    m=np.asarray(margin,dtype=float)
    return np.stack((np.ones_like(m),m,np.full_like(m,current),
                     np.full_like(m,partial),m*partial),axis=-1)


def fit(x,y):
    def objective(beta):
        z=x@beta
        value=np.logaddexp(0,z).sum()-y@z+.5*(beta[1:]@beta[1:])
        gradient=x.T@(expit(z)-y)+np.r_[0,beta[1:]]
        return value,gradient
    def hessian(beta):
        p = expit(x @ beta)
        return (x.T * (p * (1-p))) @ x + np.diag([0,1,1,1,1])

    trained = minimize(objective, np.zeros(x.shape[1]), jac=True, hess=hessian,
                       method="trust-exact", options={"maxiter":250,"gtol":1e-7})
    residual = np.linalg.norm(objective(trained.x)[1], ord=np.inf)
    if not np.isfinite(trained.x).all() or residual > 1e-6:
        raise ValueError(f"reliability fit did not reach stationarity: {residual:g}")
    return trained.x


def ece(prob,y):
    bins=np.minimum((prob*5).astype(int),4)
    rows=[]
    for i in range(5):
        selected=bins==i
        n=int(selected.sum())
        rows.append({"n":n,"predicted":float(prob[selected].mean()) if n else None,
                     "correct":int(y[selected].sum()),"observed":float(y[selected].mean()) if n else None})
    return sum(r["n"]*abs(r["predicted"]-r["observed"]) for r in rows if r["n"])/len(y),rows


def score(prob,y):
    p=np.clip(prob,1e-6,1-1e-6)
    brier=(prob-y)**2
    log=-(y*np.log(p)+(1-y)*np.log1p(-p))
    error,bins=ece(prob,y)
    hits=int(y.sum())
    auc=(rankdata(prob)[y==1].sum()-hits*(hits+1)/2)/(hits*(len(y)-hits)) if 0<hits<len(y) else None
    return {"n":len(y),"events":hits,"brier":float(brier.mean()),"log":float(log.mean()),
            "ece":float(error),"auc":float(auc) if auc is not None else None,"calibration":bins}, brier,log


def pairwise(scores):
    size=len(scores["R2"][1])
    rng=np.random.default_rng(94094)
    draws=rng.integers(size,size=(2000,size))
    report={}
    for ref in ("R0","R1"):
        delta=np.column_stack((scores["R2"][1]-scores[ref][1],scores["R2"][2]-scores[ref][2]))
        boot=delta[draws].mean(axis=1)
        report[ref]={"mean_delta_brier_log":delta.mean(axis=0).tolist(),
                     "paired_interval_95_brier_log":np.quantile(boot,[.025,.975],axis=0).tolist(),
                     "paired_interval_98_75_brier_log":np.quantile(boot,[.00625,.99375],axis=0).tolist()}
    return report


def mapping_uncertainty(x,y,holdout):
    rng=np.random.default_rng(94095)
    betas=[]
    for _ in range(100):
        take=rng.integers(len(y),size=len(y))
        if np.unique(y[take]).size==2:
            betas.append(fit(x[take],y[take]))
    betas=np.array(betas)
    estimates=expit(np.einsum("hqd,bd->bhq",holdout,betas)).mean(axis=-1)
    lo,hi=np.quantile(estimates,[.025,.975],axis=0)
    return {"refits":len(betas),"coefficient_intervals":np.quantile(betas,[.025,.975],axis=0).tolist(),
            "median_holdout_probability_interval_width":float(np.median(hi-lo)),
            "mean_holdout_probability_interval":np.quantile(estimates.mean(axis=1),[.025,.975]).tolist()}


def joint(rows):
    pairs=np.array([[r["future"][0]["correct"],r["future"][1]["correct"]] for r in rows],dtype=int)
    counts=np.zeros((2,2),dtype=int)
    np.add.at(counts,(pairs[:,0],pairs[:,1]),1)
    denom=math.sqrt(float(np.prod(counts.sum(axis=0))*np.prod(counts.sum(axis=1))))
    return {"counts_rgb_rows_lwir_columns":counts.tolist(),
            "phi":float((counts[0,0]*counts[1,1]-counts[0,1]*counts[1,0])/denom) if denom else None,
            "both_error_covariance":float(np.mean((1-pairs[:,0])*(1-pairs[:,1]))-
                                          np.prod((1-pairs).mean(axis=0)))}
