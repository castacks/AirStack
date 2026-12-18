"""Issue-only T90 encoded photometry and paired M08 posterior propagation."""
from dataclasses import dataclass
from functools import lru_cache
import hashlib
import random

import numpy as np
from scipy.special import expit, gammaln, logsumexp, xlogy

from pathlib import Path
import sys

HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE.parent/"tide-t100"),str(HERE.parent/"tide-t90")]
from model import prior
import conditioning as t90
import likelihood as native
from dynamics import basis, evolve
from predict import bank, weights

CONFIG=prior.CONFIG
SCALE=.0113
N=64
NOISE={"nominal":1., "higher":2.}
LEVELS=(np.arange(N)+.5)/N


def path_burden(states,seconds):
    return expit(np.asarray(states)@np.asarray(basis(seconds,10.)).T).mean(axis=-1)


@lru_cache(maxsize=1)
def particles():
    """Recover the issue coefficients without changing the frozen bank stream."""
    reference,_=bank(CONFIG["tau_s"],CONFIG["sigma"])
    rng=random.Random(CONFIG["bank_seed"])
    result=[]
    for expected in reference:
        state=prior.stationary(rng,CONFIG["sigma"],prior.MODEL.size)
        if tuple(evolve(state,rng,CONFIG["tau_s"],CONFIG["sigma"]))!=tuple(expected):
            raise ValueError("Issue-particle reconstruction diverges from M08 bank")
        result.append(state)
    coefficients=np.asarray(result)
    support=np.asarray(reference)[:,0]
    np.testing.assert_allclose(path_burden(coefficients,0.),support,atol=3e-16,rtol=0)
    return coefficients,support


def simulate(issue_burden,stamp,seed,scale):
    """This bridge observes truth only to generate the encoded issue sample."""
    mean=native.signal(issue_burden*SCALE/native.SCALE)
    rng=np.random.default_rng(seed)
    shot=rng.poisson(mean[:3])
    normal=rng.standard_normal(4)
    t87=native.t87
    rgb=t87.quantize(shot+scale*native.READ_E*normal[:3],0,native.RGB_WELL,12)
    thermal=t87.quantize(mean[3]+scale*t87.lwir_sigma(t87.bands()[3])*normal[3],
                         *native.thermal_window(),14)
    adapted,_=native.format_codes(np.r_[rgb,thermal].reshape(1,4),np.ones(1,dtype=bool))
    return {"id":f"t101-{seed}", "domain":native.DOMAIN,"support":t90.SUPPORT,
            "end_ns":int(stamp),"available_ns":int(stamp),"cutoff_ns":int(stamp),
            "codes":adapted[0].tolist()}


@lru_cache(maxsize=1)
def grid_mean():
    return native.signal(np.asarray(t90.GRID)*SCALE/native.SCALE)


@lru_cache(maxsize=8192)
def channel_mass(channel,code,scale):
    """T90 bin masses, with optional extra Gaussian read and NETD noise."""
    mean=grid_mean()[...,channel]
    thermal=channel==3
    a,b=native.edges(code,thermal)
    if thermal:
        return native.normal_bin_log(a,b,mean,scale*native.t87.lwir_sigma(native.t87.bands()[3]))
    if scale==1.:
        return native.rgb_log_mass(a,b,mean)
    edge=b if np.isfinite(b) else a
    limit=max(0.,float(mean.max()),edge)
    counts=np.arange(int(np.ceil(limit+16*np.sqrt(limit)+64))+1)
    poisson=xlogy(counts,mean[:,None])-mean[:,None]-gammaln(counts+1)
    return logsumexp(poisson+native.normal_bin_log(a,b,counts,scale*native.READ_E),axis=-1)


def moments(mass,values):
    mean=mass@values
    return mean,np.sqrt(mass @ np.square(values-mean))


def concentration(mass):
    ess=float(1/(mass@mass))
    return {"particles":len(mass),"ess":ess,"normalized_ess":ess/len(mass),
            "max_weight":float(mass.max()),"weight_sum":float(mass.sum())}


@dataclass(frozen=True)
class Posterior:
    draws: np.ndarray
    issue_burden: np.ndarray
    diagnostics: dict


def infer(issue,scale):
    """Operational input is a validated T90 issue packet and declared noise arm."""
    status,reason=t90.issue_disposition(issue)
    if status=="abstain":
        raise ValueError(reason)
    states,b=particles()
    mass=np.full(len(b),1/len(b))
    candidate=None
    if status=="eligible":
        log=np.sum([channel_mass(i,code,scale) for i,code in enumerate(issue["codes"])
                    if code is not None and code not in (0,native.TOP)],axis=0)
        status="prior_fallback"
        if np.isfinite(log).all() and np.ptp(log)>0:
            normalized,ess=weights(log,b)
            if normalized:
                candidate=concentration(np.asarray(normalized))
                np.testing.assert_allclose(candidate["ess"],ess,rtol=1e-13)
            if normalized and ess>=CONFIG["ess_min"]:
                status,reason="conditioned",""
                mass=np.asarray(normalized)
            else:
                reason="latent_particles_insufficient"
        else:
            reason="noninformative_likelihood"
    np.testing.assert_allclose(mass.sum(),1.,atol=1e-12,rtol=0)
    assert np.isfinite(mass).all() and (mass>=0).all()
    order=np.argsort(b,kind="stable")
    cdf=np.cumsum(mass[order])
    selected=order[np.searchsorted(cdf,LEVELS*cdf[-1])]
    bounds=order[np.searchsorted(cdf,np.array([.05,.95])*cdf[-1])]
    mean,sd=moments(mass,b)
    _,coef_sd=moments(mass,states)
    diag={"status":status,"reason":reason,"candidate":candidate,"issued":concentration(mass),
          "burden_mean":float(mean),"burden_sd":float(sd),"burden_q05_q95":b[bounds].tolist(),
          "coefficient_sd":coef_sd.tolist(),"mass_sha256":hashlib.sha256(mass.tobytes()).hexdigest()}
    return Posterior(states[selected],b[selected],diag)


def propagate(posterior,elapsed,seed):
    """P0 diagnostic, P1 persistence, P2 stochastic. No truth parameter."""
    rho,sigma=prior.transition(elapsed,CONFIG["tau_s"],CONFIG["sigma"])
    innovation=np.random.default_rng(seed).standard_normal(posterior.draws.shape)
    frozen=path_burden(posterior.draws,elapsed)
    stochastic=path_burden(rho*posterior.draws+sigma*innovation,elapsed)
    return np.stack((posterior.issue_burden,frozen,stochastic))


def oracle(state,time,elapsed,seed):
    """P3 only. Uses matched innovations without exposing state to P0–P2."""
    rho,sigma=prior.transition(elapsed,CONFIG["tau_s"],CONFIG["sigma"])
    innovation=np.random.default_rng(seed).standard_normal((N,prior.MODEL.size))
    local=np.array(state)
    for mode in range(1,len(prior.MODEL.weights)):
        theta=2*np.pi*mode*CONFIG["velocity_m_s"]*time/prior.MODEL.period_m
        cosine,sine=np.cos(theta),np.sin(theta)
        a,b=state[2*mode-1:2*mode+1]
        local[2*mode-1:2*mode+1]=(a*cosine-b*sine,a*sine+b*cosine)
    b=path_burden(local,0.)
    evolved=path_burden(rho*local+sigma*innovation,elapsed)
    return np.full(N,b),evolved
