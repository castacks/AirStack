"""Single offline diagnostic of the immutable T69 native ledger."""

import argparse
from itertools import groupby
import json
from pathlib import Path

import numpy as np


def distribution(x):
    return dict(zip(("min", "p05", "median", "p95", "max"),
                    map(float, np.quantile(x, [0, .05, .5, .95, 1])), strict=True))


def acf(x):
    x = x - np.mean(x)
    return np.correlate(x, x, mode="full")[len(x)-1:] / np.dot(x, x)


def integrated_acf(x, spacing, cutoff=None):
    rho = acf(x)
    if cutoff is None:
        crossing = np.flatnonzero(rho[1:] <= 0)
        cutoff = int(crossing[0]) if len(crossing) else len(x)//4
    return float(spacing * (.5 + sum(rho[1:cutoff+1])))


def time_weighted_mean(t, x, a, b):
    mask = (t > a) & (t < b)
    return float(np.trapezoid(np.r_[np.interp(a,t,x), x[mask], np.interp(b,t,x)],
                              np.r_[a,t[mask],b]) / (b-a))


def time_quantile(t, x, probabilities):
    # Right-endpoint durations. Left and right endpoint differ by at most one step.
    weights = np.diff(t, prepend=t[0])
    indices = np.argsort(x, kind="stable")
    return np.interp(probabilities, np.cumsum(weights[indices])/sum(weights), x[indices])


def windows(t, variables, intervals):
    return {f"{a:g}:{b:g}": {key:time_weighted_mean(t, x, a,b)
                            for key,x in variables.items()} for a,b in intervals}


def correlations(t, values, turnover, lo, hi):
    dt = turnover/20
    x = np.interp(np.arange(lo, hi, dt), t, values)
    point = integrated_acf(x,dt)
    time_grid = np.arange(len(x))*dt
    slope, offset = np.polyfit(time_grid,x,1)
    detrended = integrated_acf(x-(offset+slope*time_grid),dt)
    rng = np.random.default_rng(70)
    intervals = {}
    for span in (2,4):
        width = 20*span
        indices = (rng.integers(len(x),size=(600, (len(x)+width-1)//width, 1)) +
                   np.arange(width)) % len(x)
        replicates = x[indices.reshape(600,-1)[:,:len(x)]]
        taus = [integrated_acf(r,dt) for r in replicates]
        intervals[str(span)] = [float(v) for v in np.quantile(taus,[.05,.95])]
    return {"points":len(x), "turnover_spacing":dt/turnover, "positive_lobe":point,
            "detrended_positive_lobe":detrended,
            "trend_change_over_window_fraction_of_mean":float(slope*(hi-lo)/np.mean(x)),
            "fixed_cutoff_1_2_3_TL":[integrated_acf(x,dt,k*20) for k in (1,2,3)],
            "circular_block_bootstrap_90pct":intervals,
            "heuristic_effective_n":(hi-lo)/(2*point) if point>0 else None}


def block_variability(t, values, turnover, lo=30, hi=50):
    mean = time_weighted_mean(t,values,lo,hi)
    result = {}
    for width in (turnover,2*turnover,5.,10.):
        blocks = [time_weighted_mean(t,values,a,a+width)
                  for a in np.arange(lo,hi-width+1e-9,width)]
        result[f"{width/turnover:.3f}"] = {"count":len(blocks), "means":blocks,
                   "max_deviation":max(abs(x-mean)/abs(mean) for x in blocks)}
    return result


def reject_runs(mask):
    return [len(list(g)) for k,g in groupby(mask) if k]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run",type=Path)
    parser.add_argument("output",type=Path)
    args = parser.parse_args()
    rows = [json.loads(line) for line in (args.run/"native.jsonl").read_text().splitlines()]
    steps = [r for r in rows if r["kind"]=="step"]
    t = np.array([r["t"] for r in steps])
    assert t[-1]==50 and np.all(np.diff(t)>0)
    ref, = [r for r in rows if r["kind"]=="reference"]
    turnover, cadence = ref["T_L"],ref["cadence"]
    nu, kmax = .0022,85
    variables = {k:np.array([r[k] for r in steps]) for k in
                 ("K","eps","eps_inj","scalar_variance","scalar_production","scalar_diffusion")}
    variables["scalar_half_variance"] = variables.pop("scalar_variance")/2
    eps=variables["eps"]
    valid=eps>0
    assert valid.all()
    eta=kmax*(nu**3/eps)**.25
    reynolds=(2*variables["K"]/3)*np.sqrt(15/(nu*eps))
    variables.update(k_eta=eta,k_eta_B=eta,Re_lambda=reynolds)
    sampling=t>=30
    ts=t[sampling]
    eta_s=eta[sampling]
    eps_s=eps[sampling]
    threshold=nu**3*(kmax/1.5)**4
    eta_p05=float(np.quantile(eta_s,.05))
    eps_p95=float(np.quantile(eps_s,.95))

    sweep={}
    for candidate in (.0022,.00225,.0023,.00235,.0024,.00245):
        ceiling=candidate**3*(kmax/1.5)**4
        sweep[f"{candidate:.5f}"]={
            "epsilon_ceiling":ceiling,
            "headroom_vs_baseline_p95":ceiling/eps_p95-1,
            "headroom_vs_baseline_max":ceiling/max(eps_s)-1,
            "frozen_K_eps_Re_scaling":float(np.sqrt(nu/candidate)),
            "admission_at_eps_multipliers":{str(m):float(np.mean(m*eps_s<=ceiling))
                    for m in (.85,.9,1.,1.05,1.1,1.15,1.2)}}

    opportunities=[r for r in rows if r["kind"]=="opportunity"]
    accepted=np.array([r["accepted"] for r in opportunities])
    rejected=~accepted
    assert (len(opportunities),int(accepted.sum()),int(rejected.sum()))==(222,182,40)
    indices=np.array([r["step"]-1 for r in opportunities])
    event_t=t[indices]
    assert np.all(event_t==[r["t"] for r in opportunities])
    assert np.all(rejected==(eps[indices]>threshold))
    event_variables={k: x[indices] for k,x in variables.items()}
    event_variables["gradient_squared"]=event_variables["scalar_diffusion"]/nu
    event_variables["target_time"]=np.array([r["target"] for r in opportunities])
    event_stats={}
    for key in ("eps","scalar_half_variance","gradient_squared","target_time"):
        x=event_variables[key]
        event_stats[key]={"accepted_mean":float(x[accepted].mean()),
                          "rejected_mean":float(x[rejected].mean()),
                          "point_biserial":float(np.corrcoef(x,rejected)[0,1])}
    event_stats["scalar_half_variance"]["rejection_by_quartile"]=[
        float(np.mean(rejected[inds])) for inds in np.array_split(np.argsort(event_variables["scalar_half_variance"]),4)]
    event_stats["gradient_squared"]["rejection_by_quartile"]=[
        float(np.mean(rejected[inds])) for inds in np.array_split(np.argsort(event_variables["gradient_squared"]),4)]
    # Remove fixed five-unit block means to check broad time confounding.
    blocks=np.minimum(((event_t-30)//5).astype(int),3)
    for key in ("scalar_half_variance","gradient_squared"):
        xc=event_variables[key].copy()
        yc=rejected.astype(float)
        for j in range(4):
            mask=blocks==j
            xc[mask]-=np.mean(xc[mask])
            yc[mask]-=np.mean(yc[mask])
        event_stats[key]["within_block_correlation"]=float(np.corrcoef(xc,yc)[0,1])
    gaps=np.diff(np.flatnonzero(accepted))
    gap_lengths=reject_runs(rejected)
    result={
        "coverage":{"first_t":float(t[0]),"last_t":float(t[-1]),"steps":len(t),
                    "turnover":turnover,"cadence":cadence},
        "full_distributions":{k:distribution(x) for k,x in variables.items()},
        "sample_distributions":{k:distribution(x[sampling]) for k,x in variables.items()},
        "five_unit_means":windows(t,variables,[(max(a,t[0]),a+5) for a in range(0,50,5)]),
        "resolution":{"epsilon_threshold":threshold,"epsilon_p95":eps_p95,"eta_p05":eta_p05,
                      "epsilon_time_weighted_p95":float(time_quantile(ts,eps_s,.95)),
                      "nu_for_p95_fixed_epsilon":nu*(eps_p95/threshold)**(1/3),
                      "nu_for_max_fixed_epsilon":nu*(max(eps_s)/threshold)**(1/3),
                      "step_fraction":float(np.mean(eta_s>=1.5)),
                      "time_fraction":float(np.average(eta_s>=1.5,weights=np.diff(ts,prepend=30))),
                      "sweep":sweep},
        "export":{"events":len(opportunities),"accepted":int(accepted.sum()),"rejected":int(rejected.sum()),
                  "rejected_runs":gap_lengths,
                  "accepted_gap_counts":{str(k):int(np.sum(gaps==k)) for k in np.unique(gaps)},
                  "actual_interframe_time":distribution(np.diff(event_t[accepted])),
                  "adaptive_lateness":distribution(event_t-event_variables["target_time"]),
                  "block_rejections":[[int(np.sum(rejected[m])),int(np.sum(m))]
                                      for a in (30,35,40,45)
                                      for m in [(event_t>=a)&(event_t<a+5)]],
                  "conditioned":event_stats},
        "autocorrelation":{f"{lo}:{hi}":{k:correlations(t,variables[k],turnover,lo,hi)
                          for k in ("K","scalar_half_variance","eps","eps_inj",
                                    "scalar_production","scalar_diffusion")}
                            for lo,hi in [(10,50),(30,50)]},
        "blocks_in_TL":{k:block_variability(t,variables[k],turnover)
                        for k in ("K","scalar_half_variance")}}
    with args.output.open("x") as stream:
        json.dump(result,stream,indent=2,allow_nan=False)
        stream.write("\n")


if __name__=="__main__":
    main()
