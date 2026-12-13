"""Bounded offline analysis of the committed T71 evidence."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tide-diagnosis"))
from diagnose import time_weighted_mean

out = Path(sys.argv[1])
rows = [json.loads(l) for l in (out / "native.jsonl").read_text().splitlines()]
step = [r for r in rows if r["kind"] == "step"]
ops = [r for r in rows if r["kind"] == "opportunity"]
assert len(ops) == 182 and all(r["accepted"] for r in ops)
t = np.array([r["t"] for r in step])
v = {k: np.array([r[k] for r in step]) for k in
     ("K", "eps", "eps_inj", "scalar_variance", "scalar_production", "scalar_diffusion")}
v["halfvar"] = v.pop("scalar_variance") / 2
v["w_theta"] = -v["scalar_production"]  # publisher G=1
assert t[-1] == 60
blocks = {f"{a}:{a+5}": {k: time_weighted_mean(t, x, max(a,t[0]),a+5)
                         for k,x in v.items()} for a in range(0,60,5)}
failure = {}
for k in ("K","halfvar"):
    average = time_weighted_mean(t,v[k],40,60)
    failure[k] = [(blocks[f"{a}:{a+5}"][k]/average-1) for a in range(40,60,5)]

# Stationary covariance benchmark for adjacent block means under exponential ACF.
rng = np.random.default_rng(7201)
draws = 60000
normal = rng.normal(size=(draws,8))
common_scale = np.sqrt(3/rng.chisquare(5,size=(draws,1)))

def simulated_probability(duration, cv, tau, n, law):
    b = duration/n
    rho = np.exp(-b/tau)
    lag = np.abs(np.arange(n)[:,None]-np.arange(n))
    cov = tau*tau/b**2 * (1-rho)**2 * rho**np.maximum(lag-1,0)
    np.fill_diagonal(cov,2*tau/b**2*(b-tau*(1-rho)))
    z = normal[:,:n] @ np.linalg.cholesky(cov).T * cv
    if law == "lognormal":
        lv = np.log1p(cv*cv*cov[0,0])
        x = np.exp(z*np.sqrt(lv/(cv*cv*cov[0,0]))-lv/2)
    else:
        x = 1 + z*(common_scale if law == "t5" else 1)
    mean = x.mean(axis=1)
    return float(np.mean((mean>0) & (np.max(np.abs(x-mean[:,None]),axis=1)
                                      <= .10*mean)))

def required(cv,tau,n,law,p):
    lo,hi=1.,10000.
    for _ in range(23):
        mid=(lo+hi)/2
        if simulated_probability(mid,cv,tau,n,law)>=p:
            hi=mid
        else:
            lo=mid
    return round(hi,1)

sci=json.loads((out/"scientific-summary.json").read_text())["autocorrelation"]["40:60"]
design={}
for k,tau_key in (("K","K"),("halfvar","scalar_half_variance")):
    m=time_weighted_mean(t,v[k],40,60)
    cv=np.sqrt(time_weighted_mean(t,(v[k]-m)**2,40,60))/m
    tau=sci[tau_key]["positive_lobe"]
    design[k]={"cv":cv,"tau":tau,"at_20":{
        law:simulated_probability(20,cv,tau,4,law) for law in ("normal","lognormal","t5")},
        "durations_50_80_95":{law:[required(cv,tau,4,law,p) for p in (.5,.8,.95)]
                               for law in ("normal","lognormal","t5")},
        "normal_duration_80_tau_sensitivity":{str(x):required(cv,x,4,"normal",.8)
            for x in (.95, tau, 3.0)},
        "normal_duration_80_block_count":{str(n):required(cv,tau,n,"normal",.8)
                                            for n in (2,4,8)}}
    # A +50% excursion lasting four units shifts one block mean by 2 / block width
    # under the illustrative constant-background, complete-containment scenario.
    design[k]["illustrative_single_pulse_deviation"] = {
        str(T): (.5*4/(T/4)-.5*4/T)/(1+.5*4/T) for T in (20,40,80,160)}
spec=np.load(out/"spectra.npz")
shell=spec["k"]<=4
ke=spec["E"][:,shell].sum(axis=1)
keb={f"{a}:{a+5}":float(ke[(spec["t"]>=a)&(spec["t"]<a+5)].mean())
     for a in (40,45,50,55)}
hashes={p.removeprefix("./"):h for h,p in
        (line.split(None,1) for line in (out/"artifacts.sha256").read_text().splitlines())}
torch.set_num_threads(4)
rng=np.random.default_rng(7202)
points=tuple(np.asarray(rng.integers(256,size=(3,2048))))
rays=rng.integers(256,size=(256,3))
rayx=(rays[:,2,None]+np.arange(16))%256
points_series=[]
rays_series=[]
spectral=[]
selected={0,20,40,60,80,100,120,140,150,160,170,181}
def tensor_stats(a):
    a=np.asarray(a,dtype=np.float64).ravel()
    z=(a-a.mean())/a.std()
    return {"mean":float(a.mean()),"sd":float(a.std()),
            "excess_kurtosis":float(np.mean(z**4)-3),"standardized_abs_gt_3":float(np.mean(abs(z)>3)),
            "p01_p50_p99":np.quantile(a,[.01,.5,.99]).tolist()}

n=256
kz=torch.fft.fftfreq(n,d=1/n).view(n,1,1)
ky=torch.fft.fftfreq(n,d=1/n).view(1,n,1)
kx=torch.fft.rfftfreq(n,d=1/n).view(1,1,-1)
k2=kx*kx+ky*ky+kz*kz
low=(k2>0)&(k2<=16)
weights=torch.full((n//2+1,),2.); weights[[0,-1]]=1.
for i,op in enumerate(ops):
    name=f"frames/frame{i:03d}.pt"
    path=out/name
    if i in selected:
        with path.open("rb") as f:
            assert hashlib.file_digest(f,"sha256").hexdigest()==hashes[name]
    data=torch.load(path,mmap=True,weights_only=True,map_location="cpu")
    assert data["t"]==op["t"] and data["frame"]==i
    theta=data["theta"]
    points_series.append(theta[points].numpy().copy())
    rays_series.append(theta[rays[:,0,None],rays[:,1,None],rayx].mean(dim=1).numpy().copy())
    if i not in selected:
        continue
    u=data["u"]
    sh=torch.fft.rfftn(theta)/n**3
    wsh=torch.fft.rfftn(u[2])/n**3
    power=sh.abs().square()*weights
    cross=(wsh*sh.conj()).real*weights
    grad_transfer=0.
    for axis,k in enumerate((kx,ky,kz)):
        grad=torch.fft.irfftn(1j*k*sh*low,s=(n,n,n),dim=(-3,-2,-1))*n**3
        grad_transfer+=float((grad*u[axis]*theta).mean())
    tiled=theta.reshape(4,64,4,64,4,64).permute(0,2,4,1,3,5).reshape(64,-1)
    local_variance=tiled.var(dim=1,correction=0)
    normalized=[]
    for k in (kx,ky,kz):
        normalized.append([float((power*torch.cos(k*2*np.pi*l/n)).sum()/power.sum())
                           for l in (8,32)])
    spectral.append({"frame":i,"t":op["t"],"total_production":float(-cross.sum()),
          "native_production":step[op["step"]-1]["scalar_production"],
          "low_production":float(-cross[low].sum()),"vertical_variance":float((wsh.abs().square()*weights).sum()),
          "low_vertical_variance":float((wsh.abs().square()*weights)[low].sum()),
          "scalar_halfvar":float(.5*power.sum()),"low_scalar_halfvar":float(.5*power[low].sum()),
          "low_scalar_diffusion":float(.0024*(power*k2)[low].sum()),
          "low_scalar_advection_into_band":grad_transfer,"axial_covariance_norm_x_y_z":normalized,
          "tile_variance_p10_p50_p90":torch.quantile(local_variance,torch.tensor([.1,.5,.9])).tolist()})

def temporal(samples):
    a=np.asarray(samples,dtype=np.float64)
    times=np.array([o["t"] for o in ops])
    lags=(1,5,10,20,40)
    thresholds=np.quantile(a,[.25,.5,.75])
    pooled=[]
    for lag in lags:
        x,y=a[:-lag],a[lag:]
        q=np.digitize(x,thresholds)
        pooled.append({"lag_targets":lag,"actual_median_lag":float(np.median(times[lag:]-times[:-lag])),
            "correlation":float(np.corrcoef(x.ravel(),y.ravel())[0,1]),
            "delta_mean_by_issue_quartile":[float((y-x)[q==i].mean()) for i in range(4)],
            "forecast_upper_quartile_probability":[float((y[q==i]>thresholds[-1]).mean()) for i in range(4)]})
    return {"moments":tensor_stats(a),"early_moments":tensor_stats(a[:91]),
            "late_moments":tensor_stats(a[91:]),"lags":pooled}

terminal=torch.load(out/"terminal.pt",mmap=True,weights_only=True,map_location="cpu")
force=terminal["ou_hat"]
force_variance=float((force.abs().square()*weights).sum()/n**6)
result={"blocks":blocks,"stationarity_locked":failure,"stationary_scenarios":design,
        "low_shell_kinetic_energy_blocks":keb,"terminal_ou_field_mean_square":force_variance,
        "snapshots":spectral,"pointwise":temporal(points_series),"path_average":temporal(rays_series)}
with Path(sys.argv[2]).open("x") as f:
    json.dump(result,f,indent=2,allow_nan=False)
    f.write("\n")
