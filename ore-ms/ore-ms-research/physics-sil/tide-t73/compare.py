"""Exact frozen latent M05 null versus the T72 T71 sampling design, CPU only."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import torch

root=Path(__file__).resolve().parents[2]
cfg=json.loads((root/"m08/config.json").read_text())
weights=np.asarray(cfg["weights"])
modes=np.arange(len(weights))
ratio=cfg["velocity_m_s"]*cfg["tau_s"]/cfg["period_m"]
lags=(1,5,10,20,40)
shifts=(8,16,32,64)
torch.set_num_threads(2)

def cdf(x):
    return .5*(1+torch.erf(torch.from_numpy(np.asarray(x))/np.sqrt(2)).numpy())

def kernel(cells,scale=1.):
    return np.cos(2*np.pi*(np.asarray(cells)*scale)[...,None] * modes/256) @ weights

def segment_weights(scale=1.):
    return weights*np.abs(np.exp(2j*np.pi*np.arange(16)[:,None]*modes*scale/256).mean(axis=0))**2

def rho(s,tau,segment=False,scale=1.):
    w=segment_weights(scale) if segment else weights
    a=np.asarray(s)/tau
    return np.exp(-a)*(np.cos(2*np.pi*a[...,None]*ratio*modes)@w)/sum(w)

def corr(x,y):
    x=np.asarray(x,dtype=np.float64).ravel()
    y=np.asarray(y,dtype=np.float64).ravel()
    x=x-x.mean(); y=y-y.mean()
    return float(np.dot(x,y)/np.sqrt(np.dot(x,x)*np.dot(y,y)))

def pairs(mask,lag):
    return np.flatnonzero(mask[:-lag]&mask[lag:])

def scale_fit(signal,mask,locations,model,segment=False,spatial_scale=1.):
    grid=np.geomspace(.1,30,500)
    cost=np.zeros(len(grid))
    for lag in lags[:4]:
        ix=pairs(mask,lag)
        if len(ix)<8:
            continue
        empirical=corr(signal[ix][:,locations],signal[ix+lag][:,locations])
        s=(times[ix+lag]-times[ix])[None,:]
        trial=rho(s,grid[:,None],segment,spatial_scale) if model=="m05" else np.exp(-s/grid[:,None])
        cost+=(trial.mean(axis=1)-empirical)**2
    assert np.any(cost>0)
    return float(grid[np.argmin(cost)])

def crps(y,mu,sd):
    z=(y-mu)/sd
    return sd*(z*(2*cdf(z)-1)+np.sqrt(2/np.pi)*np.exp(-.5*z*z)-1/np.sqrt(np.pi))

def hi_hi(r):
    g,w=np.polynomial.legendre.leggauss(96)
    q=.6744897501960817
    z=q+(g+1)*(8-q)/2
    return float(((1-cdf((q-r*z)/np.sqrt(1-r*r)))*np.exp(-z*z/2)@w)
                 *(8-q)/2/(.25*np.sqrt(2*np.pi)))

p=Path(sys.argv[1])
rows=[json.loads(l) for l in (p/"native.jsonl").read_text().splitlines()]
opp=[r for r in rows if r["kind"]=="opportunity"]
assert len(opp)==182 and all(r["accepted"] for r in opp)
times=np.array([r["t"] for r in opp])
rng=np.random.default_rng(7202)
coords=rng.integers(256,size=(3,2048))
rays=rng.integers(256,size=(256,3))
rayx=(rays[:,2,None]+np.arange(16))%256
locs=[coords[0],rays[:,0]]
point=[]; segment=[]; shifted=[]; opposite=[]; energy=[]
for i,row in enumerate(opp):
    data=torch.load(p/f"frames/frame{i:03d}.pt",mmap=True,weights_only=True,map_location="cpu")
    assert data["t"]==row["t"] and data["frame"]==i
    theta=data["theta"]
    ix=tuple(coords)
    point.append(theta[ix].numpy().copy())
    segment.append(theta[rays[:,0,None],rays[:,1,None],rayx].mean(dim=1).numpy().copy())
    opposite.append(theta[(coords[0]+128)%256,coords[1],coords[2]].numpy().copy())
    neighbors=[]
    for axis in (2,1,0):
        for distance in shifts:
            other=coords.copy()
            other[axis]=(other[axis]+distance)%256
            neighbors.append(theta[tuple(other)].numpy().copy())
    shifted.append(neighbors)
    lines=theta[rays[:,0],rays[:,1],:].numpy()
    f=np.abs(np.fft.rfft(lines,axis=-1))**2
    f[:,1:-1]*=2
    energy.append(np.stack((f[:,3:].sum(axis=1),f.sum(axis=1)),axis=-1))
series=[np.asarray(point,dtype=np.float64),np.asarray(segment,dtype=np.float64)]
neighbors=np.asarray(shifted,dtype=np.float64)
opposite=np.asarray(opposite)
energy=np.asarray(energy)
cal=(times>=40)&(times<45)
ac=[z<64 for z in locs]
assess=(times>=45)
held=[(z>=128)&(z<192) for z in locs]
all_locs=[np.ones(len(z),dtype=bool) for z in locs]
mean=float(series[0][cal][:,ac[0]].mean())
sd=float(series[0][cal][:,ac[0]].std())
xcal=series[0][cal][:,ac[0]]
ycal=neighbors[cal,0][:,ac[0]]
matching=float(corr(xcal,ycal))
spatial_scale=float(np.interp(matching,kernel(8,np.linspace(8,.1,2000)),np.linspace(8,.1,2000)))
tau=scale_fit(series[0],cal,ac[0],"m05")
tau_local_space=scale_fit(series[0],cal,ac[0],"m05",False,spatial_scale)
baseline_tau=[scale_fit(x,cal,c,"single") for x,c in zip(series,ac,strict=True)]

def spatial(mask, locations):
    x=series[0][mask][:,locations[0]]
    c=[corr(x,y[:,locations[0]]) for y in neighbors[mask].transpose(1,0,2)]
    xf=(x-x.mean())/x.std()
    y=neighbors[mask,1][:,locations[0]]
    yf=(y-y.mean())/y.std()
    q=.6744897501960817
    e=energy[mask][:,locations[1]]
    frame_spectral=e[:,:,0].sum(axis=1)/e[:,:,1].sum(axis=1)
    var_ratio=float(np.var(series[1][mask][:,locations[1]])/np.var(x))
    return {"spatial_corr_x_y_z":np.asarray(c).reshape(3,-1).tolist(),
            "point_sd":float(x.std()),"segment_variance_ratio":var_ratio,
            "forbidden_x_energy_fraction":float(e[:,:,0].sum()/e[:,:,1].sum()),
            "forbidden_x_energy_frame_range":[float(frame_spectral.min()),float(frame_spectral.max())],
            "high_high_x16":float(np.mean(yf[xf>q]>q)),
            "high_high_matched_gaussian":hi_hi(c[1]),
            "point_excess_kurtosis":float(np.mean(xf**4)-3),
            "point_abs_gt_3":float(np.mean(np.abs(xf)>3)),
            "shift_z128_correlation":corr(x,opposite[mask][:,locations[0]])}

def assess_pairs(mask,locations,diagnostic=False):
    theta_tau=scale_fit(series[0],mask,locations[0],"m05") if diagnostic else tau
    bt=[scale_fit(x,mask,L,"single") for x,L in zip(series,locations,strict=True)] if diagnostic else baseline_tau
    models=[]
    for lag in lags:
        ix=pairs(mask,lag)
        if len(ix)<3:
            continue
        s=times[ix+lag]-times[ix]
        record={"lag":lag,"s":float(np.median(s)),"pairs_in_time":len(ix),"observables":[]}
        by_signal=[]
        for j,(signal,L,c) in enumerate(zip(series,locations,ac,strict=True)):
            issue=signal[ix][:,L]; target=signal[ix+lag][:,L]
            training=signal[mask][:,L] if diagnostic else signal[cal][:,c]
            center=float(training.mean()) if diagnostic else mean
            amp=float(series[0][mask][:,locations[0]].std()) if diagnostic else sd
            scale=np.sqrt(sum(segment_weights())) if j else 1.
            a=rho(s,theta_tau,bool(j))[:,None]
            mu=center+a*(issue-center)
            predsd=amp*scale*np.sqrt(1-a*a)
            a1=np.exp(-s/bt[j])[:,None]
            m1=float(training.mean())+a1*(issue-training.mean())
            sd1=float(training.std())*np.sqrt(1-a1*a1)
            errors=np.stack((crps(target,mu,predsd).mean(axis=1),
                np.abs(target-issue).mean(axis=1),crps(target,m1,sd1).mean(axis=1)),axis=1)/sd
            q=np.quantile(training,[.25,.5,.75])
            groups=np.digitize(issue,q)
            z=(target-mu)/predsd
            conditional=[]
            for k in range(4):
                g=groups==k
                if not g.any():
                    conditional.append(None)
                else:
                    conditional.append({"count":int(g.sum()),
                        "delta_dns":float((target-issue)[g].mean()/sd),
                        "delta_m05":float((mu-issue)[g].mean()/sd),
                        "upper_dns":float(np.mean(target[g]>q[-1])),
                        "upper_m05":float((1-cdf((q[-1]-mu)/predsd))[g].mean())})
                    row=conditional[-1]
                    row["delta_discrepancy"]=row["delta_dns"]-row["delta_m05"]
                    row["upper_discrepancy"]=row["upper_dns"]-row["upper_m05"]
            by_signal.append((issue,target,a,errors))
            record["observables"].append({"dns":corr(issue,target),"m05":float(a.mean()),
                "m05_half_double_tau":[float(rho(s,theta_tau*m,bool(j)).mean()) for m in (.5,2)],
                "m05_local_space_fit":float(rho(s,tau_local_space,bool(j),spatial_scale).mean()),
                "single":float(a1.mean()),"conditional":conditional,
                "correlation_discrepancy":corr(issue,target)-float(a.mean()),
                "crps_m05_persistence_single":errors.mean(axis=0).tolist(),
                "residual_sd":float(z.std()),"residual_issue_corr":corr(z,issue),
                "residual_lag1_corr":corr(z[:-1],z[1:])})
        v=record["observables"]
        record["delta_dns"]=v[1]["dns"]-v[0]["dns"]
        record["delta_m05"]=v[1]["m05"]-v[0]["m05"]
        record["delta_discrepancy"]=record["delta_dns"]-record["delta_m05"]
        scales=[]
        ib=np.floor((times[ix]-40)/2.2).astype(int)
        jb=np.floor((times[ix+lag]-40)/2.2).astype(int)
        for b in np.union1d(ib,jb):
            keep=(ib!=b)&(jb!=b)
            if keep.sum()<5 or keep.all():
                continue
            r=[corr(x[keep],y[keep])-float(a[keep].mean()) for x,y,a,_ in by_signal]
            e=[float((score[keep,0]-score[keep,2]).mean()) for _,_,_,score in by_signal]
            scales.append([*r,r[1]-r[0],*e])
        record["deleted_time_block_range_point_segment_delta_then_score_diffs"]=(
            np.stack((np.min(scales,axis=0),np.max(scales,axis=0))).tolist() if len(scales)>=3 else None)
        models.append(record)
    return {"tau_m05":theta_tau,"tau_single_point_segment":bt,"lags":models}

spatial_groups={
    "calibration":(cal,ac),"chronological_holdout":(assess,all_locs),
    "held_slab_40_50":(times<50,held),"held_slab_50_55":((times>=50)&(times<55),held),
    "held_slab_55_60":(times>=55,held),
    "calibration_slab_45_60":(assess,ac),"held_slab_45_60":(assess,held)}
temporal_groups={
    "chronological_holdout":(assess,all_locs),"first_stratum_held_slab":(times<50,held),
    "first_stratum_all_40_50":(times<50,all_locs),
    "first_stratum_time_holdout":((times>=45)&(times<50),all_locs),
    "middle_stratum":((times>=50)&(times<55),all_locs),"late_stratum":(times>=55,all_locs),
    "held_slab_middle":((times>=50)&(times<55),held),"held_slab_late":(times>=55,held),
    "held_slab_time_holdout":(assess,held),"pooled":(np.ones(len(times),dtype=bool),all_locs)}
results={"input_ledger_sha256":hashlib.sha256((p/"native.jsonl").read_bytes()).hexdigest(),
      "frames":len(times),"m05_weights":weights.tolist(),"advection_times_tau_over_period":ratio,
      "calibration_point_mean":mean,"calibration_point_sd":sd,"tau_m05":tau,
      "local_spatial_scale":spatial_scale,"tau_local_space_fit":tau_local_space,
      "tau_single_point_segment":baseline_tau,
      "spatial_m05":kernel(shifts).tolist(),"spatial_m05_local_fit":kernel(shifts,spatial_scale).tolist(),
      "max_absolute_m05_delta_any_time_scale":{
          str(scale):float(np.max(np.abs(rho(np.linspace(0,40,100001),1,True,scale)
                                       -rho(np.linspace(0,40,100001),1))))
          for scale in (1.,spatial_scale)},
      "segment_to_point_variance_m05":float(sum(segment_weights())),
      "segment_to_point_variance_m05_local_fit":float(sum(segment_weights(spatial_scale))),
      "spatial_high_high_m05":hi_hi(float(kernel(16))),
      "spatial_high_high_m05_local_fit":hi_hi(float(kernel(16,spatial_scale))),
      "spatial":{k:spatial(*args) for k,args in spatial_groups.items()},
      "temporal":{k:assess_pairs(*args) for k,args in temporal_groups.items()},
      "recalibrated":{k:assess_pairs(*temporal_groups[k],diagnostic=True) for k in
         ("first_stratum_time_holdout","middle_stratum","late_stratum")}}
with Path(sys.argv[2]).open("x") as f:
    json.dump(results,f,indent=2,allow_nan=False)
    f.write("\n")
