"""Frozen T76 scoring over fixed x lines and genuine native opportunity times."""
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/"tide-t74"))
import analyze as t74

LOCK = json.loads((HERE/"scoring-lock.json").read_text())
LAGS = tuple(LOCK["lags"])
PRIMARY = len(LOCK["primary_lags"])
MIN_PAIRS = LOCK["min_pairs"]
MINIMUM = np.array(LOCK["minimum_improvements"])
FRAME_DT = LOCK["cadence"]
BLOCK = LOCK["bootstrap"]["primary_block"]
DRAWS = LOCK["bootstrap"]["draws"]
SEED = LOCK["bootstrap"]["seed"]
MIN_DRAWS = LOCK["bootstrap"]["minimum_valid"]
PARITY = json.loads((HERE.parent/"tide-t75/receipt.json").read_text())
REFERENCE = PARITY["turnover_reference"]["T_L"]


def anchors():
    rng = np.random.default_rng(7202)
    rng.integers(256, size=(3, 2048))
    return rng.integers(256, size=(256, 3)).T


@dataclass(frozen=True)
class Model:
    dc: float
    means: tuple
    sd: float
    power: tuple
    speed: float
    tau_s: tuple
    tau_st: tuple
    boundary: bool = False

    @property
    def ratio(self):
        return self.tau_st[0]/self.tau_st[1]


def zero_shot():
    z = PARITY["zero_shot"]
    return Model(z["calibration_dc_offset"], (z["point_mean"], z["segment_mean"]),
                 z["point_sd"], tuple(z["model_power_by_mode"]),
                 PARITY["speed_periods_per_turnover"], tuple(PARITY["tau_in_turnovers"]["S"]),
                 tuple(PARITY["tau_in_turnovers"]["ST"]))


def observations(lines, x):
    anchor = np.arange(x.size)
    return np.stack((lines[:,anchor,x],
                     lines[:,anchor[:,None],(x[:,None]+np.arange(16))%256].mean(-1)))


def pairs(indices, lag, block=None):
    """Indices retain the original opportunity grid, even with gaps or deletions."""
    targets = np.searchsorted(indices, indices+lag)
    issue = np.flatnonzero(targets < len(indices))
    end = targets[issue]
    keep = indices[end] == indices[issue]+lag
    if block is not None:
        keep &= block[issue] == block[end]
    return issue[keep], end[keep]


def block_labels(indices, first, last, width):
    # The closed terminal sample belongs to the final block.
    size = round(width/FRAME_DT)
    count = int(np.ceil((last-first)/size))
    return np.minimum((indices-first)//size, count-1), count


class Unsupported(ValueError):
    pass


class Calibration:
    """Only accepts the designated calibration slab and pre-split development arrays."""

    def __init__(self, indices, times, lines, x):
        if indices[0]<0 or indices[-1]>=400:
            raise ValueError("target calibration received holdout or wrong window")
        self.indices = indices
        self.time = times*REFERENCE
        self.coeff = np.fft.rfft(lines,axis=-1)/256
        self.obs = observations(lines,x)
        self.dc = self.coeff[:,:,0].real
        self.raw_power = (abs(self.coeff)**2*t74.PARSEVAL).mean(axis=1)

    def fit(self, block=None, weights=None):
        frame_weight = np.ones(len(self.indices)) if weights is None else weights[block]
        if not frame_weight.sum():
            raise Unsupported("no development observations")
        dc = float(np.average(self.dc.mean(axis=1),weights=frame_weight))
        obs = self.obs
        means = np.average(obs.mean(axis=-1),axis=1,weights=frame_weight)
        sd = np.sqrt(np.average(((obs[0]-means[0])**2).mean(axis=-1),weights=frame_weight))
        if not np.isfinite(sd) or sd <= 0:
            raise Unsupported("zero or nonfinite calibration variance")
        power = np.average(self.raw_power,axis=0,weights=frame_weight)
        power[0] = float(np.average(((self.dc-dc)**2).mean(axis=1),weights=frame_weight))
        power[:3] = power[:3].sum()*t74.LOW
        coeff = self.coeff.copy()
        coeff[:,:,0] -= dc
        if weights is None and np.all(np.diff(self.indices)==1):
            for lag in LAGS[:2]:
                a,b = pairs(self.indices,lag)
                if len(a)<MIN_PAIRS:
                    raise Unsupported("missing development lag pairs")
                _,left,right = t74.moments(coeff,a,b)
                if (min(left[:,1:3].sum(0).min(),right[:,1:3].sum(0).min())<=0 or
                    any(term[:,band].sum()<=0 for term in (left,right) for band in t74.BANDS)):
                    raise Unsupported("missing development phase modes")
            speed, taus, boundary = t74.fits(self.time, coeff, np.ones(len(self.time),dtype=bool))
        else:
            speed, taus, boundary = weighted_fits(self.time, coeff, self.indices, block, frame_weight)
        return Model(dc,tuple(means),float(sd),tuple(power[:16]),float(speed*REFERENCE),
                     tuple(taus["S"]/REFERENCE),tuple(taus["ST"]/REFERENCE),boundary)


def weighted_fits(times, coeff, indices, block, weight):
    speeds = np.linspace(-.5,.5,2001)
    grid = np.geomspace(.1,30,500)
    loss = np.zeros(len(speeds))
    samples = []
    for lag in LAGS[:2]:
        a,b = pairs(indices,lag,block)
        keep = weight[a]>0
        a,b = a[keep],b[keep]
        w = weight[a]
        if len(a)<MIN_PAIRS:
            raise Unsupported("missing development lag pairs")
        dt = times[b]-times[a]
        cross, left, right = t74.moments(coeff,a,b)
        norm = np.sqrt((w[:,None]*left[:,1:3]).sum(0)*(w[:,None]*right[:,1:3]).sum(0))
        if np.any(norm<=0):
            raise Unsupported("missing development phase modes")
        phase = 2*np.pi*dt[:,None]*t74.MODES[1:3]
        loss -= ((np.exp(1j*speeds[:,None,None]*phase)*cross[:,1:3]*w[:,None])
                 .sum(axis=1).real/norm).sum(axis=1)
        samples.append((dt,cross,left,right,w))
    speed_index = int(loss.argmin())
    speed = speeds[speed_index]
    costs = np.zeros((len(grid),2))
    for dt,cross,left,right,w in samples:
        obs = t74.covariance((cross*w[:,None],left*w[:,None],right*w[:,None]),dt,speed).real
        if not np.isfinite(obs).all():
            raise Unsupported("missing development band")
        expected = np.exp(-dt/grid[:,None])@w/w.sum()
        costs += (expected[:,None]-obs)**2
    one,two = costs.sum(axis=1).argmin(), costs.argmin(axis=0)
    boundary = speed_index in (0,len(speeds)-1) or any(i in (0,len(grid)-1) for i in (one,*two))
    return speed,{"S":grid[[one,one]],"ST":grid[two]},bool(boundary)


@dataclass
class PairRows:
    issue: np.ndarray
    end: np.ndarray
    dt: np.ndarray
    cross: np.ndarray
    sides: np.ndarray
    pearson: np.ndarray
    decay: np.ndarray
    prediction: np.ndarray
    crps: np.ndarray
    innovation: np.ndarray

    @staticmethod
    def correlation(sums):
        a,b,aa,bb,ab,n = np.moveaxis(sums,-1,0)
        with np.errstate(divide="ignore",invalid="ignore"):
            return (ab-a*b/n)/np.sqrt((aa-a*a/n)*(bb-b*b/n))

    def pooled(self, weights, diagnostics=False):
        w = np.asarray(weights,dtype=float)
        count = int(w.sum())
        if np.count_nonzero(w)<MIN_PAIRS:
            raise Unsupported("fewer than eight native pairs")
        numerator = w@self.cross
        energy = np.einsum("p,psi->si",w,self.sides)
        with np.errstate(divide="ignore",invalid="ignore"):
            band = numerator/np.sqrt(energy[0]*energy[1])
        rho = self.correlation(np.einsum("p,poi->oi",w,self.pearson))
        decay,pred,crps = [np.einsum("p,pmo->mo",w,arr)/count for arr in
                          (self.decay,self.prediction,self.crps)]
        agg = rho[1]-rho[0]
        metrics = np.stack((abs(decay-band.real).mean(1),
                            abs(pred[:,1]-pred[:,0]-agg), crps.mean(1)),axis=1)
        if not np.isfinite(metrics).all():
            raise Unsupported("undefined normalized covariance, persistence or CRPS")
        row = dict(pairs=count,band=band.real.tolist(),quadrature=band.imag.tolist(),
                   rho=rho.tolist(),aggregation=float(agg),metrics=metrics.tolist())
        if diagnostics:
            times = self.dt[w>0]
            row["delta_t"] = [float(times.min()),float((w@self.dt)/count),float(times.max())]
            dep = self.correlation(np.einsum("p,pmi->mi",w,self.innovation))
            for i,name in enumerate(("S","ST")):
                row[name] = dict(band=decay[i].tolist(),rho=pred[i].tolist(),
                                 aggregation=float(pred[i,1]-pred[i,0]),crps=crps[i].tolist(),
                                 innovation_corr=float(dep[i]) if np.isfinite(dep[i]) else None)
        return row,metrics


def sufficient(a,b):
    return np.stack((a.sum(-1),b.sum(-1),(a*a).sum(-1),(b*b).sum(-1),
                     (a*b).sum(-1),np.full(a.shape[:-1],a.shape[-1])),axis=-1)


def pair_rows(indices, times, coeff, obs, x, model, lag):
    a,b = pairs(indices,lag)
    dt = times[b]-times[a]
    if np.any(dt<=0):
        raise ValueError("nonmonotonic native timestamps")
    cross,left,right = t74.moments(coeff,a,b)
    phase = np.exp(2j*np.pi*dt[:,None]*model.speed*t74.MODES)
    band_cross = np.stack([(cross*phase)[:,sl].sum(1) for sl in t74.BANDS],axis=1)
    sides = np.stack([np.stack([item[:,sl].sum(1) for sl in t74.BANDS],axis=1)
                      for item in (left,right)],axis=1)
    y0,y1 = obs[:,a],obs[:,b]
    stats = sufficient(y0,y1).transpose(1,0,2)
    power = np.pad(model.power,(0,113))
    powers = np.stack((power,power*abs(t74.BOX)**2))
    variance = powers.sum(axis=1)
    if np.any(variance<=0):
        raise Unsupported("zero model variance")
    decay = np.exp(-dt[:,None,None]/np.array([model.tau_s,model.tau_st]))
    factors = np.zeros((a.size,2,129))
    for band,sl in enumerate(t74.BANDS):
        factors[:,:,sl] = decay[:,:,band,None]
    pred = (factors*phase.real[:,None])@powers.T/variance
    from scipy.special import ndtr
    sigma = np.sqrt(variance*(1-pred**2))
    with np.errstate(divide="ignore",invalid="ignore"):
        shifted = y1.transpose(1,0,2)[:,None]-np.array(model.means)[None,None,:,None]
        mean_offset = pred[:,:,:,None]*(y0.transpose(1,0,2)[:,None]-np.array(model.means)[None,None,:,None])
        z = (shifted-mean_offset)/sigma[:,:,:,None]
        crps = (sigma[:,:,:,None]*(z*(2*ndtr(z)-1)+np.sqrt(2/np.pi)*np.exp(-z*z/2)
                                   -1/np.sqrt(np.pi))).mean(axis=-1)/model.sd
    innovation = []
    at_x = np.exp(2j*np.pi*x[:,None]*t74.MODES/256)*t74.PARSEVAL
    for i in range(2):
        residual = (coeff[b]-(factors[:,i]*phase.conj())[:,None]*coeff[a])*at_x
        aa,bb = [residual[:,:,sl].real.sum(2) for sl in t74.BANDS]
        innovation.append(sufficient(aa,bb))
    return PairRows(indices[a],indices[b],dt,band_cross,sides,stats,decay,pred,crps,
                    np.stack(innovation,axis=1))


class Cohort:
    def __init__(self, indices, times, coeff, obs, x, model):
        coeff = coeff.copy()
        coeff[:,:,0] -= model.dc
        self.indices = indices
        energy = (abs(coeff)**2*t74.PARSEVAL).mean(axis=1)
        self.bands = np.stack([energy[:,sl].sum(1) for sl in t74.BANDS],axis=1)
        self.total = energy.sum(1)
        centered = energy.mean(0)
        centered[0] -= coeff[:,:,0].real.mean()**2
        self.spatial_dns = (t74.kernel(centered,t74.SHIFTS) if centered.sum()>0
                            else np.full(len(t74.SHIFTS),np.nan))
        self.spatial_model = t74.kernel(np.pad(model.power,(0,113)),t74.SHIFTS)
        self.lags = [pair_rows(indices,times,coeff,obs,x,model,lag) for lag in LAGS]

    def estimate(self, weights=None, diagnostics=False):
        rows,metrics = [],[]
        lags = self.lags if diagnostics else self.lags[:PRIMARY]
        for i, paired in enumerate(lags):
            w = np.ones(len(paired.issue)) if weights is None else weights[i]
            try:
                row, values = paired.pooled(w, diagnostics)
            except Unsupported:
                row,values = dict(pairs=int(w.sum()),unsupported=True),None
            rows.append(dict(lag=LAGS[i],**row))
            metrics.append(values)
        value = None if any(m is None for m in metrics[:PRIMARY]) else np.mean(metrics[:PRIMARY],axis=0)
        return value,rows

    def contrast(self, weights=None):
        value,_ = self.estimate(weights)
        return None if value is None else value[0]-value[1]

    def restrict(self, indices):
        return [np.isin(row.issue,indices)&np.isin(row.end,indices) for row in self.lags]

    def block_bootstrap(self, width, draws=DRAWS):
        labels,n = block_labels(self.indices,400,1200,width)
        pairs_by_block = []
        for row in self.lags[:PRIMARY]:
            b = labels[np.searchsorted(self.indices,row.issue)]
            inside = b==labels[np.searchsorted(self.indices,row.end)]
            pairs_by_block.append((b,inside))
        # Each draw samples whole blocks in lockstep across the three estimands.
        counts = np.random.default_rng(SEED).multinomial(n,np.full(n,1/n),size=draws)
        unique,inverse = np.unique(counts,axis=0,return_inverse=True)
        def contrast(count):
            value = self.contrast([inside*count[b] for b,inside in pairs_by_block])
            return np.full(3,np.nan) if value is None else value
        full = np.stack([contrast(count) for count in unique])[inverse]
        valid = full[np.isfinite(full).all(axis=1)]
        point = contrast(np.ones(n,dtype=int))
        out = dict(width=width,valid=int(valid.shape[0]),unsupported=int(draws-valid.shape[0]),
                   point=None if not np.isfinite(point).all() else point.tolist())
        if len(valid):
            out.update(lower=np.percentile(valid,5,axis=0).tolist(),
                       upper=np.percentile(valid,95,axis=0).tolist(),
                       joint_minimum_p05=float(np.percentile((valid/MINIMUM).min(axis=1),5)))
        return out

    def contrasts_per_issue(self):
        series = []
        for p in self.lags[:PRIMARY]:
            energy = p.sides
            with np.errstate(invalid="ignore",divide="ignore"):
                observed = p.cross.real/np.sqrt(energy[:,0]*energy[:,1])
            rho = p.correlation(p.pearson)
            agg = rho[:,1]-rho[:,0]
            errors = np.stack((abs(p.decay-observed[:,None]).mean(axis=2),
                               abs(p.prediction[:,:,1]-p.prediction[:,:,0]-agg[:,None]),
                               p.crps.mean(axis=2)),axis=2)
            series.append((p.issue,errors[:,0]-errors[:,1]))
        common = sorted(set.intersection(*(set(issues) for issues,_ in series)))
        if not common or np.any(np.diff(common)!=1):
            return np.empty((0,3))
        return np.mean([values[np.searchsorted(issues,common)] for issues,values in series],axis=0)


def ess(values, duration, cutoff):
    if len(values)<MIN_PAIRS or not np.isfinite(values).all():
        return None
    x = values-values.mean()
    zero = x@x
    if zero <= 0 or np.ptp(values)==0:
        return None
    integral = .5
    for lag in range(1,min(len(x)-1,round(cutoff/FRAME_DT))+1):
        rho = (x[:-lag]@x[lag:])/zero
        if rho<=0:
            break
        integral += rho
    return float(min(len(x),duration/(2*FRAME_DT*integral)))


def development_uncertainty(cal, draws=DRAWS):
    block,n = block_labels(cal.indices,0,400,BLOCK)
    counts = np.random.default_rng(SEED).multinomial(n,np.full(n,1/n),size=draws)
    unique,inverse = np.unique(counts,axis=0,return_inverse=True)
    estimates = []
    for weights in unique:
        try:
            model = cal.fit(block,weights)
            estimates.append((model.tau_s[0],model.tau_st[0],model.tau_st[1],model.ratio,float(model.boundary)))
        except Unsupported:
            estimates.append((np.nan,)*5)
    replicated = np.array(estimates)[inverse]
    valid = replicated[np.isfinite(replicated).all(1)]
    result = dict(valid=len(valid),unsupported=draws-len(valid),
                  interior=int(np.count_nonzero(valid[:,4]==0)))
    if len(valid):
        result.update(interval90=np.percentile(valid[:,:4],[5,95],axis=0).tolist(),
                      interval_order=["S_common","ST_low","ST_added","ST_ratio"],
                      fraction_ratio_above=float(np.mean(valid[:,3]>LOCK["ratio_min"])),
                      fraction_boundary=float(valid[:,4].mean()))
    return result


def decide(full, boot, robustness, effective, stationarity, model, *, dev=None, share=None):
    reasons = []
    if not stationarity:
        reasons.append("stationarity screen")
    if full is None:
        reasons.append("unsupported full-holdout estimand")
    if model.boundary:
        reasons.append("boundary point fit")
    if any(v is None or v<LOCK["ess_min"] for vals in effective.values() for v in vals.values()):
        reasons.append("ESS insufficient or undefined")
    if any(s["valid"]<MIN_DRAWS for s in boot.values()):
        reasons.append("bootstrap draws insufficient")
    if dev is not None and (dev["valid"]<MIN_DRAWS or dev["interior"]<MIN_DRAWS):
        reasons.append("development uncertainty unsupported or boundary-heavy")
    main = boot[str(BLOCK)]
    for width in (2,8):
        sensitivity = boot[str(width)]
        if main["point"] is None or sensitivity["point"] is None:
            reasons.append("unsupported block-width sensitivity")
        elif np.any(np.sign(main["point"])!=np.sign(sensitivity["point"])):
            reasons.append("block-width point contrast sign reversal")
        if ("joint_minimum_p05" in main and "joint_minimum_p05" in sensitivity and
            np.sign(main["joint_minimum_p05"])!=np.sign(sensitivity["joint_minimum_p05"])):
            reasons.append("block-width joint interval sign reversal")
    if any(v is None for v in robustness.values()):
        reasons.append("unsupported slab, half or deletion")
    if reasons:
        return dict(disposition="INCONCLUSIVE",reasons=list(dict.fromkeys(reasons)))
    miss = np.flatnonzero((np.asarray(full)<MINIMUM)&(np.asarray(main["upper"])<MINIMUM))
    if miss.size:
        return dict(disposition="FAIL", reasons=[f"clear threshold miss: {LOCK['metrics'][i]}" for i in miss])
    if dev is not None and not (model.ratio>LOCK["ratio_min"] and dev["fraction_ratio_above"]>=.90):
        interval = dev["interval90"]
        if interval[1][3]<=LOCK["ratio_min"]:
            return dict(disposition="FAIL",reasons=["timescale ratio below locked ordering"])
        reasons.append("timescale ordering precision")
    if dev is not None and share is None:
        reasons.append("added-band fraction undefined")
    elif dev is not None and not LOCK["added_share"][0]<=share<=LOCK["added_share"][1]:
        return dict(disposition="FAIL",reasons=["added-band energy outside locked range"])
    if not np.all(np.asarray(full)>=MINIMUM):
        reasons.append("point threshold miss without clear paired threshold failure")
    if main["joint_minimum_p05"]<=0:
        reasons.append("joint lower bound")
    if any(np.any(np.asarray(value)<=0) for value in robustness.values()):
        reasons.append("deletion, half or slab sign")
    return dict(disposition="INCONCLUSIVE" if reasons else "PASS",reasons=reasons)


def assess(indices,times,lines,z,x,model,kinetic,scalar,stationarity,dev=None):
    if indices[0]<400 or indices[-1]>1200:
        raise ValueError("holdout scorer received development values or invalid roster")
    coeff = np.fft.rfft(lines,axis=-1)/256
    obs = observations(lines,x)
    selected = np.ones(len(z),dtype=bool)
    def cohort(rows,anchors):
        return Cohort(indices[rows],times[rows],coeff[rows][:,anchors],
                      obs[:,rows][:,:,anchors],x[anchors],model)
    all_rows = np.ones(len(indices),dtype=bool)
    whole = cohort(all_rows,selected)
    metric,lag_rows = whole.estimate(diagnostics=True)
    full = None if metric is None else (metric[0]-metric[1]).tolist()
    robust = {}
    for name,mask,slab in (("calibration-slab",all_rows,z<64),
                           ("held-slab",all_rows,(z>=128)&(z<192)),
                           ("early-holdout",indices<800,selected),
                           ("late-holdout",indices>=800,selected)):
        part = cohort(mask,slab)
        value,details = part.estimate(diagnostics=True)
        robust[name] = dict(contrast=None if value is None else (value[0]-value[1]).tolist(),
                            lags=details,
                            fractions=(part.bands.sum(0)/part.total.sum()).tolist() if part.total.sum()>0 else [None,None],
                            spatial_dns=[float(v) if np.isfinite(v) else None for v in part.spatial_dns],
                            spatial_model=part.spatial_model.tolist())
    target = indices*FRAME_DT
    width = LOCK["deletion_reference_units"]/REFERENCE
    for start in np.arange(20,60,width):
        keep = indices[~((target>=start)&(target<start+width))]
        value = whole.contrast(whole.restrict(keep))
        robust[f"delete-{start:.8f}"] = dict(contrast=None if value is None else value.tolist())
    bootstrap = {str(w):whole.block_bootstrap(w) for w in LOCK["bootstrap"]["widths"]}
    issue = whole.contrasts_per_issue()
    series = dict(K=kinetic,half_variance=scalar,low_energy=whole.bands[:,0],
                  added_energy=whole.bands[:,1])
    series.update({name:issue[:,i] for i,name in enumerate(LOCK["metrics"])})
    effective = {name:{str(c):ess(values,40.,c) for c in LOCK["ess_cutoffs"]}
                 for name,values in series.items()}
    total = whole.total.sum()
    fractions = (whole.bands.sum(0)/total).tolist() if total>0 else [None,None]
    share = fractions[1]
    decision = decide(full,bootstrap,{k:v["contrast"] for k,v in robust.items()},effective,
                      stationarity,model,dev=dev,share=share)
    with np.errstate(divide="ignore",invalid="ignore"):
        correlation = np.corrcoef(whole.bands.T)[0,1]
    return dict(model=asdict(model),ratio=model.ratio,mean_energy=whole.bands.mean(0).tolist(),
                fractions=fractions,
                omitted_fraction=float(1-whole.bands.sum()/total) if total>0 else None,
                energy_correlation=float(correlation) if np.isfinite(correlation) else None,
                spatial=dict(dns=[float(x) if np.isfinite(x) else None for x in whole.spatial_dns],
                             model=whole.spatial_model.tolist()),
                contrasts=full,metrics=None if metric is None else metric.tolist(),lags=lag_rows,
                robustness=robust,bootstrap=bootstrap,ESS=effective,development_uncertainty=dev,
                decision=decision)
