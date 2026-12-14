"""T78 Layer C equilibrium screen for a complete fixed opportunity grid."""
import numpy as np

WIDTHS = (2, 4, 8)
DRAWS = 2000
MIN_VALID = 1900
SEED = 764541
LIMIT = .10


def draw_means(values, width, rng):
    """Moving blocks within one half, with a partial final block if needed."""
    count = len(values)
    n = round(width/.05)
    starts = rng.integers(0,count-n+1,size=(DRAWS,(count+n-1)//n))
    indices = (starts[:,:,None]+np.arange(n)).reshape(DRAWS,-1)[:,:count]
    return values[indices].mean(axis=1)


def contrast(left,right):
    return (right-left)/((left+right)/2)


def screen(values):
    """Values are K and scalar half-variance at j=0..1200, in that order."""
    values=np.asarray(values,dtype=float)
    if values.shape!=(1201,2) or not np.isfinite(values).all() or np.any(values<=0):
        return {"disposition":"INCONCLUSIVE","reason":"incomplete or degenerate equilibrium series"}
    halves=(values[:200],values[200:400],values[400:800],values[800:1200])
    summaries={}
    for width in WIDTHS:
        rng=np.random.default_rng(SEED)
        means=[draw_means(half,width,rng) for half in halves]
        draws=np.hstack((contrast(*means[:2]),contrast(*means[2:])))
        valid=draws[np.isfinite(draws).all(axis=1)]
        if len(valid)<MIN_VALID:
            return {"disposition":"INCONCLUSIVE","reason":"insufficient joint draws"}
        # Four two-sided 97.5% intervals give a Bonferroni joint 90% target.
        lo,hi=np.percentile(valid,[1.25,98.75],axis=0)
        summaries[str(width)]=dict(valid=len(valid),lower=lo.tolist(),upper=hi.tolist(),
            inside=bool(np.all((lo>=-LIMIT)&(hi<=LIMIT))),
            material_drift=((lo>LIMIT)|(hi<-LIMIT)).tolist())
    primary=summaries["4"]
    if primary["inside"] and not any(any(summaries[str(w)]["material_drift"]) for w in (2,8)):
        decision="EQUIVALENT"
    elif any(primary["material_drift"]) and not any(summaries[str(w)]["inside"] for w in (2,8)):
        decision="MATERIAL_DRIFT"
    else:
        decision="INCONCLUSIVE"
    return dict(disposition=decision,columns=["dev_K","dev_half_variance","holdout_K","holdout_half_variance"],
                contrasts=np.concatenate((contrast(halves[0].mean(0),halves[1].mean(0)),
                                          contrast(halves[2].mean(0),halves[3].mean(0)))).tolist(),
                widths=summaries)
