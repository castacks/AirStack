"""Paired independent-history summaries for conditional T97 evaluation."""
import numpy as np

from study96 import rank_corr

MODES=("RGB","LWIR")
CONDITIONS=("clear","fog","fog_occlusion")


def ci(values):
    values=np.asarray(values)
    valid=values[np.isfinite(values)]
    return np.quantile(valid,[.025,.975]).tolist() if len(valid) else None


def clean(value):
    return float(value) if np.isfinite(value) else None


def summarize(rows):
    rng=np.random.default_rng(97097)
    sides=np.arange(len(rows)).reshape(-1,2).T
    draws=np.concatenate([side[rng.integers(len(side),size=(2000,len(side)))]
                         for side in sides],axis=1)

    def proper(loss):
        loss=np.asarray(loss)
        diff=loss[:,2]-loss[:,1]
        return {"scores":loss.mean(axis=0).tolist(),
                "relative_f2_f1":float(diff.mean()/loss[:,1].mean()),
                "relative_interval":ci(diff[draws].mean(axis=1)/loss[draws,1].mean(axis=1))}

    def association(x,y):
        valid=np.isfinite(y)
        return rank_corr(x[valid],y[valid]) if valid.sum()>=4 else np.nan

    report={"geometry":{},"forecast":{"burden_crps":proper([r["burden_crps"] for r in rows])},
            "disposition":"B"}
    for m,mode in enumerate(MODES):
        groups={c:[r["conditions"][c][mode] for r in rows] for c in CONDITIONS}
        report["geometry"][mode]={}
        for condition,data in groups.items():
            table={}
            for field in ("tracked","visible","consistent","correct_fraction","cells","ransac_fraction"):
                values=np.array([d[field] if d[field] is not None else np.nan for d in data])
                control=np.array([d[field] if d[field] is not None else np.nan for d in groups["clear"]])
                delta=values-control
                paired=np.isfinite(delta)
                estimate=delta[draws]
                counts=paired[draws].sum(axis=1)
                avg=np.divide(np.nansum(estimate,axis=1),counts,out=np.full(len(draws),np.nan),where=counts>0)
                table[field]={"median":clean(np.nanmedian(values)),"n_paired":int(paired.sum()),
                              "mean_delta_vs_clear":clean(np.nanmean(delta)),"paired_interval":ci(avg)}
            for key,get in {
                "endpoint_p90_px":lambda d:d["endpoint_p50_p90_p95_px"][1] if d["endpoint_p50_p90_p95_px"] else None,
                **{k:(lambda d,k=k:d["pose"][k] if d["pose"] else None) for k in
                   ("rotation_deg","translation_direction_deg","sampson_median_px",
                    "triangulated_reprojection_median_px","conditioning_min_over_max")}
            }.items():
                vals=[get(d) for d in data]
                controls=[get(d) for d in groups["clear"]]
                good=[v for v in vals if v is not None]
                delta=[v-b for v,b in zip(vals,controls,strict=True) if v is not None and b is not None]
                table[key]={"median":float(np.median(good)) if good else None,
                            "n_paired":len(delta),"median_delta_vs_clear":float(np.median(delta)) if delta else None}
            table["pose_abstentions"]=sum(d["pose"] is None for d in data)
            for i,name in enumerate(("gradient_energy","structure_min_eigenvalue")):
                correlations=[]
                for d in data:
                    x=np.asarray(d["local_information"]).reshape(-1,2)[:,i]
                    y=np.asarray([e if e is not None else np.nan for e in d["reference_endpoint_px"]])
                    correlations.append(association(x,y))
                valid=[v for v in correlations if np.isfinite(v)]
                table[name]={"median_global":float(np.median([d["global_information"][i] for d in data])),
                             "median_local_error_rank_correlation":float(np.median(valid)) if valid else None,
                             "independent_histories":len(valid)}
            report["geometry"][mode][condition]=table
        measured=groups["fog"]
        predicted=np.array([r["forecast"] for r in rows])[:,:,m,:]
        observed=np.array([d["global_information"] for d in measured])
        forecast={"transmission_crps":proper([r["transmission_crps"][m] for r in rows])}
        for i,name in enumerate(("gradient_energy","structure_min_eigenvalue")):
            x=predicted[:,:,i]
            item={"mae":proper(np.abs(x-observed[:,None,i])),"geometry_ranks":{}}
            targets={
                "consistent_yield":[d["consistent"] for d in measured],
                "endpoint_p90_px":[d["endpoint_p50_p90_p95_px"][1] if d["endpoint_p50_p90_p95_px"] else np.nan for d in measured],
                **{k:[d["pose"][k] if d["pose"] else np.nan for d in measured] for k in
                   ("rotation_deg","translation_direction_deg","conditioning_min_over_max")},
            }
            for target,y in targets.items():
                y=np.asarray(y)
                ranks=[association(series,y) for series in x.T]
                boot=np.array([[association(x[d,j],y[d]) for j in (1,2)] for d in draws])
                item["geometry_ranks"][target]={"spearman_f0_f1_f2":[clean(v) for v in ranks],
                                               "f2_interval":ci(boot[:,1]),
                                               "f2_minus_f1_interval":ci(boot[:,1]-boot[:,0])}
            ci_yield=item["geometry_ranks"]["consistent_yield"]["f2_interval"]
            if item["mae"]["relative_interval"][1]<=-.05 and ci_yield and ci_yield[0]>0:
                report["disposition"]="A"
            forecast[name]=item
        report["forecast"][mode]=forecast
    return report
