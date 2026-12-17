"""Summarize the locked clear-scene diagnostics and plot both stages."""
import json

import matplotlib.pyplot as plt
import numpy as np

from study97 import HERE,MODES,rank_corr,write


def main():
    rows=json.loads((HERE/"gate-b.json").read_text())
    source=json.loads((HERE/"gate-a.json").read_text())
    result={}
    fig,axes=plt.subplots(1,3,figsize=(11,3.2),layout="constrained")
    offsets=source["first_clear_signed_offsets_px"]
    labels=list(offsets)
    axes[0].bar(labels,[offsets[k][0] for k in labels],color="#687c8d")
    period=source["rgb_wall_dominant_horizontal_period_px"]
    for sign in (-1,1):
        axes[0].axhline(sign*period,linestyle="--",color="#9f602c")
    axes[0].set(title="T96 clear displacement offsets",ylabel="Median horizontal error (px)")
    axes[0].tick_params(axis="x",rotation=35)
    for i,(mode,color) in enumerate(zip(MODES,("#416b89","#ae5c38"),strict=True)):
        data=[r["modes"][mode] for r in rows]
        failed=[r["id"] for r in rows if r["modes"][mode]["pose"]["translation_direction_deg"]>35]
        correlations=[]
        for d in data:
            valid=np.array([v is not None for v in d["reference_endpoint_px"]])
            error=np.array(d["reference_endpoint_px"],dtype=float)[valid]
            local=np.asarray(d["local_information"])[valid]
            correlations.append([rank_corr(x,error) for x in local.T])
        result[mode]={
            "median_correct_fraction":float(np.median([r["correct_fraction"] for r in data])),
            "min_correct_fraction":min(r["correct_fraction"] for r in data),
            "min_correct_yield":min(r["consistent"] for r in data),
            "median_correct_yield":float(np.median([r["consistent"] for r in data])),
            "median_endpoint_p50_p90_p95_px":np.median([r["endpoint_p50_p90_p95_px"] for r in data],axis=0).tolist(),
            "median_cells":float(np.median([r["cells"] for r in data])),
            "median_ransac_fraction":float(np.median([r["ransac_fraction"] for r in data])),
            "median_conditioning":float(np.median([r["pose"]["conditioning_min_over_max"] for r in data])),
            "median_rotation_deg":float(np.median([r["pose"]["rotation_deg"] for r in data])),
            "median_translation_direction_deg":float(np.median([r["pose"]["translation_direction_deg"] for r in data])),
            "median_global_information":np.median([r["global_information"] for r in data],axis=0).tolist(),
            "local_information_error_rank_by_history":correlations,
            "median_local_information_error_rank":np.median(correlations,axis=0).tolist(),
            "translation_failures":failed,
        }
        x=np.arange(len(rows))+.15*(-1 if i==0 else 1)
        axes[1].scatter(x,[r["correct_fraction"] for r in data],color=color,label=mode)
        axes[2].scatter(x,[r["pose"]["translation_direction_deg"] for r in data],color=color)
    axes[1].axhline(.75,color="#555555",linestyle="--")
    axes[2].axhline(35,color="#555555",linestyle="--")
    axes[1].set(title="T97 correct-track fraction",ylabel="Fraction of accepted tracks",ylim=(.7,1.02))
    axes[2].set(title="T97 signed translation error",ylabel="Degrees")
    for ax in axes[1:]:
        ax.set(xticks=np.arange(8),xticklabels=range(1,9),xlabel="Independent clear pair")
    axes[1].legend(frameon=False,loc="lower right")
    fig.savefig(HERE/"geometry-qualification.png",dpi=160)
    write(HERE/"diagnostics.json",result)


if __name__=="__main__":
    main()
