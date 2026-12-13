"""Render the comparison from the immutable numerical receipt."""
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

r=json.loads(Path(sys.argv[1]).read_text())
names=("first_stratum_time_holdout","middle_stratum","late_stratum")
labels=("45–50","50–55","55–60")
colors=("#14667b","#ad5914","#6744a1")
fig,axes=plt.subplots(2,2,figsize=(10.4,7.4),layout="constrained")
ax=axes[0,0]
shifts=(8,16,32,64)
h=r["spatial"]["chronological_holdout"]["spatial_corr_x_y_z"]
for direction,y,c in zip("xyz",h,colors,strict=True):
    ax.plot(shifts,y,"o-",label=f"DNS {direction}",color=c)
ax.plot(shifts,r["spatial_m05"],"k--",label="M05 one period")
ax.plot(shifts,r["spatial_m05_local_fit"],"k:",label="M05 locally fitted phase")
ax.set(xlabel="Spatial separation (cells)",ylabel="Correlation",title="Spatial structure, time holdout")
ax.axhline(0,color=".75",lw=.7); ax.legend(fontsize=8)

ax=axes[0,1]
rows=r["temporal"]["chronological_holdout"]["lags"]
s=[x["s"] for x in rows]
for j,label,c in zip(range(2),("Point","Segment"),colors,strict=False):
    ax.plot(s,[x["observables"][j]["dns"] for x in rows],"o-",color=c,label=f"DNS {label}")
    ax.plot(s,[x["observables"][j]["m05"] for x in rows],"--",color=c,label=f"M05 {label}")
ax.set(xlabel="Native lag (solver units)",ylabel="Correlation",title="Temporal dependence, time holdout")
ax.legend(fontsize=8)

ax=axes[1,0]
for k,label,c in zip(names,labels,colors,strict=True):
    l=r["temporal"][k]["lags"]
    ax.plot([x["s"] for x in l],[x["delta_dns"] for x in l],"o-",color=c,label=label)
ax.plot(s,[x["delta_m05"] for x in rows],"k--",label="Exact advected M05")
ax.axhline(0,color=".6",lw=.8,ls=":",label="Separable null")
ax.set(xlabel="Native lag (solver units)",ylabel="Segment correlation minus point",title="Aggregation effect by time stratum")
ax.legend(fontsize=8)

ax=axes[1,1]
for j,label,c in zip(range(2),("Point","Segment"),colors,strict=False):
    diff=[]
    for x in rows:
        score=x["observables"][j]["crps_m05_persistence_single"]
        diff.append(score[0]-score[2])
    ax.plot(s,diff,"o-",color=c,label=label)
    for x,xx in zip(rows,s,strict=True):
        interval=x["deleted_time_block_range_point_segment_delta_then_score_diffs"]
        if interval:
            ax.vlines(xx,interval[0][3+j],interval[1][3+j],color=c,alpha=.55)
ax.axhline(0,color=".6",lw=.8)
ax.set(xlabel="Native lag (solver units)",ylabel="M05 CRPS minus single-exponential CRPS",
       title="Fixed calibration, time-block sensitivity")
ax.legend(fontsize=8)
fig.suptitle("T73 · T71 within-history exploratory comparison",fontsize=14)
fig.savefig(sys.argv[2],dpi=155,metadata={"Software":"Matplotlib"})
