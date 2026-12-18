"""Plot horizon-specific relative scores and measured pose returns."""
import json

import matplotlib.pyplot as plt
import numpy as np

from model import HERE,BINS,SCALES


def main():
    data=json.loads((HERE/"results.json").read_text())
    fig,axes=plt.subplots(1,2,figsize=(9,3.4),layout="constrained",sharey=True)
    x=np.arange(len(BINS))
    for ax,s in zip(axes,SCALES,strict=True):
        for i,(mode,color) in enumerate(zip(("RGB-E0","RGB-E1","LWIR-E0"),
                                           ("#16577b","#4d8694","#ae5c38"),strict=True)):
            values=[data["forecast"][s][mode][h]["gradient_energy"]["p2_relative_to_p0_p1"][1]
                    for h in BINS]
            point=np.array([v["delta"] for v in values])*100
            bounds=np.array([v["interval"] for v in values]).T*100
            ax.vlines(x+(i-1)*.14,bounds[0],bounds[1],color=color)
            ax.plot(x+(i-1)*.14,point,"o",color=color,label=mode)
        ax.set(xticks=x,xticklabels=list(BINS),title=s.capitalize())
        ax.axhline(0,color="#555555",linewidth=.8)
        ax.axhline(-5,color="#555555",linestyle="--",linewidth=.8)
    axes[0].set_ylabel("P2 vs P1 gradient CRPS change (%)")
    axes[1].legend(frameon=False)
    fig.savefig(HERE/"forecast-sensitivity.png",dpi=160)

    rows=[json.loads(line) for line in (HERE/"geometry-pairs.jsonl").read_text().splitlines()]
    fig,ax=plt.subplots(figsize=(6.5,3),layout="constrained")
    encodings=("RGB-E0","RGB-E1","LWIR-E0")
    colors=("#738392","#416b89","#ac5935")
    for j,(s,color) in enumerate(zip(("clear",*SCALES),colors,strict=True)):
        values=[]
        for e in encodings:
            selected=[row for row in rows if (row["scenario"],row["encoding"])==(s,e)]
            values.append(sum(row["status"]=="estimated" for row in selected)/len(selected))
        ax.bar(x+(j-1)*.23,values,.22,color=color,label=s)
    ax.set(xticks=x,xticklabels=encodings,ylabel="Pose returns / evaluated pairs",ylim=(0,1.2))
    ax.legend(frameon=False,ncol=3,loc="upper center")
    fig.savefig(HERE/"geometric-availability.png",dpi=160)


if __name__=="__main__":
    main()
