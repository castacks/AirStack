"""Plot paired oracle and persistence comparisons and issue concentration."""
import json

import matplotlib.pyplot as plt
import numpy as np

from measurement import HERE, NOISE
from model import BINS


def main():
    result=json.loads((HERE/"results.json").read_text())
    issues=[json.loads(line) for line in (HERE/"posterior-issues.jsonl").read_text().splitlines()]
    colors={"RGB-E0":"#2b607d","RGB-E1":"#4c899a","LWIR-E0":"#aa5939"}
    fig,axes=plt.subplots(2,2,figsize=(8.5,5.8),layout="constrained",sharex=True)
    x=np.arange(len(BINS))
    for i,noise in enumerate(NOISE):
        for j,ref in enumerate(("P1","P3")):
            ax=axes[i,j]
            for k,(encoding,color) in enumerate(colors.items()):
                fields=[result["forecast"][noise][encoding][h]["scores"]["gradient_energy"]
                        ["P2_comparisons"][ref] for h in BINS]
                pts=np.array([a["relative"] for a in fields])*100
                lo,hi=np.array([a["relative_ci"] for a in fields]).T*100
                at=x+(k-1)*.14
                ax.vlines(at,lo,hi,color=color)
                ax.plot(at,pts,"o",label=encoding,color=color)
            ax.axhline(0,color="#555",linewidth=.8)
            if ref=="P1":
                ax.axhline(-5,color="#555",linewidth=.8,linestyle="--")
            ax.set(title=f"{noise.capitalize()} noise · P2 vs {ref}",
                   xticks=x,xticklabels=list(BINS))
            if j==0:
                ax.set_ylabel("Gradient CRPS change (%)")
    axes[0,1].legend(frameon=False)
    fig.savefig(HERE/"measurement-oracle-comparison.png",dpi=160)
    plt.close(fig)

    fig,(ax,burden)=plt.subplots(1,2,figsize=(7,2.8),layout="constrained")
    grouped=[[r["posterior"] for r in issues if r["noise"]==noise] for noise in NOISE]
    ax.boxplot([[p["issued"]["ess"] for p in group] for group in grouped],tick_labels=NOISE)
    ax.axhline(result["historical_t90_ess"],color="#aa5939",linestyle="--",label="Historical T90")
    ax.set(ylabel="Effective particle count",title="Posterior concentration")
    ax.legend(frameon=False)
    burden.boxplot([[p["burden_sd"] for p in group] for group in grouped],tick_labels=NOISE)
    burden.set(ylabel="Posterior burden SD",title="Atmospheric uncertainty")
    fig.savefig(HERE/"posterior-concentration.png",dpi=160)


if __name__=="__main__":
    main()
