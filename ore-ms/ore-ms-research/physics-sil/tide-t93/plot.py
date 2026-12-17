"""Compact support and paired coverage summaries for T93."""
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
results=json.loads((HERE/"evaluation.json").read_text())
labels=["Clear","Atmos. 1×","Atmos. 6×","Atmos. 12×","Solid","Comb. 1×","Comb. 6×","Comb. 12×"]
fig,(left,right)=plt.subplots(1,2,figsize=(10,4),layout="constrained")
for index,(_,r) in enumerate(results["strata"].items()):
    if r["optical_preflight"]["supported"]:
        left.barh(index,len(r["histories"]),color="#688696")
    else:
        left.barh(index,12,color="white",edgecolor="#9a5847",hatch="//")
        left.text(6,index,"Blocked by optics",va="center",ha="center",fontsize=8,backgroundcolor="white")
    n=len(r["fixed_electronic_controls"])
    if n:
        left.barh(index,n,left=12,color="#0e776d")
left.set(yticks=range(8),yticklabels=labels,xlabel="Opportunity count",
         title="Independent histories and fixed-scene controls")
left.invert_yaxis()
left.set_xticks([0,4,8,12,16,20])
for color,label in (("#688696","History · no calibrated issuance"),("#0e776d","Fixed-scene controls")):
    left.barh(-2,0,color=color,label=label)
left.set_ylim(7.7,-.7)
left.legend(loc="lower right",fontsize=8)
point=results["overall_electronic_controls"]["p0"]
n=point["issued"]
right.errorbar(point["coverage"],point["selective_risk"],yerr=[[0],[3.8416/(n+3.8416)]],
               color="#0e776d",fmt="o",capsize=5)
right.text(.52,.018,"P0 and P1 coincide",fontsize=9)
right.text(.04,.36,"History risk undefined at zero coverage",fontsize=8)
right.set(xlim=(0,1),ylim=(-.025,.40),xlabel="Issuance coverage",
          ylabel="Selective risk",title="Fixed-scene controls · 95% Wilson interval")
fig.savefig(HERE/"paired.png",dpi=150)
