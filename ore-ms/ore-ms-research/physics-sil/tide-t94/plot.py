"""Holdout reliability and paired proper-score comparison."""
import json
from pathlib import Path

import matplotlib.pyplot as plt

HERE=Path(__file__).resolve().parent
result=json.loads((HERE/"results.json").read_bytes())
fig,(cal,paired)=plt.subplots(1,2,figsize=(9.8,3.8),layout="constrained")
cal.plot([0,1],[0,1],":",color="#78818c")
paired.axvline(0,linestyle=":",color="#78818c")
ticks,labels=[],[]
for index,(mode,color) in enumerate((("RGB","#096c79"),("LWIR","#b05a2d"))):
    data=result["holdout"][mode]
    if "scores" not in data:
        continue
    cells=[x for x in data["scores"]["R2"]["calibration"] if x["n"]]
    cal.plot([x["predicted"] for x in cells],[x["observed"] for x in cells],
             marker="o",color=color,label=f"{mode} R2")
    for j,ref in enumerate(("R0","R1")):
        point=data["paired"][ref]
        mean=point["mean_delta_brier_log"][0]
        lo,hi=[x[0] for x in point["paired_interval_98_75_brier_log"]]
        y=3-2*index-j
        paired.errorbar(mean,y,xerr=[[max(0,mean-lo)],[max(0,hi-mean)]],
                        fmt="o",capsize=4,color=color)
        ticks.append(y)
        labels.append(f"{mode} R2 − {ref}")
cal.set(xlabel="Predicted probability",ylabel="Observed correctness",
        title="Future reliability · visible holdout",xlim=(0,1),ylim=(0,1.02))
if ticks:
    cal.legend(loc="upper left",frameon=False)
paired.set(yticks=ticks,yticklabels=labels,xlabel="Paired Brier difference (lower favors R2)",
           title="98.75% history-bootstrap intervals",ylim=(-.6,3.6))
fig.savefig(HERE/"reliability.png",dpi=150)
