"""Plot holdout reliability and the observed, fixed-policy risk–coverage point."""
from pathlib import Path

import matplotlib.pyplot as plt

from study import HERE, read


def plot(path):
    report = read(HERE/"calibration.json")
    result = report["holdout"]["A01"]
    fig,(reliability,risk) = plt.subplots(1,2,figsize=(9.2,3.8),layout="constrained")
    for idx,pred in enumerate(report["mapping"]):
        if pred is None:
            continue
        cell = result["per_bin"][idx]
        y = cell["observed"]
        lo,hi = cell["wilson95"]
        reliability.errorbar(pred,y,yerr=[[y-lo],[hi-y]],fmt="o",capsize=5,color="#086d7c")
    reliability.plot([.95,1],[.95,1],linestyle=":",color="#666")
    reliability.set(xlim=(.949,1.005),ylim=(.949,1.005),xlabel="Mapped correctness probability",
                    ylabel="Observed correctness",title="A01 reliability · holdout")
    lo,hi = result["selective_risk_wilson95"]
    risk.errorbar(result["coverage"],result["selective_risk"],
                  yerr=[[result["selective_risk"]-lo],[hi-result["selective_risk"]]],
                  fmt="o",capsize=5,color="#086d7c")
    risk.annotate("Calibrated A01 and raw proposals coincide",
                  (result["coverage"],.015),xytext=(-6,5),textcoords="offset points",
                  ha="right",fontsize=8)
    risk.text(.01,.049,"Frozen A01 issued zero · risk undefined",fontsize=8)
    risk.set(xlim=(0,.41),ylim=(-.005,.056),xlabel="Coverage across 288 opportunities",
             ylabel="Selective risk",title="Observed policies · holdout")
    fig.savefig(path,dpi=150)


if __name__ == "__main__":
    plot(Path("calibration.png"))
