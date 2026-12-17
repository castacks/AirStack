"""Render compact figures from the saved T95 summary."""
import matplotlib.pyplot as plt
import numpy as np

from study95 import HERE, MODES, read


def main():
    report = read(HERE/"results.json")
    fig, (scores, paired) = plt.subplots(1, 2, figsize=(8,3.2), layout="constrained")
    colors = ("#738392", "#416b89", "#c45934")
    x = np.arange(2)
    for j, policy in enumerate(("R0", "R1", "R2")):
        values = [report["reliability"][mode]["scores"][policy]["brier"] for mode in MODES]
        scores.bar(x+(j-1)*.23, values, width=.22, label=policy, color=colors[j])
    scores.set(xticks=x, xticklabels=MODES, ylabel="Brier score", title="Predictive reliability at +2 s")
    scores.set_ylim(0, .20)
    scores.legend(frameon=False, ncol=3, loc="upper center")
    paired.axvspan(-.005, .005, color="#edf1f4")
    paired.axvline(0, color="#333333", linewidth=.8)
    for i, mode in enumerate(MODES):
        item = report["reliability"][mode]["comparisons"]["R1"]["brier"]
        lo, hi = item["interval"]
        paired.hlines(i, lo, hi, color=colors[2])
        paired.plot(item["delta"], i, "o", color=colors[2])
    paired.set(yticks=x, yticklabels=MODES, ylim=(1.5,-.5),
               xlabel="R2 − R1 Brier score", title="97.5% paired intervals")
    fig.savefig(HERE/"predictive-scoring.png", dpi=160)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(7,2.6), layout="constrained")
    groups = ("all", "full", "partial")
    left = np.zeros(3)
    colors = ("#677582", "#3a7c7b", "#aa562e", "#264968")
    matrix = np.array([report["joint"][g]["counts_neither_lwir_rgb_both"] for g in groups])
    for j, outcome in enumerate(("Neither", "LWIR only", "RGB only", "Both")):
        fraction = matrix[:,j]/matrix.sum(axis=1)
        ax.barh(groups, fraction, left=left, color=colors[j], label=outcome)
        for i, width in enumerate(fraction):
            if width:
                ax.text(left[i]+width/2, i, str(matrix[i,j]), va="center", ha="center", color="white")
        left += fraction
    ax.set(xlim=(0,1), xlabel="Fraction of independent histories", title="Paired correctness at +2 s")
    ax.invert_yaxis()
    fig.legend(frameon=False, ncol=4, loc="outside lower center")
    fig.savefig(HERE/"joint-correctness.png", dpi=160)


if __name__ == "__main__":
    main()
