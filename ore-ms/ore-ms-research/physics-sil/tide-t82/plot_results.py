"""Render compact figures from the frozen numerical receipt."""

import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent


def main():
    data = json.loads((HERE / "results.json").read_text())
    info = data["geometry"]
    fig, ax = plt.subplots(figsize=(8, 3.7), layout="constrained")
    labels = ["10 m", "Point + 10 m", "4 + 10 m", "10 + 24 m"]
    settings = [("0.15/0", "SD 0.15, ρ 0"), ("0.15/0.5", "SD 0.15, ρ 0.5"),
                ("0.3/0", "SD 0.30, ρ 0"), ("0.3/0.5", "SD 0.30, ρ 0.5")]
    centers = np.arange(4)
    colors = ("#4c78a8", "#125a55", "#d47839", "#854e85")
    for j, ((key, label), color) in enumerate(zip(settings, colors, strict=True)):
        se = [value["information"][key]["unknown_spectrum"]["scaled_se_64"][1]
              for value in info.values()]
        ax.bar(centers + (j - 1.5) * .19, se, .17, label=label, color=color)
    ax.axhline(1, color="#222222", ls="--", lw=1, label="Local resolution threshold")
    ax.set(xticks=centers, xticklabels=labels, ylabel="β standard error bound / 0.4",
           xlabel="Observation geometry", ylim=(0, 2.7))
    ax.legend(ncol=3, loc="upper center", frameon=False, fontsize=8)
    fig.savefig(HERE / "geometry.png", dpi=160)
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(8, 3.4), layout="constrained")
    arms = data["forecast"]["arms"]
    horizons = list(arms["C00"]["matched"])
    x = np.arange(len(horizons))
    for name, color in zip(("C00", "C10", "C01", "C11"), colors, strict=True):
        rows = arms[name]["matched"]
        for axis, key in zip(axes, ("burden_mean", "burden_variance"), strict=True):
            axis.plot(x, [rows[h][key] for h in horizons], marker="o", ms=3, label=name, color=color)
            axis.set(xticks=x, xticklabels=horizons, xlabel="Horizon (s)")
    axes[0].set_ylabel("Conditioned burden mean")
    axes[1].set_ylabel("Conditioned burden variance")
    axes[0].legend(frameon=False, fontsize=8)
    fig.savefig(HERE / "forecast.png", dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    main()
