"""Plot within-node and between-node forecast variance from the T83 receipt."""

import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent


def main():
    receipt = json.loads((HERE / "results.json").read_text())
    horizons = receipt["horizons_s"]
    x = np.arange(len(horizons))
    fig, axes = plt.subplots(1, 2, figsize=(8, 3.5), layout="constrained")
    for name, label, color in (("rate_only", "Rate only", "#237789"),
                               ("linked_spectrum", "Linked spectrum", "#b55228")):
        result = receipt["forecasts"][name]
        axes[0].plot(x, np.diag(result["within"]), marker="o", ms=4, color=color, label=label)
        axes[1].plot(x, 1e6 * np.diag(result["between"]), marker="o", ms=4, color=color, label=label)
    for ax in axes:
        ax.set(xticks=x, xticklabels=horizons, xlabel="Horizon (s)", ylim=(0, None))
        ax.grid(axis="y", alpha=.25)
    axes[0].set_ylabel("Within-parameter burden variance")
    axes[1].set_ylabel("Between-parameter burden variance × 10⁶")
    axes[0].legend(frameon=False)
    fig.savefig(HERE / "uncertainty.png", dpi=160)


if __name__ == "__main__":
    main()
