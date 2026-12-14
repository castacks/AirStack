"""Plot the T74 receipt without re-reading DNS fields."""
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

receipt = json.loads(Path(sys.argv[1]).read_text())
energy = receipt["frame_energy"]
rows = [r for r in receipt["cohorts"]["holdout"]["temporal"] if "S" in r]
t = [r["delta_t"][1] for r in rows]
fig, axes = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
a, b, c, d = axes.flat
for name, label in [("low", "n = 0–2"), ("added", "n = 3–15"), ("omitted", "n ≥ 16")]:
    a.plot(energy["t"], energy[name], label=label)
for x in (45, 55):
    a.axvline(x, color="0.5", linewidth=1, linestyle=":")
a.set(xlabel="Solver time", ylabel="Centered scalar energy", title="Energy over the T71 history")
a.legend()
for i, band in enumerate(("n = 0–2", "n = 3–15")):
    color = f"C{i}"
    b.plot(t, [r["band"][i] for r in rows], "o-", color=color, label=f"DNS {band}")
    b.plot(t, [r["ST"]["band"][i] for r in rows], "--", color=color, label=f"ST {band}")
b.plot(t, [r["S"]["band"][0] for r in rows], "k:", label="S, both bands")
b.set(xlabel="Native lag (solver units)", ylabel="Normalized covariance",
      title="Phase-aligned band covariance")
b.legend(fontsize="small")
for name in ("DNS", "S", "ST"):
    c.plot(t, [r["aggregation"] if name=="DNS" else r[name]["aggregation"] for r in rows],
           "o-", label=name)
c.set(xlabel="Native lag (solver units)", ylabel="Segment − point correlation",
      title="Aggregation in fixed coordinates")
c.legend()
for i, endpoint in enumerate(("Point", "16-cell segment")):
    d.plot(t, [r["S"]["crps"][i]-r["ST"]["crps"][i] for r in rows], "o-", label=endpoint)
d.axhline(0, color="0.5", linewidth=1)
d.set(xlabel="Native lag (solver units)", ylabel="CRPS S − ST (point-SD units)",
      title="Paired exploratory forecast scores")
d.legend()
fig.suptitle("T74 · T71 time holdout · One nonstationary development history")
fig.savefig(sys.argv[2], dpi=150)
