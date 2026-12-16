"""Visualize PF1 rays accepted by the T87 sensor footprint and center-path truth."""
import argparse
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
import numpy as np

from adapter import analytical_projection, PF, t87


def plot(path):
    fig, (image, side) = plt.subplots(1, 2, figsize=(10, 4.2), layout="constrained",
                                      gridspec_kw={"width_ratios": [1.25, 1]})
    image.set(xlim=(11.7, 20.3), ylim=(15.3, 8.7), xlabel="PF1 column (px)",
              ylabel="PF1 row (px)", title="Common footprint and sampled rays", aspect="equal")
    _, first, _, _ = analytical_projection(False)
    rows, cols = np.where(first != "absent")
    image.scatter(cols, rows, marker="+", color="#525c68", s=20, zorder=4)
    w, h = t87.FIX["grid_wh"]
    sensor_f = w / (2*np.tan(np.deg2rad(t87.P["lwir"]["hfov_deg"])/2))
    scale = PF["focal_px"]/sensor_f
    for name, label, color, dash in (
        ("target", "Target projection", "#0c7283", "-"),
        ("foreground", "Foreground control", "#b15a28", "--")
    ):
        s = t87.FIX["surfaces"][name]
        x, y = (np.array(s["projected_xy_px"])-[16, 12])*scale + [16,12]
        dx, dy = np.array(s["projected_half_xy_px"])*scale
        image.add_patch(Rectangle((x-dx, y-dy), 2*dx, 2*dy, fill=False,
                                  linewidth=2, linestyle=dash, edgecolor=color, label=label))
    image.add_patch(Rectangle((16-w*scale/2, 12-h*scale/2), w*scale, h*scale, fill=False,
                              linewidth=1.2, linestyle=":", edgecolor="#525c68", label="T87 support"))
    image.scatter([16], [12], color="#0c7283", marker="o", s=35, zorder=5)
    image.legend(loc="upper left", fontsize=8, bbox_to_anchor=(0, -0.27), ncols=2, frameon=False)

    side.set(xlim=(-.8, 11.2), ylim=(-.65, .85), xlabel="Longitudinal distance (m)",
             title="Co-indexed RGB and LWIR center ray")
    side.set_yticks([])
    for x, color, label in ((0, "#525c68", "Cameras"), (4, "#b15a28", "Foreground"), (10, "#0c7283", "Target")):
        side.vlines(x, -.3, .36, color=color, lw=2)
        side.text(x, .43, label, ha="center", color=color, fontsize=9)
    side.hlines(.12, 0, 10, color="#0c7283", linewidth=2)
    side.hlines(-.13, 0, 4, color="#b15a28", linewidth=2, linestyle="--")
    side.legend(handles=[Line2D([], [], color="#0c7283", label="Primary 10 m path"),
                         Line2D([], [], color="#b15a28", linestyle="--", label="4 m first hit in control")],
                loc="upper left", bbox_to_anchor=(0, -0.27), frameon=False, fontsize=8)
    fig.savefig(path, dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    plot(parser.parse_args().output)
